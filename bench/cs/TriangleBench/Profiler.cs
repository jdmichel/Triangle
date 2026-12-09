// A minimal in-process sampling profiler: a thread that suspends the worker
// thread, reads its instruction pointer and resumes it, at ~20-50 kHz.  JIT
// code ranges come from the runtime's MethodLoadVerbose events.  Used to find
// hot instructions (offsets match DOTNET_JitDisasm listings) without admin
// rights.  Run with DOTNET_TieredCompilation=0 so each method has one body.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Diagnostics.Tracing;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;

internal static unsafe class Profiler
{
    [DllImport("kernel32.dll")] private static extern nint OpenThread(int access, bool inherit, int id);
    // No GC transition: a GC must not start while the worker is suspended,
    // or the runtime waits on the suspended worker forever.
    [DllImport("kernel32.dll"), SuppressGCTransition] private static extern int SuspendThread(nint h);
    [DllImport("kernel32.dll"), SuppressGCTransition] private static extern int ResumeThread(nint h);
    [DllImport("kernel32.dll"), SuppressGCTransition] private static extern int GetThreadContext(nint h, void* ctx);
    [DllImport("kernel32.dll")] private static extern int GetCurrentThreadId();

    private sealed record MethodRange(ulong Start, uint Size, string Name);

    private sealed class JitListener : EventListener
    {
        public readonly List<MethodRange> Ranges = new();

        protected override void OnEventSourceCreated(EventSource source)
        {
            if (source.Name == "Microsoft-Windows-DotNETRuntime")
            {
                EnableEvents(source, EventLevel.Verbose, (EventKeywords)0x10);
            }
        }

        protected override void OnEventWritten(EventWrittenEventArgs e)
        {
            if (e.EventName != null && e.EventName.StartsWith("MethodLoadVerbose", StringComparison.Ordinal))
            {
                int iStart = e.PayloadNames.IndexOf("MethodStartAddress");
                int iSize = e.PayloadNames.IndexOf("MethodSize");
                int iNs = e.PayloadNames.IndexOf("MethodNamespace");
                int iName = e.PayloadNames.IndexOf("MethodName");
                ulong start = Convert.ToUInt64(e.Payload[iStart]);
                uint size = Convert.ToUInt32(e.Payload[iSize]);
                string name = e.Payload[iNs] + "::" + e.Payload[iName];
                lock (Ranges)
                {
                    Ranges.Add(new MethodRange(start, size, name));
                }
            }
        }
    }

    public static readonly List<(ulong start, uint size, string name)> ExtraRanges = new();

    public static void Run(Action work, int warmups, int runs, int topOffsets, string focus)
    {
        using var listener = new JitListener();
        foreach (var r in ExtraRanges)
        {
            listener.Ranges.Add(new MethodRange(r.start, r.size, r.name));
        }
        if (Environment.GetEnvironmentVariable("PROF_MODULES") == "1")
        {
            // Attribute samples outside JIT code to their module.
            foreach (System.Diagnostics.ProcessModule m in System.Diagnostics.Process.GetCurrentProcess().Modules)
            {
                if (m.ModuleName.StartsWith("triangle_prof", StringComparison.OrdinalIgnoreCase)) continue;
                listener.Ranges.Add(new MethodRange((ulong)m.BaseAddress, (uint)m.ModuleMemorySize, "module:" + m.ModuleName));
            }
        }
        for (int i = 0; i < warmups; i++)
        {
            work();
        }

        var samples = new List<ulong>(1 << 20);
        volatile_stop = false;
        int workerId = GetCurrentThreadId();
        var sampler = new Thread(() => Sample(workerId, samples)) { Priority = ThreadPriority.Highest };
        sampler.Start();
        for (int i = 0; i < runs; i++)
        {
            work();
        }
        volatile_stop = true;
        sampler.Join();

        MethodRange[] ranges;
        lock (listener.Ranges)
        {
            ranges = listener.Ranges.OrderBy(r => r.Start).ToArray();
        }
        var byMethod = new Dictionary<string, int>();
        var byOffset = new Dictionary<(string, uint), int>();
        int unknown = 0;
        foreach (ulong ip in samples)
        {
            MethodRange r = Find(ranges, ip);
            if (r == null)
            {
                unknown++;
                continue;
            }
            byMethod[r.Name] = byMethod.GetValueOrDefault(r.Name) + 1;
            var key = (r.Name, (uint)(ip - r.Start));
            byOffset[key] = byOffset.GetValueOrDefault(key) + 1;
        }
        int total = samples.Count;
        Console.WriteLine($"{total} samples, {unknown} outside JIT code ({100.0 * unknown / total:F1}%)");
        foreach (var kv in byMethod.OrderByDescending(kv => kv.Value).Take(25))
        {
            Console.WriteLine($"  {100.0 * kv.Value / total,6:F2}%  {kv.Key}");
        }
        string dumpdir = Environment.GetEnvironmentVariable("PROF_DUMP");
        if (dumpdir != null)
        {
            System.IO.Directory.CreateDirectory(dumpdir);
            foreach (var name in byMethod.OrderByDescending(kv => kv.Value).Take(12).Select(kv => kv.Key))
            {
                MethodRange r = ranges.Last(x => x.Name == name);
                string file = System.IO.Path.Combine(dumpdir, name.Replace("::", ".").Replace(".", "_"));
                System.IO.File.WriteAllBytes(file + ".bin", new ReadOnlySpan<byte>((void*)r.Start, (int)r.Size).ToArray());
                System.IO.File.WriteAllLines(file + ".hits", byOffset.Where(kv => kv.Key.Item1 == name)
                    .Select(kv => $"{kv.Key.Item2} {kv.Value} {total}"));
            }
        }
        foreach (var name in byMethod.OrderByDescending(kv => kv.Value).Select(kv => kv.Key)
                     .Where(n => focus == null || n.Contains(focus)).Take(6))
        {
            Console.WriteLine($"-- {name}: hottest offsets");
            foreach (var kv in byOffset.Where(kv => kv.Key.Item1 == name).OrderByDescending(kv => kv.Value).Take(topOffsets))
            {
                Console.WriteLine($"     0x{kv.Key.Item2:X4}  {100.0 * kv.Value / total,6:F2}%");
            }
        }
    }

    private static volatile bool volatile_stop;

    private static MethodRange Find(MethodRange[] ranges, ulong ip)
    {
        int lo = 0, hi = ranges.Length - 1, best = -1;
        while (lo <= hi)
        {
            int mid = (lo + hi) / 2;
            if (ranges[mid].Start <= ip)
            {
                best = mid;
                lo = mid + 1;
            }
            else
            {
                hi = mid - 1;
            }
        }
        // Later loads of the same address win (code memory can be reused).
        for (int i = best; i >= 0 && i > best - 64; i--)
        {
            if (ip >= ranges[i].Start && ip < ranges[i].Start + ranges[i].Size)
            {
                return ranges[i];
            }
        }
        return null;
    }

    private static void Sample(int threadId, List<ulong> samples)
    {
        const int THREAD_SUSPEND_RESUME = 0x0002, THREAD_GET_CONTEXT = 0x0008;
        nint h = OpenThread(THREAD_SUSPEND_RESUME | THREAD_GET_CONTEXT, false, threadId);
        byte* raw = (byte*)NativeMemory.AlignedAlloc(2048, 64);
        *(uint*)(raw + 0x30) = 0x00100001; // CONTEXT_AMD64 | CONTEXT_CONTROL
        long interval = Stopwatch.Frequency / 25000;
        long next = Stopwatch.GetTimestamp();
        while (!volatile_stop)
        {
            if (SuspendThread(h) != -1)
            {
                int ok = GetThreadContext(h, raw);
                ResumeThread(h);
                if (ok != 0)
                {
                    samples.Add(*(ulong*)(raw + 0xF8));
                }
            }
            next += interval;
            while (Stopwatch.GetTimestamp() < next)
            {
            }
        }
        NativeMemory.AlignedFree(raw);
    }
}
