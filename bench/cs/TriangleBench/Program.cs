// Test and benchmark harness for the C# port.
//
//   TriangleBench golden [goldendir]       run the 7 golden scenarios and diff
//                                          against reference/test/golden
//   TriangleBench predicates [goldendir]   check orient2d/incircle signs against
//                                          golden/predicates.txt
//   TriangleBench bench [filter] [reps] [threads] [warmups]
//                                          mirror of bench/c/bench.c: same inputs,
//                                          same checksums (env MESH_THREADS,
//                                          MESH_MODE=exact|fast|parallel)
//   TriangleBench equiv                    threaded and fast-mode output checks
//   TriangleBench fastcheck [filter] [threads]
//                                          every mode: mesh validity, quality, time

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.IO;
using System.Text;
using System.Threading;
using TriangleCs;

internal static unsafe class Program
{
    /// <summary>Threads within one triangulation (env MESH_THREADS).</summary>
    private static readonly int MeshThreads =
        int.TryParse(Environment.GetEnvironmentVariable("MESH_THREADS"), out int mt) ? mt : 1;

    /// <summary>TriangulateOptions.Mode (env MESH_MODE=exact|fast|parallel).</summary>
    private static readonly MeshingMode Mode = Environment.GetEnvironmentVariable("MESH_MODE") switch
    {
        "fast" => MeshingMode.Fast,
        "parallel" => MeshingMode.ParallelRefinement,
        _ => MeshingMode.MatchTriangle,
    };

    private static int Main(string[] args)
    {
        if (int.TryParse(Environment.GetEnvironmentVariable("FORK_EXTRA"), out int fe)) Mesh.ForkExtraDepth = fe;
        if (int.TryParse(Environment.GetEnvironmentVariable("FORK_MIN"), out int fm)) Mesh.ForkMinVertices = fm;
        if (int.TryParse(Environment.GetEnvironmentVariable("PAR_MIN"), out int pm)) Mesh.ParallelMinVertices = pm;
        if (int.TryParse(Environment.GetEnvironmentVariable("FORK_KEYS"), out int fk)) Mesh.ForkMinKeys = fk;
        if (int.TryParse(Environment.GetEnvironmentVariable("REFINE_REGION"), out int rr)) Mesh.RefineRegionTriangles = rr;
        if (int.TryParse(Environment.GetEnvironmentVariable("REFINE_COARSE"), out int rc)) Mesh.CoarsePerRegion = rc;
        if (double.TryParse(Environment.GetEnvironmentVariable("REFINE_CUT"), NumberStyles.Float, CultureInfo.InvariantCulture, out double cs)) Mesh.CutSpacing = cs;
        string mode = args.Length > 0 ? args[0] : "bench";
        switch (mode)
        {
            case "golden":
                return Golden(args.Length > 1 ? args[1] : FindGoldenDir());
            case "predicates":
                return PredicateCheck(args.Length > 1 ? args[1] : FindGoldenDir());
            case "prof":
            {
                // prof <workload> [runs] [focus]
                var w = Array.Find(Workloads, x => x.name.Contains(args[1], StringComparison.Ordinal));
                TriangulateIO input = w.build();
                int g0 = GC.CollectionCount(0), g1 = GC.CollectionCount(1), g2 = GC.CollectionCount(2);
                Profiler.Run(() => RunOnce(w.name, w.switches, input, out _, out _, false), 3,
                             args.Length > 2 ? int.Parse(args[2]) : 10, 12, args.Length > 3 ? args[3] : null);
                Console.WriteLine($"GCs gen0 {GC.CollectionCount(0) - g0} gen1 {GC.CollectionCount(1) - g1} gen2 {GC.CollectionCount(2) - g2}, pause {GC.GetTotalPauseDuration().TotalMilliseconds:F1} ms total");
                return 0;
            }
            case "cprof":
            {
                // cprof <workload> [runs]: profile the C library (bench/c/prof/triangle_prof.dll)
                string dir = Path.Combine(Path.GetDirectoryName(FindGoldenDir()), "..", "..", "bench", "c", "prof");
                NativeTriangle.Load(Path.Combine(dir, "triangle_prof.dll"));
                var syms = NativeTriangle.ReadMap(Path.Combine(dir, "triangle_prof.map"));
                for (int i = 0; i < syms.Count; i++)
                {
                    ulong end = i + 1 < syms.Count ? syms[i + 1].rva : syms[i].rva + 4096;
                    Profiler.ExtraRanges.Add(((ulong)NativeTriangle.Module + syms[i].rva, (uint)(end - syms[i].rva), "C::" + syms[i].name));
                }
                var w = Array.Find(Workloads, x => x.name.Contains(args[1], StringComparison.Ordinal));
                TriangulateIO input = w.build();
                Profiler.Run(() => NativeTriangle.Run(w.switches, input, out _), 3,
                             args.Length > 2 ? int.Parse(args[2]) : 10, 12, args.Length > 3 ? args[3] : null);
                return 0;
            }
            case "ab":
            {
                if (Environment.GetEnvironmentVariable("PREFETCH_AHEAD") is string pa) Mesh.PrefetchAhead = int.Parse(pa);
                // ab <filter> [reps]: alternate Mesh.Experiment off (A) and on (B) between runs
                int reps = args.Length > 2 ? int.Parse(args[2]) : 10;
                foreach (var w in Workloads)
                {
                    if (args[1] != "all" && !w.name.Contains(args[1], StringComparison.Ordinal)) continue;
                    TriangulateIO input = w.build();
                    var ta = new List<double>(); var tb = new List<double>();
                    ulong sa = 0, sb = 0;
                    for (int r = -2; r < reps; r++)
                    {
                        Mesh.Experiment = false;
                        double a = RunOnce(w.name, w.switches, input, out ulong s1, out _, r < 0);
                        Mesh.Experiment = true;
                        double b = RunOnce(w.name, w.switches, input, out ulong s2, out _, r < 0);
                        if (r < 0) { sa = s1; sb = s2; continue; }
                        ta.Add(a); tb.Add(b);
                    }
                    Mesh.Experiment = false;
                    ta.Sort(); tb.Sort();
                    Console.WriteLine($"{w.name,-24} A(new) best {ta[0] * 1000,8:F2} med {ta[reps / 2] * 1000,8:F2} | " +
                                      $"B(old) best {tb[0] * 1000,8:F2} med {tb[reps / 2] * 1000,8:F2} | " +
                                      $"B/A {tb[reps / 2] / ta[reps / 2]:F3} {(sa == sb ? "same" : "DIFFERENT OUTPUT")}");
                }
                return 0;
            }
            case "equiv":
                return Equivalence();
            case "fastcheck":
                return FastCheck(args.Length > 1 ? args[1] : "all", args.Length > 2 ? int.Parse(args[2]) : 20);
            case "sortbench":
                return SortBench();
            case "partition":
                return PartitionTest();
            case "bench":
                return Bench(args.Length > 1 ? args[1] : "all",
                             args.Length > 2 ? int.Parse(args[2]) : 5,
                             args.Length > 3 ? int.Parse(args[3]) : 1,
                             args.Length > 4 ? int.Parse(args[4]) : 3);
            default:
                Console.Error.WriteLine("usage: TriangleBench golden|predicates|bench ...");
                return 1;
        }
    }

    private static string FindGoldenDir()
    {
        for (string d = AppContext.BaseDirectory; d != null; d = Path.GetDirectoryName(d))
        {
            string g = Path.Combine(d, "reference", "test", "golden");
            if (Directory.Exists(g))
            {
                return g;
            }
        }
        throw new DirectoryNotFoundException("reference/test/golden not found");
    }

    // ---- %.17g -------------------------------------------------------------

    private static string G17(double v)
    {
        string s = v.ToString("G17", CultureInfo.InvariantCulture);
        int e = s.IndexOf('E');
        if (e < 0)
        {
            return s;
        }
        int exp = int.Parse(s.AsSpan(e + 1), NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture);
        return s.Substring(0, e) + "e" + (exp < 0 ? "-" : "+") + Math.Abs(exp).ToString("00", CultureInfo.InvariantCulture);
    }

    // ---- Golden scenarios (reference/test/scenarios.c) ----------------------

    private static TriangulateIO Square() => new()
    {
        NumberOfPoints = 4, PointList = [0, 0, 1, 0, 1, 1, 0, 1],
        NumberOfSegments = 4, SegmentList = [0, 1, 1, 2, 2, 3, 3, 0], SegmentMarkerList = [11, 12, 13, 14],
    };

    private static TriangulateIO Regions() => new()
    {
        NumberOfPoints = 6, PointList = [0, 0, 1, 0, 2, 0, 2, 1, 1, 1, 0, 1],
        NumberOfSegments = 7, SegmentList = [0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 0, 1, 4],
        SegmentMarkerList = [1, 1, 1, 1, 1, 1, 2],
        NumberOfRegions = 2, RegionList = [0.5, 0.5, 1.0, 0.05, 1.5, 0.5, 2.0, 0.20],
    };

    private static TriangulateIO Hole() => new()
    {
        NumberOfPoints = 8, PointList = [0, 0, 4, 0, 4, 4, 0, 4, 1, 1, 3, 1, 3, 3, 1, 3],
        NumberOfSegments = 8, SegmentList = [0, 1, 1, 2, 2, 3, 3, 0, 4, 5, 5, 6, 6, 7, 7, 4],
        SegmentMarkerList = [1, 1, 1, 1, 2, 2, 2, 2],
        NumberOfHoles = 1, HoleList = [2, 2],
    };

    private static TriangulateIO SegmentRecovery() => new()
    {
        NumberOfPoints = 11, PointList = [0, 0, 8, 0, 8, 4, 0, 4, 1, 2, 7, 2, 2, 3, 3, 1, 4, 3, 5, 1, 6, 3],
        NumberOfSegments = 5, SegmentList = [0, 1, 1, 2, 2, 3, 3, 0, 4, 5], SegmentMarkerList = [1, 1, 1, 1, 7],
    };

    private static TriangulateIO SegmentIntersection() => new()
    {
        NumberOfPoints = 4, PointList = [0, 0, 4, 0, 4, 4, 0, 4],
        NumberOfSegments = 6, SegmentList = [0, 1, 1, 2, 2, 3, 3, 0, 0, 2, 1, 3], SegmentMarkerList = [1, 1, 1, 1, 5, 6],
    };

    private static TriangulateIO ConcaveL() => new()
    {
        NumberOfPoints = 6, PointList = [0, 0, 4, 0, 4, 2, 2, 2, 2, 4, 0, 4],
        NumberOfSegments = 6, SegmentList = [0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 0], SegmentMarkerList = [1, 1, 1, 1, 1, 1],
    };

    private static readonly (string name, string flags, Func<TriangulateIO> build)[] Scenarios =
    [
        ("pslg_square", "pnzeQ", Square),
        ("pslg_square_quality", "pq30a0.05nzeQ", Square),
        ("regions", "pq20AanzeQ", Regions),
        ("hole", "pnzeQ", Hole),
        ("segment_recovery", "pnzeQ", SegmentRecovery),
        ("segment_intersection", "pnzeQ", SegmentIntersection),
        ("concave_lshape", "pnzeQ", ConcaveL),
    ];

    private static string Dump(TriangulateIO io)
    {
        var f = new StringBuilder();
        int c = io.NumberOfCorners;
        f.Append($"numberofpoints {io.NumberOfPoints}\n");
        f.Append($"numberofcorners {c}\n");
        f.Append($"numberoftriangles {io.NumberOfTriangles}\n");
        f.Append($"numberoftriangleattributes {io.NumberOfTriangleAttributes}\n");
        f.Append($"numberofsegments {io.NumberOfSegments}\n");
        f.Append($"numberofedges {io.NumberOfEdges}\n");
        f.Append("points\n");
        for (int i = 0; i < io.NumberOfPoints; i++)
        {
            f.Append($"{i} {G17(io.PointList[i * 2])} {G17(io.PointList[i * 2 + 1])}\n");
        }
        f.Append("triangles\n");
        for (int i = 0; i < io.NumberOfTriangles; i++)
        {
            f.Append(i);
            for (int j = 0; j < c; j++)
            {
                f.Append(' ').Append(io.TriangleList[i * c + j]);
            }
            f.Append('\n');
        }
        if (io.NumberOfTriangleAttributes > 0 && io.TriangleAttributeList != null)
        {
            int na = io.NumberOfTriangleAttributes;
            f.Append("triangleattributes\n");
            for (int i = 0; i < io.NumberOfTriangles; i++)
            {
                f.Append(i);
                for (int j = 0; j < na; j++)
                {
                    f.Append(' ').Append(G17(io.TriangleAttributeList[i * na + j]));
                }
                f.Append('\n');
            }
        }
        if (io.NeighborList != null)
        {
            f.Append("neighbors\n");
            for (int i = 0; i < io.NumberOfTriangles; i++)
            {
                f.Append($"{i} {io.NeighborList[i * 3]} {io.NeighborList[i * 3 + 1]} {io.NeighborList[i * 3 + 2]}\n");
            }
        }
        if (io.SegmentList != null)
        {
            f.Append("segments\n");
            for (int i = 0; i < io.NumberOfSegments; i++)
            {
                f.Append($"{i} {io.SegmentList[i * 2]} {io.SegmentList[i * 2 + 1]}\n");
            }
        }
        if (io.SegmentMarkerList != null)
        {
            f.Append("segmentmarkers\n");
            for (int i = 0; i < io.NumberOfSegments; i++)
            {
                f.Append($"{i} {io.SegmentMarkerList[i]}\n");
            }
        }
        if (io.EdgeList != null)
        {
            f.Append("edges\n");
            for (int i = 0; i < io.NumberOfEdges; i++)
            {
                f.Append($"{i} {io.EdgeList[i * 2]} {io.EdgeList[i * 2 + 1]}\n");
            }
        }
        return f.ToString();
    }

    private static int Golden(string dir)
    {
        int failures = 0;
        foreach (var (name, flags, build) in Scenarios)
        {
            var output = new TriangulateIO();
            TriangleStatus st = Triangle.Triangulate(flags, build(), output);
            string got = st == TriangleStatus.Ok ? Dump(output) : $"status {st}\n";
            string want = File.ReadAllText(Path.Combine(dir, name + ".txt"));
            if (got == want)
            {
                Console.WriteLine($"  PASS {name,-22} {output.NumberOfPoints} pts, {output.NumberOfTriangles} tris");
            }
            else
            {
                failures++;
                string[] g = got.Split('\n'), w = want.Split('\n');
                int k = 0;
                while (k < g.Length && k < w.Length && g[k] == w[k])
                {
                    k++;
                }
                Console.WriteLine($"  FAIL {name,-22} first difference at line {k + 1}:");
                Console.WriteLine($"         want: {(k < w.Length ? w[k] : "<eof>")}");
                Console.WriteLine($"         got:  {(k < g.Length ? g[k] : "<eof>")}");
                File.WriteAllText(Path.Combine(Path.GetTempPath(), "triangle_cs_" + name + ".txt"), got);
            }
        }
        Console.WriteLine(failures == 0 ? "golden: all passed" : $"golden: {failures} FAILED");
        return failures == 0 ? 0 : 1;
    }

    private static int PredicateCheck(string dir)
    {
        int failures = 0, count = 0;
        double* p = stackalloc double[8];
        foreach (string line in File.ReadAllLines(Path.Combine(dir, "predicates.txt")))
        {
            if (line.Length == 0)
            {
                continue;
            }
            string[] t = line.Split(' ');
            int n = t.Length - 2;
            for (int i = 0; i < n; i++)
            {
                p[i] = double.Parse(t[i + 1], CultureInfo.InvariantCulture);
            }
            int want = int.Parse(t[^1], CultureInfo.InvariantCulture);
            double v = t[0] == "orient2d"
                ? Predicates.CounterClockwise(p, p + 2, p + 4, false)
                : Predicates.InCircle(p, p + 2, p + 4, p + 6, false);
            int got = Math.Sign(v);
            count++;
            if (got != want)
            {
                failures++;
                Console.WriteLine($"  FAIL {line}  (got {got})");
            }
        }
        Console.WriteLine(failures == 0 ? $"predicates: all {count} passed" : $"predicates: {failures} of {count} FAILED");
        return failures == 0 ? 0 : 1;
    }

    private static void RefPartition(double[] X, double[] Y, int[] I, int n, double px, double py, out int left, out int right)
    {
        left = -1;
        right = n;
        while (left < right)
        {
            do { left++; } while ((left <= right) && ((X[left] < px) || ((X[left] == px) && (Y[left] < py))));
            do { right--; } while ((left <= right) && ((X[right] > px) || ((X[right] == px) && (Y[right] > py))));
            if (left < right)
            {
                (X[left], X[right]) = (X[right], X[left]);
                (Y[left], Y[right]) = (Y[right], Y[left]);
                (I[left], I[right]) = (I[right], I[left]);
            }
        }
    }

    private static int SortBench()
    {
        foreach (int n in new[] { 100000, 1000000 })
        {
            double[] pts = BuildUniform(n).PointList;
            foreach (bool dw in new[] { false, true })
            foreach (bool scalar in new[] { true, false })
            {
                Mesh.ScalarPartition = scalar;
                double best = double.MaxValue;
                ulong h = 0;
                for (int r = 0; r < 7; r++)
                {
                    var m = new Mesh();
                    m.TriangleInit();
                    m.invertices = n;
                    m.dwyer = dw;
                    long t0 = Stopwatch.GetTimestamp();
                    fixed (double* p = pts) m.OrderInput(p);
                    double t = (double)(Stopwatch.GetTimestamp() - t0) / Stopwatch.Frequency;
                    best = Math.Min(best, t);
                    h = m.randomseed;
                    m.TriangleDeinit();
                }
                Console.WriteLine($"n={n,8} {(dw ? "sort+axes" : "sort"),-10} {(scalar ? "scalar" : "block "),-7} {best * 1000,8:F2} ms  seed={h}");
            }
        }
        Mesh.ScalarPartition = false;
        return 0;
    }

    private static int PartitionTest()
    {
        var rng = new Random(1);
        int fails = 0;
        for (int trial = 0; trial < 300000 && fails < 5; trial++)
        {
            int n = rng.Next(3, trial < 150000 ? 300 : 3000);
            int distinct = rng.Next(2) == 0 ? 1000000 : rng.Next(1, 8);
            var x = new double[n]; var y = new double[n]; var idx = new int[n];
            for (int i = 0; i < n; i++) { x[i] = rng.Next(distinct); y[i] = rng.Next(distinct); idx[i] = i; }
            var x2 = (double[])x.Clone(); var y2 = (double[])y.Clone(); var idx2 = (int[])idx.Clone();
            int piv = rng.Next(n);
            double px = x[piv], py = y[piv];
            RefPartition(x, y, idx, n, px, py, out int l1, out int r1);
            int l2, r2;
            fixed (double* px2 = x2) fixed (double* py2 = y2) fixed (int* pi2 = idx2)
            {
                Mesh.Partition(px2, py2, pi2, n, px, py, out l2, out r2);
            }
            bool same = l1 == l2 && r1 == r2;
            for (int i = 0; i < n && same; i++) same = idx[i] == idx2[i];
            if (!same)
            {
                fails++;
                int d = 0; while (d < n && idx[d] == idx2[d]) d++;
                Console.WriteLine($"FAIL n={n} distinct={distinct} ref=({l1},{r1}) got=({l2},{r2}) firstdiff={d}");
            }
        }
        Console.WriteLine(fails == 0 ? "partition: all passed" : "partition: FAILED");
        return fails == 0 ? 0 : 1;
    }

    // ---- Threads within one mesh: same output as one thread ------------------

    private static TriangulateIO WithDuplicates(TriangulateIO io, int every)
    {
        int n = io.NumberOfPoints, extra = n / every;
        var pts = new double[2 * (n + extra)];
        Array.Copy(io.PointList, pts, 2 * n);
        for (int i = 0; i < extra; i++)
        {
            int src = (int)((long)i * every * 7919 % n);
            pts[2 * (n + i)] = io.PointList[2 * src];
            pts[2 * (n + i) + 1] = io.PointList[2 * src + 1];
        }
        var o = io.Clone();
        o.PointList = pts;
        o.NumberOfPoints = n + extra;
        return o;
    }

    /// <summary>n points on a k x k integer lattice: long runs of duplicates.</summary>
    private static TriangulateIO BuildLattice(int n, int k)
    {
        rngstate = 515;
        var pts = new double[2 * n];
        for (int i = 0; i < 2 * n; i++)
        {
            pts[i] = (int)(Rnd() * k);
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n };
    }

    private static TriangulateIO BuildCollinear(int n)
    {
        var pts = new double[2 * n];
        for (int i = 0; i < n; i++)
        {
            int j = (int)((long)i * 7919 % n);
            pts[2 * i] = j;
            pts[2 * i + 1] = 2.0 * j + 1.0;
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n };
    }

    private static TriangulateIO BuildClusters(int n)
    {
        rngstate = 4242;
        var pts = new double[2 * n];
        for (int i = 0; i < n; i++)
        {
            int c = i % 3;
            pts[2 * i] = c * 10.0 + 1e-6 * Rnd();
            pts[2 * i + 1] = c * 3.0 + 1e-6 * Rnd();
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n };
    }

    private static TriangulateIO BuildColumns(int n)
    {
        rngstate = 99;
        var pts = new double[2 * n];
        for (int i = 0; i < n; i++)
        {
            pts[2 * i] = i % 97;
            pts[2 * i + 1] = Rnd();
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n };
    }

    private static TriangulateIO WithAttributes(TriangulateIO io)
    {
        var o = io.Clone();
        int n = io.NumberOfPoints;
        o.NumberOfPointAttributes = 2;
        o.PointAttributeList = new double[2 * n];
        o.PointMarkerList = new int[n];
        for (int i = 0; i < n; i++)
        {
            o.PointAttributeList[2 * i] = i;
            o.PointAttributeList[2 * i + 1] = -i;
            o.PointMarkerList[i] = i % 5;
        }
        return o;
    }

    private static int Equivalence()
    {
        var cases = new (string name, string sw, Func<TriangulateIO> build)[]
        {
            ("uniform_60k", "zQ", () => BuildUniform(60000)),
            ("uniform_60k_dups", "zQ", () => WithDuplicates(BuildUniform(60000), 50)),
            ("uniform_60k_attribs_en", "zQen", () => WithAttributes(BuildUniform(60000))),
            ("uniform_60k_jettison", "zQj", () => BuildUniform(60000)),
            ("grid_250", "zQ", () => BuildGrid(250)),
            ("grid_250_dups", "zQ", () => WithDuplicates(BuildGrid(250), 30)),
            ("collinear_40k", "zQ", () => BuildCollinear(40000)),
            ("clusters_60k", "zQ", () => BuildClusters(60000)),
            ("columns_60k", "zQ", () => BuildColumns(60000)),
            ("polygon_cdt_50k", "pzQ", () => BuildPolygon(5000, 45000)),
            ("polygon_cdt_50k_dups", "pzQ", () => WithDuplicates(BuildPolygon(5000, 45000), 100)),
            ("polygon_cdt_50k_dups_attribs", "pzQen", () => WithAttributes(WithDuplicates(BuildPolygon(5000, 45000), 30))),
            ("polygon_quality_30k_dups", "pq25zQ", () => WithAttributes(WithDuplicates(BuildPolygon(3000, 27000), 40))),
            ("uniform_60k_dups_attribs_en", "zQen", () => WithAttributes(WithDuplicates(BuildUniform(60000), 20))),
            ("uniform_60k_dups_jettison", "zQjn", () => WithAttributes(WithDuplicates(BuildUniform(60000), 20))),
            ("lattice_60k_attribs", "zQen", () => WithAttributes(BuildLattice(60000, 200))),
            ("lattice_60k_quality", "q20zQ", () => WithAttributes(BuildLattice(60000, 200))),
            ("polygon_quality_30k", "pq25zQ", () => BuildPolygon(3000, 27000)),
            ("annulus_quality", "pq30a0.0002zQ", () => BuildAnnulus(2000, 600)),
            ("annulus_quality_attribs", "pq28a0.0001zQAn", () => WithAttributes(BuildAnnulus(1500, 500))),
            ("part_quality", "pq30azQ", () => BuildPart(4e-5, 4e-4)),
            ("part_quality_regions", "pq25aAzQen", () => BuildPart(6e-5, 3e-4)),
            ("convex_hull_60k", "czQ", () => BuildUniform(60000)),
        };
        int fails = 0;
        // The parallel ordering must give the sequential arrangement and,
        // after the replay, the sequential random seed.
        foreach (var (name, pts) in new (string, double[])[]
                 {
                     ("uniform_200k", BuildUniform(200000).PointList),
                     ("grid_400", BuildGrid(400).PointList),
                     ("columns_100k", BuildColumns(100000).PointList),
                     ("clusters_100k", BuildClusters(100000).PointList),
                     ("collinear_50k", BuildCollinear(50000).PointList),
                     ("uniform_200k_dups", WithDuplicates(BuildUniform(200000), 50).PointList),
                     ("grid_400_dups", WithDuplicates(BuildGrid(400), 7).PointList),
                     ("lattice_200k", BuildLattice(200000, 300).PointList),
                 })
        {
            var (o1, s1) = Mesh.OrderingForTest(pts, 1);
            foreach (int t in new[] { 2, 8, 20 })
            {
                var (ot, st) = Mesh.OrderingForTest(pts, t);
                bool same = (st == s1) && o1.AsSpan().SequenceEqual(ot);
                if (!same) fails++;
                Console.WriteLine($"  {(same ? "PASS" : "FAIL")} ordering {name,-16} threads {t,2}: seed {st} (sequential {s1})");
            }
        }
        int[] threadcounts = { 2, 3, 8, 20 };
        foreach (bool stress in new[] { false, true })
        {
            int pm = Mesh.ParallelMinVertices, fk = Mesh.ForkMinKeys, fv = Mesh.ForkMinVertices;
            int rm = Mesh.RefineMinTriangles, rr = Mesh.RefineRegionTriangles, rc = Mesh.CoarsePerRegion;
            if (stress)
            {
                Mesh.ParallelMinVertices = 3;
                Mesh.ForkMinKeys = 4;
                Mesh.ForkMinVertices = 4;
                Mesh.RefineMinTriangles = 2000;
                Mesh.RefineRegionTriangles = 1500;
                Mesh.CoarsePerRegion = 40;
            }
            foreach (var (name, sw, build) in cases)
            {
                TriangulateIO input = build();
                var o1 = new TriangulateIO();
                TriangleStatus s1 = Triangle.Triangulate(sw, input, o1, 1);
                ulong c1 = s1 == TriangleStatus.Ok ? Checksum(o1) : (ulong)s1;
                var bad = new List<int>();
                foreach (int t in threadcounts)
                {
                    var ot = new TriangulateIO();
                    TriangleStatus st = Triangle.Triangulate(sw, input, ot, t);
                    ulong ct = st == TriangleStatus.Ok ? Checksum(ot) : (ulong)st;
                    if (ct != c1) bad.Add(t);
                }
                // MeshingMode.Fast: the same output for any number of threads.
                var fastbad = new List<int>();
                ulong f1 = 0;
                foreach (int t in new[] { 1, 2, 3, 8, 20 })
                {
                    var ot = new TriangulateIO();
                    TriangleStatus st = Triangle.Triangulate(sw, input, ot,
                        new TriangulateOptions { Threads = t, Mode = MeshingMode.Fast });
                    ulong ct = st == TriangleStatus.Ok ? Checksum(ot) : (ulong)st;
                    if (t == 1) f1 = ct;
                    else if (ct != f1) fastbad.Add(t);
                }
                // MeshingMode.ParallelRefinement: a valid mesh, the same for any number of threads.
                var parbad = new List<int>();
                string parnote = "";
                if (sw.Contains('q'))
                {
                    ulong p1 = 0;
                    foreach (int t in new[] { 1, 2, 3, 8, 20 })
                    {
                        Mesh.LastRefineReport = "";
                        var (ct, rep, valid) = CheckMode(sw, input, MeshingMode.ParallelRefinement, t);
                        if (t == 1)
                        {
                            p1 = ct;
                            parnote = (Mesh.LastRefineReport.Length > 0 ? "par " + Mesh.LastRefineReport[..Mesh.LastRefineReport.IndexOf(',')] : "par seq") +
                                      $" min {rep.MinAngle:F2}";
                        }
                        if (!valid || (ct != p1)) parbad.Add(t);
                    }
                }
                fails += bad.Count + fastbad.Count + parbad.Count;
                Console.WriteLine($"  {(bad.Count + fastbad.Count + parbad.Count == 0 ? "PASS" : "FAIL")} {(stress ? "stress " : "default")} {name,-28} " +
                                  $"{(s1 == TriangleStatus.Ok ? o1.NumberOfTriangles + " tris" : s1.ToString()),-12} " +
                                  $"{(f1 == c1 ? "fast=exact" : "fast differs"),-12} " +
                                  $"{(bad.Count == 0 ? "" : "threads " + string.Join(",", bad))}" +
                                  $"{(fastbad.Count == 0 ? "" : " fast threads " + string.Join(",", fastbad))}" +
                                  $"{parnote}{(parbad.Count == 0 ? "" : " PARALLEL BAD at " + string.Join(",", parbad))}");
            }
            Mesh.ParallelMinVertices = pm;
            Mesh.ForkMinKeys = fk;
            Mesh.ForkMinVertices = fv;
            Mesh.RefineMinTriangles = rm;
            Mesh.RefineRegionTriangles = rr;
            Mesh.CoarsePerRegion = rc;
        }
        Console.WriteLine(fails == 0 ? "equiv: all passed" : $"equiv: {fails} FAILED");
        return fails == 0 ? 0 : 1;
    }

    // ---- Every mode: valid mesh, same quality? -------------------------------

    private struct MeshReport
    {
        public int Triangles, Inverted, BadEdges, NonDelaunay, Under, OverArea;
        public double MinAngle, Area, MaxAreaRatio;
    }

    /// <summary>
    /// Checks a mesh: every triangle counterclockwise; every edge in one or
    /// two triangles, traversed in opposite directions; every edge that is
    /// not a segment locally Delaunay (robust predicates); the smallest
    /// angle, triangles under <paramref name="minangle"/>, total area, and
    /// triangles over their area limit (fixed, or by region attribute).
    /// </summary>
    private static MeshReport CheckMesh(TriangulateIO o, double minangle, double maxarea, Dictionary<double, double> regionarea)
    {
        int nt = o.NumberOfTriangles;
        var r = new MeshReport { MinAngle = 180.0, Triangles = nt };
        int na = o.NumberOfTriangleAttributes;
        var segs = new HashSet<long>();
        for (int i = 0; o.SegmentList != null && i < o.NumberOfSegments; i++)
        {
            int a = o.SegmentList[2 * i], b = o.SegmentList[2 * i + 1];
            segs.Add(((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b));
        }
        // Edge -> (first triangle, its apex, direction) and use count.
        var edges = new Dictionary<long, (int tri, int apex, bool forward, int uses)>(3 * nt, MixedLong.Instance);
        double* p = stackalloc double[8];
        fixed (double* pts = o.PointList)
        {
            for (int t = 0; t < nt; t++)
            {
                int[] v = { o.TriangleList[3 * t], o.TriangleList[3 * t + 1], o.TriangleList[3 * t + 2] };
                double* A = pts + 2 * v[0], B = pts + 2 * v[1], C = pts + 2 * v[2];
                if (Predicates.CounterClockwise(A, B, C, false) <= 0.0) r.Inverted++;
                double ab = Math.Sqrt((B[0] - A[0]) * (B[0] - A[0]) + (B[1] - A[1]) * (B[1] - A[1]));
                double bc = Math.Sqrt((C[0] - B[0]) * (C[0] - B[0]) + (C[1] - B[1]) * (C[1] - B[1]));
                double ca = Math.Sqrt((A[0] - C[0]) * (A[0] - C[0]) + (A[1] - C[1]) * (A[1] - C[1]));
                double twice = (B[0] - A[0]) * (C[1] - A[1]) - (B[1] - A[1]) * (C[0] - A[0]);
                r.Area += 0.5 * twice;
                double m = Math.Min(ab, Math.Min(bc, ca));
                double prod = m == ab ? bc * ca : m == bc ? ab * ca : ab * bc;
                double ang = Math.Asin(Math.Min(1.0, Math.Abs(twice) / prod)) * 180.0 / Math.PI;
                r.MinAngle = Math.Min(r.MinAngle, ang);
                if (ang < minangle - 1e-9) r.Under++;
                double limit = maxarea > 0 ? maxarea : double.PositiveInfinity;
                if (regionarea != null && na > 0 && regionarea.TryGetValue(o.TriangleAttributeList[(long)t * na + na - 1], out double ra) && ra > 0)
                    limit = Math.Min(limit, ra);
                if (!double.IsPositiveInfinity(limit))
                {
                    double ratio = 0.5 * twice / limit;
                    r.MaxAreaRatio = Math.Max(r.MaxAreaRatio, ratio);
                    if (ratio > 1.0) r.OverArea++;
                }
                for (int e = 0; e < 3; e++)
                {
                    int a = v[(e + 1) % 3], b = v[(e + 2) % 3], apex = v[e];
                    long key = ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b);
                    if (!edges.TryGetValue(key, out var info))
                    {
                        edges[key] = (t, apex, a < b, 1);
                        continue;
                    }
                    if (info.uses >= 2 || info.forward == (a < b)) r.BadEdges++;
                    edges[key] = (info.tri, info.apex, info.forward, info.uses + 1);
                    if (segs.Contains(key)) continue;
                    // The first triangle (in its own order) and the other's apex.
                    int t0 = info.tri;
                    double* X = pts + 2 * o.TriangleList[3 * t0];
                    double* Y = pts + 2 * o.TriangleList[3 * t0 + 1];
                    double* Z = pts + 2 * o.TriangleList[3 * t0 + 2];
                    if (Predicates.InCircle(X, Y, Z, pts + 2 * apex, false) > 0.0) r.NonDelaunay++;
                }
            }
        }
        return r;
    }

    /// <summary>long keys hashed well: long.GetHashCode() is lo ^ hi, and the two vertices of an edge have close indices.</summary>
    private sealed class MixedLong : IEqualityComparer<long>
    {
        public static readonly MixedLong Instance = new();
        public bool Equals(long x, long y) => x == y;
        public int GetHashCode(long x) => (int)(((ulong)x * 0x9E3779B97F4A7C15UL) >> 32);
    }

    /// <summary>
    /// Meshes <paramref name="input"/> in the given mode and checks the result:
    /// its checksum, its CheckMesh() report, and whether it is valid (no
    /// inverted triangles, conforming edges, constrained Delaunay, no triangle
    /// over its area limit).
    /// </summary>
    private static (ulong checksum, MeshReport report, bool valid) CheckMode(string switches, TriangulateIO input, MeshingMode mode, int threads)
    {
        double q = SwitchNumber(switches, 'q', 20.0);
        double fixedarea = SwitchNumber(switches, 'a', -1.0);
        // Regional area limits: mesh with -A so each triangle names its region.
        Dictionary<double, double> regionarea = null;
        string run = switches;
        if (input.NumberOfRegions > 0 && switches.Contains('a') && fixedarea < 0)
        {
            regionarea = new Dictionary<double, double>();
            for (int i = 0; i < input.NumberOfRegions; i++) regionarea[input.RegionList[4 * i + 2]] = input.RegionList[4 * i + 3];
            if (!run.Contains('A')) run = run.Replace("Q", "AQ");
        }
        var o = new TriangulateIO();
        TriangleStatus st = Triangle.Triangulate(run, input, o, new TriangulateOptions { Threads = threads, Mode = mode });
        if (st != TriangleStatus.Ok) return ((ulong)st, default, false);
        var rep = CheckMesh(o, switches.Contains('q') ? q : 0.0, fixedarea, regionarea);
        bool valid = rep.Inverted == 0 && rep.BadEdges == 0 && rep.NonDelaunay == 0 && rep.OverArea == 0;
        return (Checksum(o), rep, valid);
    }

    private static int FastCheck(string filter, int threads)
    {
        int fails = 0;
        Console.WriteLine($"{"workload",-22} {"mode",-8} {"tris",8} {"min ang",7} {"<q",5} {"max A/lim",9} {">lim",5} {"inv",4} {"edge",4} {"!Del",5} {"area",13} {"1 thr",7} {threads + " thr",7}");
        foreach (var (name, switches, build) in Workloads)
        {
            if (filter != "all" && !name.Contains(filter, StringComparison.Ordinal)) continue;
            TriangulateIO input = build();
            ulong exact = 0;
            foreach (MeshingMode mode in new[] { MeshingMode.MatchTriangle, MeshingMode.Fast, MeshingMode.ParallelRefinement })
            {
                double best1 = 1e9, bestn = 1e9;
                ulong c1 = 0;
                bool same = true;
                for (int r = 0; r < 4; r++)
                {
                    var a = new TriangulateIO();
                    long t0 = Stopwatch.GetTimestamp();
                    Triangle.Triangulate(switches, input, a, new TriangulateOptions { Threads = 1, Mode = mode });
                    double ta = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
                    var b = new TriangulateIO();
                    t0 = Stopwatch.GetTimestamp();
                    Triangle.Triangulate(switches, input, b, new TriangulateOptions { Threads = threads, Mode = mode });
                    double tb = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
                    if (r == 0)
                    {
                        c1 = Checksum(a);
                        same = Checksum(b) == c1;
                        continue;
                    }
                    best1 = Math.Min(best1, ta);
                    bestn = Math.Min(bestn, tb);
                }
                if (mode == MeshingMode.MatchTriangle) exact = c1;
                var (_, rep, valid) = CheckMode(switches, input, mode, threads);
                if (!same || !valid) fails++;
                string label = mode switch { MeshingMode.MatchTriangle => "exact", MeshingMode.Fast => "fast", _ => "parallel" };
                Console.WriteLine($"{name,-22} {label,-8} {rep.Triangles,8} {rep.MinAngle,7:F3} {rep.Under,5} {rep.MaxAreaRatio,9:F4} {rep.OverArea,5} {rep.Inverted,4} {rep.BadEdges,4} {rep.NonDelaunay,5} {rep.Area,13:F9} {best1,7:F1} {bestn,7:F1}" +
                                  $"{(same ? "" : "  THREADS DIFFER")}{(mode != MeshingMode.MatchTriangle && c1 == exact ? "  (= exact)" : "")}");
                if (mode == MeshingMode.ParallelRefinement && Mesh.LastRefineReport.Length > 0)
                {
                    Console.WriteLine($"    {Mesh.LastRefineReport}");
                    Mesh.LastRefineReport = "";
                }
            }
        }
        Console.WriteLine(fails == 0 ? "fastcheck: all valid, and the same for 1 and n threads" : $"fastcheck: {fails} FAILED");
        return fails == 0 ? 0 : 1;
    }

    /// <summary>The number after a switch letter, the default if the letter has none, or -1 if absent.</summary>
    private static double SwitchNumber(string switches, char letter, double dflt)
    {
        int i = switches.IndexOf(letter);
        if (i < 0) return -1.0;
        int e = i + 1;
        while (e < switches.Length && (char.IsDigit(switches[e]) || switches[e] == '.')) e++;
        return e > i + 1 ? double.Parse(switches.AsSpan(i + 1, e - i - 1), CultureInfo.InvariantCulture) : dflt;
    }

    // ---- Benchmark (mirror of bench/c/bench.c) -----------------------------

    private static ulong rngstate;

    private static ulong SplitMix64()
    {
        ulong z = (rngstate += 0x9E3779B97F4A7C15UL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
        return z ^ (z >> 31);
    }

    private static double Rnd() => (double)(SplitMix64() >> 11) * (1.0 / 9007199254740992.0);

    private const double PI = 3.14159265358979323846;

    private static TriangulateIO BuildUniform(int n)
    {
        rngstate = 12345;
        var pts = new double[2 * n];
        for (int i = 0; i < 2 * n; i++)
        {
            pts[i] = Rnd();
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n };
    }

    private static TriangulateIO BuildGrid(int k)
    {
        var pts = new double[2 * k * k];
        int p = 0;
        for (int i = 0; i < k; i++)
        {
            for (int j = 0; j < k; j++)
            {
                pts[p++] = j;
                pts[p++] = i;
            }
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = k * k };
    }

    private static TriangulateIO BuildPolygon(int m, int n)
    {
        rngstate = 777;
        var pts = new double[2 * (m + n)];
        int p = 0;
        for (int i = 0; i < m; i++)
        {
            double t = 2.0 * PI * i / m;
            double r = 1.0 + 0.25 * Math.Sin(7.0 * t);
            pts[p++] = r * Math.Cos(t);
            pts[p++] = r * Math.Sin(t);
        }
        for (int i = 0; i < n; i++)
        {
            double t = 2.0 * PI * Rnd();
            double r = 0.7 * Math.Sqrt(Rnd());
            pts[p++] = r * Math.Cos(t);
            pts[p++] = r * Math.Sin(t);
        }
        var segs = new int[2 * m];
        var marks = new int[m];
        for (int i = 0; i < m; i++)
        {
            segs[2 * i] = i;
            segs[2 * i + 1] = (i + 1) % m;
            marks[i] = 1;
        }
        return new TriangulateIO
        {
            PointList = pts, NumberOfPoints = m + n,
            SegmentList = segs, SegmentMarkerList = marks, NumberOfSegments = m,
        };
    }

    private static TriangulateIO BuildSquare()
    {
        var segs = new int[8];
        var marks = new int[4];
        for (int i = 0; i < 4; i++)
        {
            segs[2 * i] = i;
            segs[2 * i + 1] = (i + 1) % 4;
            marks[i] = 1;
        }
        return new TriangulateIO
        {
            PointList = [0, 0, 1, 0, 1, 1, 0, 1], NumberOfPoints = 4,
            SegmentList = segs, SegmentMarkerList = marks, NumberOfSegments = 4,
        };
    }

    private static TriangulateIO BuildAnnulus(int mo, int mi)
    {
        var pts = new double[2 * (mo + mi)];
        int p = 0, s = 0;
        for (int i = 0; i < mo; i++)
        {
            double t = 2.0 * PI * i / mo;
            pts[p++] = Math.Cos(t);
            pts[p++] = Math.Sin(t);
        }
        for (int i = 0; i < mi; i++)
        {
            double t = 2.0 * PI * i / mi;
            pts[p++] = 0.3 * Math.Cos(t);
            pts[p++] = 0.3 * Math.Sin(t);
        }
        var segs = new int[2 * (mo + mi)];
        var marks = new int[mo + mi];
        for (int i = 0; i < mo; i++)
        {
            segs[s++] = i;
            segs[s++] = (i + 1) % mo;
            marks[i] = 1;
        }
        for (int i = 0; i < mi; i++)
        {
            segs[s++] = mo + i;
            segs[s++] = mo + (i + 1) % mi;
            marks[mo + i] = 2;
        }
        return new TriangulateIO
        {
            PointList = pts, NumberOfPoints = mo + mi,
            SegmentList = segs, SegmentMarkerList = marks, NumberOfSegments = mo + mi,
            HoleList = [0.0, 0.0], NumberOfHoles = 1,
        };
    }

    // ---- Harder and more realistic inputs (mirror of bench/c/bench.c) ------

    /// <summary>BuildUniform(n), then d copies of randomly chosen points (repeated returns in scan data).</summary>
    private static TriangulateIO BuildDups(int n, int d)
    {
        rngstate = 12345;
        var pts = new double[2 * (n + d)];
        for (int i = 0; i < 2 * n; i++)
        {
            pts[i] = Rnd();
        }
        for (int i = 0; i < d; i++)
        {
            int s = (int)(Rnd() * n);
            pts[2 * (n + i)] = pts[2 * s];
            pts[2 * (n + i) + 1] = pts[2 * s + 1];
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n + d };
    }

    /// <summary>Approximately normal: the sum of four uniforms, scaled to unit variance.</summary>
    private static double Gauss()
    {
        double s = Rnd();
        s += Rnd();
        s += Rnd();
        s += Rnd();
        return (s - 2.0) * 1.7320508075688772;
    }

    /// <summary>n points in nc clusters of very different spread, plus 10% uniform background.</summary>
    private static TriangulateIO BuildClustered(int n, int nc)
    {
        rngstate = 4243;
        var c = new double[3 * nc];
        for (int i = 0; i < nc; i++)
        {
            c[3 * i] = Rnd();
            c[3 * i + 1] = Rnd();
            c[3 * i + 2] = 0.001 + 0.02 * Rnd();
        }
        var pts = new double[2 * n];
        for (int i = 0; i < n; i++)
        {
            if (Rnd() < 0.1)
            {
                pts[2 * i] = Rnd();
                pts[2 * i + 1] = Rnd();
            }
            else
            {
                int k = (int)(Rnd() * nc);
                pts[2 * i] = c[3 * k] + c[3 * k + 2] * Gauss();
                pts[2 * i + 1] = c[3 * k + 1] + c[3 * k + 2] * Gauss();
            }
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n };
    }

    /// <summary>n points on the unit circle (the paper's "boundary of circle").</summary>
    private static TriangulateIO BuildCircle(int n)
    {
        rngstate = 777;
        var pts = new double[2 * n];
        for (int i = 0; i < n; i++)
        {
            double t = 2.0 * PI * Rnd();
            pts[2 * i] = Math.Cos(t);
            pts[2 * i + 1] = Math.Sin(t);
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = n };
    }

    /// <summary>A k x k grid rotated by 0.1 radians (the paper's "tilted grid").</summary>
    private static TriangulateIO BuildTilted(int k)
    {
        double c = Math.Cos(0.1), s = Math.Sin(0.1);
        var pts = new double[2 * k * k];
        int p = 0;
        for (int i = 0; i < k; i++)
        {
            for (int j = 0; j < k; j++)
            {
                pts[p++] = c * j - s * i;
                pts[p++] = s * j + c * i;
            }
        }
        return new TriangulateIO { PointList = pts, NumberOfPoints = k * k };
    }

    /// <summary>n scattered points and wavy polylines of 40 segments across the square (breaklines).</summary>
    private static TriangulateIO BuildBreaklines(int n, int lines)
    {
        const int v = 41;
        rngstate = 2024;
        int np = n + lines * v;
        var pts = new double[2 * np];
        for (int i = 0; i < 2 * n; i++)
        {
            pts[i] = Rnd();
        }
        int p = 2 * n;
        for (int l = 0; l < lines; l++)
        {
            double y0 = (l + 0.5) / lines;
            double phase = Rnd();
            for (int j = 0; j < v; j++)
            {
                double x = (double)j / (v - 1);
                pts[p++] = x;
                pts[p++] = y0 + 0.3 / lines * Math.Sin(2.0 * PI * (3.0 * x + phase));
            }
        }
        int ns = lines * (v - 1), s = 0;
        var segs = new int[2 * ns];
        var marks = new int[ns];
        for (int l = 0; l < lines; l++)
        {
            for (int j = 0; j < v - 1; j++)
            {
                segs[2 * s] = n + l * v + j;
                segs[2 * s + 1] = n + l * v + j + 1;
                marks[s++] = 1;
            }
        }
        return new TriangulateIO
        {
            PointList = pts, NumberOfPoints = np,
            SegmentList = segs, SegmentMarkerList = marks, NumberOfSegments = ns,
        };
    }

    /// <summary>Periodic midpoint displacement of r[0..m) from r[0].</summary>
    private static void Displace(double[] r, int m, double amp, double rough)
    {
        for (int step = m; step > 1; step >>= 1)
        {
            int half = step >> 1;
            for (int i = half; i < m; i += step)
            {
                r[i] = 0.5 * (r[i - half] + r[(i + half) & (m - 1)]) + amp * (2.0 * Rnd() - 1.0);
            }
            amp *= rough;
        }
    }

    /// <summary>A fractal coastline of 2^lg vertices around fractal islands (holes).</summary>
    private static TriangulateIO BuildCoastline(int lg, int islands)
    {
        int m = 1 << lg, mi = 1 << (lg - 5), p = 0, s = 0;
        var r = new double[Math.Max(m, mi)];
        rngstate = 31337;
        int np = m + islands * mi;
        var pts = new double[2 * np];
        var segs = new int[2 * np];
        var marks = new int[np];
        var holes = new double[2 * islands];
        r[0] = 1.0;
        Displace(r, m, 0.15, 0.7);
        for (int i = 0; i < m; i++)
        {
            double t = 2.0 * PI * i / m;
            pts[p++] = r[i] * Math.Cos(t);
            pts[p++] = r[i] * Math.Sin(t);
            segs[2 * s] = i;
            segs[2 * s + 1] = (i + 1) % m;
            marks[s++] = 1;
        }
        for (int k = 0; k < islands; k++)
        {
            double a = 2.0 * PI * k / islands;
            double cx = 0.2 * Math.Cos(a), cy = 0.2 * Math.Sin(a);
            int b = m + k * mi;
            r[0] = 0.04;
            Displace(r, mi, 0.008, 0.7);
            for (int i = 0; i < mi; i++)
            {
                double t = 2.0 * PI * i / mi;
                pts[p++] = cx + r[i] * Math.Cos(t);
                pts[p++] = cy + r[i] * Math.Sin(t);
                segs[2 * s] = b + i;
                segs[2 * s + 1] = b + (i + 1) % mi;
                marks[s++] = 2;
            }
            holes[2 * k] = cx;
            holes[2 * k + 1] = cy;
        }
        return new TriangulateIO
        {
            PointList = pts, NumberOfPoints = np,
            SegmentList = segs, SegmentMarkerList = marks, NumberOfSegments = np,
            HoleList = holes, NumberOfHoles = islands,
        };
    }

    /// <summary>Builds a PSLG from points, closed loops and holes.</summary>
    private sealed class PslgBuilder
    {
        public readonly List<double> Points = new(), Holes = new(), Regions = new();
        public readonly List<int> Segments = new(), Markers = new();
        public int Count => Points.Count / 2;

        public void Point(double x, double y)
        {
            Points.Add(x);
            Points.Add(y);
        }

        public void CloseLoop(int first, int mark)
        {
            for (int i = first; i < Count; i++)
            {
                Segments.Add(i);
                Segments.Add(i + 1 < Count ? i + 1 : first);
                Markers.Add(mark);
            }
        }

        public void Arc(double cx, double cy, double rad, double a0, double a1, int k)
        {
            for (int i = 0; i <= k; i++)
            {
                double t = a0 + (a1 - a0) * i / k;
                Point(cx + rad * Math.Cos(t), cy + rad * Math.Sin(t));
            }
        }

        public void Circle(double cx, double cy, double rad, int k, int mark)
        {
            int first = Count;
            for (int i = 0; i < k; i++)
            {
                double t = 2.0 * PI * i / k;
                Point(cx + rad * Math.Cos(t), cy + rad * Math.Sin(t));
            }
            CloseLoop(first, mark);
        }

        public void Hole(double x, double y)
        {
            Holes.Add(x);
            Holes.Add(y);
        }

        public TriangulateIO Build() => new()
        {
            PointList = Points.ToArray(), NumberOfPoints = Count,
            SegmentList = Segments.ToArray(), SegmentMarkerList = Markers.ToArray(), NumberOfSegments = Markers.Count,
            HoleList = Holes.ToArray(), NumberOfHoles = Holes.Count / 2,
            RegionList = Regions.ToArray(), NumberOfRegions = Regions.Count / 4,
        };
    }

    /// <summary>
    /// A machined plate with filleted corners, a 5-degree notch, a 5-degree
    /// knife-edge tab, bolt holes, a bore and a slot; a ring around the bore
    /// bounds a finer region.
    /// </summary>
    private static TriangulateIO BuildPart(double finearea, double coarsearea)
    {
        const double r = 0.2, h = 0.5 * PI;
        double w = 0.8 * Math.Sin(2.5 * PI / 180.0) / Math.Cos(2.5 * PI / 180.0);
        var b = new PslgBuilder();
        b.Arc(4.0 - r, r, r, -h, 0.0, 16);
        b.Arc(4.0 - r, 2.0 - r, r, 0.0, h, 16);
        b.Point(2.0 + w, 2.0);
        b.Point(2.0, 1.2);
        b.Point(2.0 - w, 2.0);
        b.Arc(r, 2.0 - r, r, h, 2.0 * h, 16);
        b.Arc(r, r, r, 2.0 * h, 3.0 * h, 16);
        b.Point(2.0 - w, 0.0);
        b.Point(2.0, -0.8);
        b.Point(2.0 + w, 0.0);
        b.CloseLoop(0, 1);
        b.Circle(0.5, 0.5, 0.15, 64, 2); b.Hole(0.5, 0.5);
        b.Circle(0.5, 1.5, 0.15, 64, 2); b.Hole(0.5, 1.5);
        b.Circle(3.5, 0.5, 0.15, 64, 2); b.Hole(3.5, 0.5);
        b.Circle(3.5, 1.5, 0.15, 64, 2); b.Hole(3.5, 1.5);
        b.Circle(1.2, 1.0, 0.4, 128, 3); b.Hole(1.2, 1.0);
        int first = b.Count;
        b.Arc(3.3, 1.0, 0.1, -h, h, 32);
        b.Arc(2.7, 1.0, 0.1, h, 3.0 * h, 32);
        b.CloseLoop(first, 4);
        b.Hole(3.0, 1.0);
        b.Circle(1.2, 1.0, 0.65, 128, 5);
        b.Regions.AddRange([1.72, 1.0, 1.0, finearea, 2.5, 0.3, 2.0, coarsearea]);
        return b.Build();
    }

    private static readonly (string name, string switches, Func<TriangulateIO> build)[] Workloads =
    [
        ("delaunay_uniform_100k", "zQ", () => BuildUniform(100000)),
        ("delaunay_uniform_1m", "zQ", () => BuildUniform(1000000)),
        ("delaunay_grid_500", "zQ", () => BuildGrid(500)),
        ("cdt_polygon_200k", "pzQ", () => BuildPolygon(20000, 200000)),
        ("quality_square_1m", "pq30a0.000001zQ", BuildSquare),
        ("quality_annulus", "pq33a0.00001zQ", () => BuildAnnulus(2000, 600)),
        ("full_output_uniform", "zenQ", () => BuildUniform(200000)),
        ("delaunay_dups_1m", "zQ", () => BuildDups(1000000, 10000)),
        ("delaunay_clustered_1m", "zQ", () => BuildClustered(1000000, 64)),
        ("delaunay_circle_1m", "zQ", () => BuildCircle(1000000)),
        ("delaunay_tilted_1000", "zQ", () => BuildTilted(1000)),
        ("cdt_breaklines_1m", "pczQ", () => BuildBreaklines(1000000, 100)),
        ("quality_coastline", "pq30zQ", () => BuildCoastline(16, 8)),
        ("quality_part", "pq30azQ", () => BuildPart(4e-6, 4e-5)),
    ];

    private static ulong Fnv<T>(ulong h, T[] data, long count) where T : unmanaged
    {
        fixed (T* d = data)
        {
            byte* p = (byte*)d;
            long len = count * sizeof(T);
            for (long i = 0; i < len; i++)
            {
                h ^= p[i];
                h *= 0x100000001B3UL;
            }
        }
        return h;
    }

    private static ulong FnvInt(ulong h, int v) => Fnv(h, new[] { v }, 1);

    private static ulong Checksum(TriangulateIO o)
    {
        ulong h = 0xCBF29CE484222325UL;
        h = FnvInt(h, o.NumberOfPoints);
        h = FnvInt(h, o.NumberOfTriangles);
        h = FnvInt(h, o.NumberOfSegments);
        h = FnvInt(h, o.NumberOfEdges);
        if (o.PointList != null) h = Fnv(h, o.PointList, 2L * o.NumberOfPoints);
        if (o.PointMarkerList != null) h = Fnv(h, o.PointMarkerList, o.NumberOfPoints);
        if (o.TriangleList != null) h = Fnv(h, o.TriangleList, (long)o.NumberOfCorners * o.NumberOfTriangles);
        if (o.TriangleAttributeList != null)
            h = Fnv(h, o.TriangleAttributeList, (long)o.NumberOfTriangleAttributes * o.NumberOfTriangles);
        if (o.NeighborList != null) h = Fnv(h, o.NeighborList, 3L * o.NumberOfTriangles);
        if (o.SegmentList != null) h = Fnv(h, o.SegmentList, 2L * o.NumberOfSegments);
        if (o.SegmentMarkerList != null) h = Fnv(h, o.SegmentMarkerList, o.NumberOfSegments);
        if (o.EdgeList != null) h = Fnv(h, o.EdgeList, 2L * o.NumberOfEdges);
        if (o.EdgeMarkerList != null) h = Fnv(h, o.EdgeMarkerList, o.NumberOfEdges);
        return h;
    }

    private static double RunOnce(string name, string switches, TriangulateIO src, out ulong sum, out int ntri, bool wantSum)
    {
        var output = new TriangulateIO();
        long t0 = Stopwatch.GetTimestamp();
        TriangleStatus status = Triangle.Triangulate(Environment.GetEnvironmentVariable("BENCH_SWITCHES") ?? switches, src, output,
                                                     new TriangulateOptions { Threads = MeshThreads, Mode = Mode });
        long t1 = Stopwatch.GetTimestamp();
        if (status != TriangleStatus.Ok)
        {
            Console.Error.WriteLine($"{name}: triangulate failed: {Triangle.StrError(status)}");
            Environment.Exit(1);
        }
        sum = wantSum ? Checksum(output) : 0;
        ntri = output.NumberOfTriangles;
        return (double)(t1 - t0) / Stopwatch.Frequency;
    }

    private static int Bench(string filter, int reps, int threads, int warmups)
    {
        if (reps < 1) reps = 1;
        if (warmups < 1) warmups = 1;
        Console.WriteLine($"{"workload",-24} {"tris",10} {"best ms",10} {"median ms",10}  checksum");
        foreach (var (name, switches, build) in Workloads)
        {
            if (filter != "all" && !name.Contains(filter, StringComparison.Ordinal))
            {
                continue;
            }
            TriangulateIO input = build();
            RunOnce(name, switches, input, out ulong sum, out int ntri, true);
            for (int w = 1; w < warmups; w++)
            {
                RunOnce(name, switches, input, out _, out _, false);
            }
            var times = new double[reps];
            for (int r = 0; r < reps; r++)
            {
                times[r] = RunOnce(name, switches, input, out ulong sum2, out _, true);
                if (sum2 != sum)
                {
                    Console.Error.WriteLine($"{name}: output changed between runs");
                    return 1;
                }
            }
            Array.Sort(times);
            Console.WriteLine($"{name,-24} {ntri,10} {times[0] * 1000.0,10:F2} {times[reps / 2] * 1000.0,10:F2}  {sum:x16}");

            if (threads > 1)
            {
                // Run once on every thread at the same time and check each
                // output, then time the runs without checksums.
                var sums = new ulong[threads];
                var vs = new Thread[threads];
                for (int t = 0; t < threads; t++)
                {
                    int slot = t;
                    vs[t] = new Thread(() => RunOnce(name, switches, input, out sums[slot], out _, true), 16 * 1024 * 1024);
                    vs[t].Start();
                }
                foreach (var t in vs)
                {
                    t.Join();
                }
                if (Array.Exists(sums, x => x != sum))
                {
                    Console.Error.WriteLine($"{name}: concurrent runs gave different output");
                    return 1;
                }
                var ts = new Thread[threads];
                long t0 = Stopwatch.GetTimestamp();
                for (int t = 0; t < threads; t++)
                {
                    ts[t] = new Thread(() =>
                    {
                        for (int i = 0; i < reps; i++)
                        {
                            RunOnce(name, switches, input, out _, out _, false);
                        }
                    }, 16 * 1024 * 1024);
                    ts[t].Start();
                }
                foreach (var t in ts)
                {
                    t.Join();
                }
                double wall = (double)(Stopwatch.GetTimestamp() - t0) / Stopwatch.Frequency;
                Console.WriteLine($"  {threads} threads x {reps} runs: {wall * 1000.0:F2} ms wall, " +
                                  $"{wall * 1000.0 / (threads * reps):F2} ms per run, " +
                                  $"{times[0] * threads * reps / wall:F2}x throughput vs best single");
            }
        }
        return 0;
    }
}
