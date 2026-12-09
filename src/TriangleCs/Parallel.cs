// Threads within one triangulation.
//
// Every stage here produces exactly what the sequential code produces.
//
// Ordering.  The sequential ordering (Sort.cs) replays triangle.c's quicksort
// and median splits with its random pivots, so that the random seed afterward
// is the same.  For distinct vertices the arrangement they produce does not
// depend on the pivots: vertexsort() sorts by (x, y), and each alternateaxes()
// level puts the smallest half by the cut axis first, down to leaves of two or
// three vertices sorted by (x, y).  So the arrangement is computed here with
// any pivots, on many threads.  The random seed is needed again only by
// locate(), which segment insertion, hole carving and refinement call; when
// the switches allow those, the exact sequential ordering is replayed on a
// copy of the keys in the background, and Locate() waits for its seed.
// Duplicate vertices are removed in parallel too, keeping each one's lowest
// input index for now.  Which copy triangle.c keeps depends on the exact swaps
// of its sort, so the replay (started for this alone if the seed is not
// needed) notes those copies, and ResolveDuplicates() swaps the two copies'
// attributes, markers and input indices where they differ.  The coordinates
// are equal, so it can run after the divide-and-conquer; the replay's sort
// alone takes about as long as the whole parallel triangulation.
//
// In MeshingMode.Fast and ParallelRefinement (matchtriangle false), there is no replay:
// the lowest index stays and the random seed restarts from its initial value
// after ordering, on any number of threads.
//
// Transfer and output write each vertex or triangle to a slot known from its
// position, so chunks are independent.  The divide-and-conquer itself is
// DivConqLevels() in DivConq.cs.

using System;
using System.Threading;
using System.Threading.Tasks;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    /// <summary>Threads one triangulation may use; 1 runs everything on the caller's thread.</summary>
    public int meshthreads = 1;

    /// <summary>Inputs smaller than this run sequentially whatever meshthreads says.</summary>
    internal static int ParallelMinVertices = 16384;

    /// <summary>Subarrays smaller than this are not split across threads.</summary>
    internal static int ForkMinKeys = 8192;

    /// <summary>Items per chunk, at least, in the parallel loops.</summary>
    private const int ParChunkMin = 8192;

    /// <summary>False: skip the work done only to reproduce triangle.c's random choices.</summary>
    public bool matchtriangle = true;

    private Task seedreplay;
    private volatile bool replaycancel;

    /// <summary>Kept input index of each run of duplicates, in sorted order: ours, and triangle.c's from the replay.</summary>
    private int[] provkept, truekept;
    /// <summary>Set once the replay has filled truekept[].</summary>
    private TaskCompletionSource keptready;

    private bool UseParallel => (meshthreads > 1) && (invertices >= ParallelMinVertices);

    /// <summary>Fork depth: one task per thread, then ForkExtraDepth more levels for balance.</summary>
    private int ForkDepth()
    {
        int depth = 0;
        while ((1 << depth) < meshthreads)
        {
            depth++;
        }
        return depth + ForkExtraDepth;
    }

    /// <summary>Runs body(lo, hi) over consecutive chunks of [0, n) on up to meshthreads threads.</summary>
    private void ParChunks(int n, Action<int, int> body)
    {
        int chunks = Math.Max(1, Math.Min(meshthreads * 4, (n + ParChunkMin - 1) / ParChunkMin));
        if (chunks == 1)
        {
            body(0, n);
            return;
        }
        Parallel.For(0, chunks, new ParallelOptions { MaxDegreeOfParallelism = meshthreads }, c =>
        {
            body((int)((long)n * c / chunks), (int)((long)n * (c + 1) / chunks));
        });
    }

    // ---- Bounding box ----------------------------------------------------

    /// <summary>
    /// The bounding box loop of transfernodes().  Each chunk applies the
    /// sequential rule from its first point, and the chunks combine in order
    /// by the same rule, so ties (0.0 and -0.0) resolve as they do in one pass.
    /// </summary>
    private void BoundingBoxParallel(double* pointlist)
    {
        int n = invertices;
        int chunks = Math.Max(1, Math.Min(meshthreads * 4, (n + ParChunkMin - 1) / ParChunkMin));
        double[] box = new double[4 * chunks];
        Parallel.For(0, chunks, new ParallelOptions { MaxDegreeOfParallelism = meshthreads }, c =>
        {
            int lo = (int)((long)n * c / chunks), hi = (int)((long)n * (c + 1) / chunks);
            double x0 = pointlist[2 * lo], y0 = pointlist[2 * lo + 1];
            double xlo = x0, xhi = x0, ylo = y0, yhi = y0;
            for (int i = lo + 1; i < hi; i++)
            {
                double x = pointlist[2 * i];
                double y = pointlist[2 * i + 1];
                xlo = (x < xlo) ? x : xlo;
                xhi = (x > xhi) ? x : xhi;
                ylo = (y < ylo) ? y : ylo;
                yhi = (y > yhi) ? y : yhi;
            }
            box[4 * c] = xlo;
            box[4 * c + 1] = xhi;
            box[4 * c + 2] = ylo;
            box[4 * c + 3] = yhi;
        });
        xmin = box[0];
        xmax = box[1];
        ymin = box[2];
        ymax = box[3];
        for (int c = 1; c < chunks; c++)
        {
            xmin = (box[4 * c] < xmin) ? box[4 * c] : xmin;
            xmax = (box[4 * c + 1] > xmax) ? box[4 * c + 1] : xmax;
            ymin = (box[4 * c + 2] < ymin) ? box[4 * c + 2] : ymin;
            ymax = (box[4 * c + 3] > ymax) ? box[4 * c + 3] : ymax;
        }
    }

    // ---- Ordering --------------------------------------------------------

    /// <summary>Lexicographic (P, S) order of positions i and j.</summary>
    private static bool KeyLess(double* P, double* S, int i, int j) =>
        (P[i] < P[j]) || ((P[i] == P[j]) && (S[i] < S[j]));

    /// <summary>Median of the first, middle and last keys (n &gt;= 3).</summary>
    private static int MedianOf3(double* P, double* S, int n)
    {
        int a = 0, b = n >> 1, c = n - 1;
        if (KeyLess(P, S, b, a))
        {
            (a, b) = (b, a);
        }
        if (KeyLess(P, S, c, b))
        {
            b = c;
            if (KeyLess(P, S, b, a))
            {
                b = a;
            }
        }
        return b;
    }

    /// <summary>Sorts keys by (x, y) on one thread, with median-of-three pivots.</summary>
    private static void SortKeys(double* X, double* Y, int* I, int n)
    {
        while (n > 2)
        {
            int pivot = MedianOf3(X, Y, n);
            Partition(X, Y, I, n, X[pivot], Y[pivot], out int left, out int right);
            int rn = n - right - 1;
            // Recurse into the smaller side and loop on the larger.
            if (left < rn)
            {
                SortKeys(X, Y, I, left);
                X += right + 1;
                Y += right + 1;
                I += right + 1;
                n = rn;
            }
            else
            {
                SortKeys(X + right + 1, Y + right + 1, I + right + 1, rn);
                n = left;
            }
        }
        if ((n == 2) && ((X[0] > X[1]) || ((X[0] == X[1]) && (Y[0] > Y[1]))))
        {
            Swap3(X, Y, I, 0, 1);
        }
    }

    /// <summary>
    /// Puts the <paramref name="median"/> smallest keys by (P, S) first, as
    /// vertexmedian() does, with median-of-three pivots instead of random ones.
    /// </summary>
    private static void SelectKeys(double* P, double* S, int* I, int n, int median)
    {
        while (true)
        {
            if (n == 2)
            {
                if ((P[0] > P[1]) || ((P[0] == P[1]) && (S[0] > S[1])))
                {
                    Swap3(P, S, I, 0, 1);
                }
                return;
            }
            int pivot = MedianOf3(P, S, n);
            Partition(P, S, I, n, P[pivot], S[pivot], out int left, out int right);
            if (left > median)
            {
                n = left;
                continue;
            }
            if (right < median - 1)
            {
                P += right + 1;
                S += right + 1;
                I += right + 1;
                n = n - right - 1;
                median = median - right - 1;
                continue;
            }
            return;
        }
    }

    /// <summary>The axis alternateaxes() cuts a subarray of n keys by.</summary>
    private static int CutAxis(int n, int axis) => n <= 3 ? 0 : axis;

    /// <summary>alternateaxes() without the random generator, on one thread.</summary>
    private static void AlternateAxesKeys(double* X, double* Y, int* I, int n, int axis)
    {
        int divider = n >> 1;
        axis = CutAxis(n, axis);
        if (axis == 0)
        {
            SelectKeys(X, Y, I, n, divider);
        }
        else
        {
            SelectKeys(Y, X, I, n, divider);
        }
        if (n - divider >= 2)
        {
            if (divider >= 2)
            {
                AlternateAxesKeys(X, Y, I, divider, 1 - axis);
            }
            AlternateAxesKeys(X + divider, Y + divider, I + divider, n - divider, 1 - axis);
        }
    }

    /// <summary>
    /// The alternateaxes() calls of divconqdelaunay(), level by level: each
    /// level's median splits run in parallel, until there are enough
    /// subarrays to finish each one on its own thread.
    /// </summary>
    private void AlternateLevels(double* X, double* Y, int* I, int n)
    {
        var level = new System.Collections.Generic.List<(int off, int n, int axis)>();
        int divider = n >> 1;
        if (!dwyer || (n < 2) || (n - divider < 2))
        {
            return;
        }
        if (divider >= 2)
        {
            level.Add((0, divider, 1));
        }
        level.Add((divider, n - divider, 1));
        var po = new ParallelOptions { MaxDegreeOfParallelism = meshthreads };
        while ((level.Count < 8 * meshthreads) && (level[0].n >= ForkMinKeys))
        {
            var cur = level;
            Parallel.For(0, cur.Count, po, j =>
            {
                var (off, m, axis) = cur[j];
                if (CutAxis(m, axis) == 0)
                {
                    SelectKeys(X + off, Y + off, I + off, m, m >> 1);
                }
                else
                {
                    SelectKeys(Y + off, X + off, I + off, m, m >> 1);
                }
            });
            level = new System.Collections.Generic.List<(int off, int n, int axis)>(2 * cur.Count);
            foreach (var (off, m, axis) in cur)
            {
                int d = m >> 1;
                int next = 1 - CutAxis(m, axis);
                if (m - d >= 2)
                {
                    if (d >= 2)
                    {
                        level.Add((off, d, next));
                    }
                    level.Add((off + d, m - d, next));
                }
            }
            if (level.Count == 0)
            {
                return;
            }
        }
        var last = level;
        Parallel.For(0, last.Count, po, j =>
        {
            var (off, m, axis) = last[j];
            AlternateAxesKeys(X + off, Y + off, I + off, m, axis);
        });
    }

    /// <summary>
    /// Sample sort of the input points by (x, y): splitters from a sorted
    /// sample cut the points into buckets, which are scattered to a key buffer
    /// and sorted in parallel.  Returns the buffer (x[n], y[n], index[n]).
    /// </summary>
    private void* SampleSortKeys(double* pointlist, int n)
    {
        const int oversample = 32;
        int buckets = 2;
        while ((buckets < 8 * meshthreads) && (buckets < 4096))
        {
            buckets <<= 1;
        }
        int samples = Math.Min(n, buckets * oversample);
        void* samplebuf = Mem.Alloc((nuint)samples * (2 * sizeof(double) + sizeof(int)));
        double* SX = (double*)samplebuf;
        double* SY = SX + samples;
        int* SI = (int*)(SY + samples);
        for (int s = 0; s < samples; s++)
        {
            long k = (long)s * n / samples;
            SX[s] = pointlist[2 * k];
            SY[s] = pointlist[2 * k + 1];
            SI[s] = s;
        }
        SortKeys(SX, SY, SI, samples);
        int nsplit = buckets - 1;
        double* PX = (double*)Mem.Alloc((nuint)(2 * nsplit + 1) * sizeof(double));
        double* PY = PX + nsplit;
        for (int b = 0; b < nsplit; b++)
        {
            int s = (int)((long)(b + 1) * samples / buckets);
            PX[b] = SX[s];
            PY[b] = SY[s];
        }
        Mem.Free(samplebuf);

        int chunks = Math.Max(1, Math.Min(meshthreads * 4, (n + ParChunkMin - 1) / ParChunkMin));
        int* counts = (int*)Mem.Alloc((nuint)chunks * (nuint)buckets * sizeof(int));
        new Span<int>(counts, chunks * buckets).Clear();
        ushort* bucketof = (ushort*)Mem.Alloc((nuint)n * sizeof(ushort));
        var po = new ParallelOptions { MaxDegreeOfParallelism = meshthreads };
        Parallel.For(0, chunks, po, c =>
        {
            int lo = (int)((long)n * c / chunks), hi = (int)((long)n * (c + 1) / chunks);
            int* cnt = counts + c * buckets;
            // The number of splitters not greater than each key, by a binary
            // search without branches over the nsplit = 2^b - 1 sorted
            // splitters; four keys at a time hide each step's load latency.
            int k = lo;
            for (; k + 4 <= hi; k += 4)
            {
                double x0 = pointlist[2 * k], y0 = pointlist[2 * k + 1];
                double x1 = pointlist[2 * k + 2], y1 = pointlist[2 * k + 3];
                double x2 = pointlist[2 * k + 4], y2 = pointlist[2 * k + 5];
                double x3 = pointlist[2 * k + 6], y3 = pointlist[2 * k + 7];
                int l0 = 0, l1 = 0, l2 = 0, l3 = 0;
                for (int step = buckets >> 1; step > 0; step >>= 1)
                {
                    int m0 = l0 + step - 1, m1 = l1 + step - 1, m2 = l2 + step - 1, m3 = l3 + step - 1;
                    l0 += step * B2I((PX[m0] < x0) | ((PX[m0] == x0) & (PY[m0] <= y0)));
                    l1 += step * B2I((PX[m1] < x1) | ((PX[m1] == x1) & (PY[m1] <= y1)));
                    l2 += step * B2I((PX[m2] < x2) | ((PX[m2] == x2) & (PY[m2] <= y2)));
                    l3 += step * B2I((PX[m3] < x3) | ((PX[m3] == x3) & (PY[m3] <= y3)));
                }
                bucketof[k] = (ushort)l0;
                bucketof[k + 1] = (ushort)l1;
                bucketof[k + 2] = (ushort)l2;
                bucketof[k + 3] = (ushort)l3;
                cnt[l0]++;
                cnt[l1]++;
                cnt[l2]++;
                cnt[l3]++;
            }
            for (; k < hi; k++)
            {
                double x = pointlist[2 * k], y = pointlist[2 * k + 1];
                int l = 0;
                for (int step = buckets >> 1; step > 0; step >>= 1)
                {
                    int m = l + step - 1;
                    l += step * B2I((PX[m] < x) | ((PX[m] == x) & (PY[m] <= y)));
                }
                bucketof[k] = (ushort)l;
                cnt[l]++;
            }
        });

        int* bucketstart = (int*)Mem.Alloc((nuint)(buckets + 1) * sizeof(int));
        int running = 0;
        for (int b = 0; b < buckets; b++)
        {
            bucketstart[b] = running;
            for (int c = 0; c < chunks; c++)
            {
                int cnt = counts[c * buckets + b];
                counts[c * buckets + b] = running;
                running += cnt;
            }
        }
        bucketstart[buckets] = n;

        void* sorted = Mem.Alloc((nuint)n * (2 * sizeof(double) + sizeof(int)));
        double* NX = (double*)sorted;
        double* NY = NX + n;
        int* NI = (int*)(NY + n);
        Parallel.For(0, chunks, po, c =>
        {
            int lo = (int)((long)n * c / chunks), hi = (int)((long)n * (c + 1) / chunks);
            int* next = counts + c * buckets;
            for (int k = lo; k < hi; k++)
            {
                int d = next[bucketof[k]]++;
                NX[d] = pointlist[2 * k];
                NY[d] = pointlist[2 * k + 1];
                NI[d] = k;
            }
        });
        Parallel.For(0, buckets, po, b =>
        {
            int s = bucketstart[b];
            SortKeys(NX + s, NY + s, NI + s, bucketstart[b + 1] - s);
        });
        Mem.Free(bucketstart);
        Mem.Free(bucketof);
        Mem.Free(counts);
        Mem.Free(PX);
        return sorted;
    }

    /// <summary>
    /// OrderInput() on many threads.  Returns the number of distinct vertices,
    /// leaving keyindex[] and duplicates[] as OrderInput() does, except that
    /// each duplicate's kept copy waits for ResolveDuplicates().
    /// </summary>
    internal int OrderInputParallel(double* pointlist)
    {
        int n = invertices;

        // The seed matters only if locate() may run: segments, carving, refinement.
        bool needseed = matchtriangle &&
                        (usesegments || poly || quality || vararea || fixedarea || regionattrib || convex);
        if (needseed)
        {
            StartReplay(pointlist, n, true);
        }

        void* sorted = SampleSortKeys(pointlist, n);
        int distinct = RemoveDuplicatesParallel(ref sorted, n);
        if ((distinct < n) && matchtriangle && (seedreplay == null))
        {
            // Only the exact sort knows which copies triangle.c keeps.
            StartReplay(pointlist, n, false);
        }

        double* X = (double*)sorted;
        double* Y = X + n;
        int* I = (int*)(Y + n);
        sortkeys = sorted;
        keyindex = I;
        AlternateLevels(X, Y, I, distinct);
        return distinct;
    }

    /// <summary>Whether sorted keys k - 1 and k are the same point.</summary>
    private static bool SameKey(double* X, double* Y, int k) => (X[k] == X[k - 1]) && (Y[k] == Y[k - 1]);

    /// <summary>
    /// Removes duplicates from the keys sorted by (x, y), as OrderInput() does
    /// after its sort, but keeping each run's lowest input index.  With any
    /// duplicates, the distinct keys move to a new buffer (same layout,
    /// stride n) and the duplicates' indices go to duplicates[] in sorted
    /// order; with matchtriangle, each run's kept index goes to provkept[].
    /// Returns the number of distinct keys.
    /// </summary>
    private int RemoveDuplicatesParallel(ref void* sorted, int n)
    {
        double* X = (double*)sorted;
        double* Y = X + n;
        int* I = (int*)(Y + n);
        int chunks = Math.Max(1, Math.Min(meshthreads * 4, (n + ParChunkMin - 1) / ParChunkMin));
        int[] dupstart = new int[chunks + 1];
        int[] runstart = new int[chunks + 1];
        var po = new ParallelOptions { MaxDegreeOfParallelism = meshthreads };
        // Count each chunk's duplicates (keys equal to the one before) and the
        // runs starting in it, and move each run's lowest index to its front.
        // A run belongs to the chunk it starts in, even where it runs on.
        Parallel.For(0, chunks, po, c =>
        {
            int lo = (int)((long)n * c / chunks), hi = (int)((long)n * (c + 1) / chunks);
            int dups = 0, runs = 0;
            bool dup = (lo > 0) && (lo < hi) && SameKey(X, Y, lo);
            for (int k = lo; k < hi; k++)
            {
                bool next = (k + 1 < n) && SameKey(X, Y, k + 1);
                if (next && !dup)
                {
                    runs++;
                    int low = k;
                    for (int e = k + 1; (e < n) && SameKey(X, Y, e); e++)
                    {
                        low = I[e] < I[low] ? e : low;
                    }
                    (I[k], I[low]) = (I[low], I[k]);
                }
                dups += dup ? 1 : 0;
                dup = next;
            }
            dupstart[c + 1] = dups;
            runstart[c + 1] = runs;
        });
        for (int c = 0; c < chunks; c++)
        {
            dupstart[c + 1] += dupstart[c];
            runstart[c + 1] += runstart[c];
        }
        int total = dupstart[chunks];
        if (total == 0)
        {
            return n;
        }

        void* compact = Mem.Alloc((nuint)n * (2 * sizeof(double) + sizeof(int)));
        double* NX = (double*)compact;
        double* NY = NX + n;
        int* NI = (int*)(NY + n);
        int* dupindex = duplicates = (int*)Mem.Alloc((nuint)total * sizeof(int));
        int[] prov = matchtriangle ? new int[runstart[chunks]] : null;
        Parallel.For(0, chunks, po, c =>
        {
            int lo = (int)((long)n * c / chunks), hi = (int)((long)n * (c + 1) / chunks);
            int d = dupstart[c], keep = lo - dupstart[c], run = runstart[c];
            for (int k = lo; k < hi; k++)
            {
                if ((k > 0) && SameKey(X, Y, k))
                {
                    dupindex[d++] = I[k];
                    continue;
                }
                NX[keep] = X[k];
                NY[keep] = Y[k];
                NI[keep++] = I[k];
                if ((prov != null) && (k + 1 < n) && SameKey(X, Y, k + 1))
                {
                    prov[run++] = I[k];
                }
            }
        });
        Mem.Free(sorted);
        sorted = compact;
        provkept = prov;
        return n - total;
    }

    /// <summary>
    /// Replays the sequential ordering on a copy of the keys, on its own
    /// thread.  Its sort and duplicate removal give the copy of each duplicate
    /// that triangle.c keeps (truekept[], then keptready); with
    /// <paramref name="needseed"/>, the median splits that follow leave
    /// randomseed where the sequential code leaves it.
    /// </summary>
    private void StartReplay(double* pointlist, int n, bool needseed)
    {
        void* buffer = Mem.Alloc((nuint)n * (2 * sizeof(double) + sizeof(int)));
        double* X = (double*)buffer;
        double* Y = X + n;
        int* I = (int*)(Y + n);
        ParChunks(n, (lo, hi) =>
        {
            for (int k = lo; k < hi; k++)
            {
                X[k] = pointlist[2 * k];
                Y[k] = pointlist[2 * k + 1];
                I[k] = k;
            }
        });
        var ready = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        keptready = ready;
        seedreplay = Task.Factory.StartNew(() =>
        {
            try
            {
                VertexSort(X, Y, I, n);
                // OrderInput()'s duplicate removal, noting each run's kept index.
                var kept = new System.Collections.Generic.List<int>();
                int i = 0, lastrun = -1;
                for (int j = 1; j < n; j++)
                {
                    if ((X[i] == X[j]) && (Y[i] == Y[j]))
                    {
                        if (lastrun != i)
                        {
                            kept.Add(I[i]);
                            lastrun = i;
                        }
                    }
                    else
                    {
                        i++;
                        X[i] = X[j];
                        Y[i] = Y[j];
                        I[i] = I[j];
                    }
                }
                i++;
                truekept = kept.ToArray();
                ready.TrySetResult();
                if (needseed)
                {
                    AlternateTopLevel(X, Y, I, i);
                }
            }
            catch (Exception e)
            {
                ready.TrySetException(e);
                throw;
            }
            finally
            {
                Mem.Free(buffer);
            }
        }, CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
    }

    /// <summary>
    /// Gives each duplicate's kept vertex the input index triangle.c keeps.
    /// Where the replay chose another copy than RemoveDuplicatesParallel(), the
    /// kept vertex and that copy's (dead) vertex trade attributes, marker and
    /// input index.  Their coordinates are equal, so the triangulation is
    /// unaffected; this must run before anything reads markers or numbers.
    /// </summary>
    private void ResolveDuplicates()
    {
        int[] prov = provkept;
        if (prov == null)
        {
            return;
        }
        provkept = null;
        keptready.Task.GetAwaiter().GetResult();
        int[] kept = truekept;
        if (kept.Length != prov.Length)
        {
            InternalError();
        }
        for (int g = 0; g < prov.Length; g++)
        {
            int a = prov[g], b = kept[g];
            if (a == b)
            {
                continue;
            }
            double* va = inputvertex[a];
            double* vb = inputvertex[b];
            for (int j = 2; j < 2 + nextras; j++)
            {
                (va[j], vb[j]) = (vb[j], va[j]);
            }
            int mark = VertexMark(va);
            SetVertexMark(va, VertexMark(vb));
            SetVertexMark(vb, mark);
            inputvertex[a] = vb;
            inputvertex[b] = va;
        }
    }

    /// <summary>Waits for the replayed seed; called before randomnation() is used again.</summary>
    private void AwaitSeed()
    {
        Task t = seedreplay;
        seedreplay = null;
        t.GetAwaiter().GetResult();
    }

    /// <summary>Stops a replay nobody needs (on exit or error).</summary>
    private void CancelSeedReplay()
    {
        Task t = seedreplay;
        if (t == null)
        {
            return;
        }
        seedreplay = null;
        replaycancel = true;
        try
        {
            t.Wait();
        }
        catch (AggregateException)
        {
        }
    }

    [System.Diagnostics.CodeAnalysis.DoesNotReturn]
    private static void ThrowReplayCancelled() => throw new OperationCanceledException();

    /// <summary>
    /// Test hook: the divide-and-conquer order of the input indices and the
    /// random seed after ordering, from the sequential code (threads = 1) or
    /// the parallel ordering with its replayed seed.
    /// </summary>
    internal static (int[] order, uint seed) OrderingForTest(double[] points, int threads)
    {
        var m = new Mesh();
        m.TriangleInit();
        try
        {
            m.invertices = points.Length / 2;
            m.dwyer = true;
            m.poly = true;
            m.meshthreads = threads;
            fixed (double* p = points)
            {
                int distinct = threads > 1 ? m.OrderInputParallel(p) : m.OrderInput(p);
                var order = new int[distinct];
                for (int k = 0; k < distinct; k++)
                {
                    order[k] = m.keyindex[k];
                }
                if (m.provkept != null)
                {
                    // What ResolveDuplicates() does to the vertices.
                    m.keptready.Task.GetAwaiter().GetResult();
                    var map = new System.Collections.Generic.Dictionary<int, int>();
                    for (int g = 0; g < m.provkept.Length; g++)
                    {
                        map[m.provkept[g]] = m.truekept[g];
                    }
                    for (int k = 0; k < distinct; k++)
                    {
                        order[k] = map.TryGetValue(order[k], out int t) ? t : order[k];
                    }
                }
                if (m.seedreplay != null)
                {
                    m.AwaitSeed();
                }
                return (order, m.randomseed);
            }
        }
        finally
        {
            m.TriangleDeinit();
        }
    }

    // ---- Transfer --------------------------------------------------------

    /// <summary>
    /// The vertex loop of TransferNodes() with each vertex written to the pool
    /// slot its position gives.  Returns false, having changed nothing, if
    /// the pool cannot hand out all the slots at once.
    /// </summary>
    private bool TransferParallel(double* pointlist, double* pointattriblist, int* pointmarkerlist,
                                  int numberofpointattribs, int distinct)
    {
        byte* vbase = (byte*)vertices.ReserveRun(invertices);
        if (vbase == null)
        {
            return false;
        }
        nint vb = vertices.itembytes;
        double* sortedx = (double*)sortkeys;
        double* sortedy = sortedx + invertices;
        ParChunks(invertices, (lo, hi) =>
        {
            for (int k = lo; k < hi; k++)
            {
                int index = k < distinct ? keyindex[k] : duplicates[k - distinct];
                double* vertexloop = (double*)(vbase + k * vb);
                if (k < distinct)
                {
                    vertexloop[0] = sortedx[k];
                    vertexloop[1] = sortedy[k];
                }
                else
                {
                    vertexloop[0] = pointlist[2 * index];
                    vertexloop[1] = pointlist[2 * index + 1];
                }
                double* attribs = pointattriblist + (nint)index * numberofpointattribs;
                for (int j = 0; j < numberofpointattribs; j++)
                {
                    vertexloop[2 + j] = attribs[j];
                }
                SetVertexMark(vertexloop, pointmarkerlist != null ? pointmarkerlist[index] : 0);
                SetVertexType(vertexloop, k < distinct ? INPUTVERTEX : UNDEADVERTEX);
                if (poly)
                {
                    SetVertex2Tri(vertexloop, 0);
                }
                sortarray[k] = vertexloop;
                inputvertex[index] = vertexloop;
            }
        });
        return true;
    }

    // ---- Output ----------------------------------------------------------

    /// <summary>
    /// WriteNodes() with the input vertices written in parallel: without
    /// jettisoning, input vertex k is number firstnumber + k.  Later vertices
    /// follow sequentially in pool order.
    /// </summary>
    private void WriteNodesParallel(double* plist, double* palist, int* pmlist)
    {
        int nin = invertices;
        ParChunks(nin, (lo, hi) =>
        {
            for (int k = lo; k < hi; k++)
            {
                double* v = inputvertex[k];
                plist[2 * k] = v[0];
                plist[2 * k + 1] = v[1];
                for (int i = 0; i < nextras; i++)
                {
                    palist[(nint)k * nextras + i] = v[2 + i];
                }
                if (!nobound)
                {
                    pmlist[k] = VertexMark(v);
                }
                SetVertexMark(v, firstnumber + k);
            }
        });
        int coordindex = 2 * nin;
        int attribindex = nin * nextras;
        int vertexnumber = firstnumber + nin;
        OrderedTraversalInit();
        orderedslot = nin;
        double* vertexloop = OrderedTraverse();
        while (vertexloop != null)
        {
            plist[coordindex++] = vertexloop[0];
            plist[coordindex++] = vertexloop[1];
            for (int i = 0; i < nextras; i++)
            {
                palist[attribindex++] = vertexloop[2 + i];
            }
            if (!nobound)
            {
                pmlist[vertexnumber - firstnumber] = VertexMark(vertexloop);
            }
            SetVertexMark(vertexloop, vertexnumber);
            vertexnumber++;
            vertexloop = OrderedTraverse();
        }
    }

    /// <summary>
    /// WriteElements() in parallel: the live triangles of each chunk of the
    /// pool are counted, so each chunk knows its first output number.
    /// </summary>
    private void WriteElementsParallel(int* tlist, double* talist)
    {
        // The pool's items in traversal order, as runs of consecutive slots.
        var runs = new System.Collections.Generic.List<(nint start, int count)>();
        int ib = triangles.itembytes;
        void** block = triangles.firstblock;
        int items = triangles.itemsfirstblock;
        while (block != null)
        {
            byte* first = (byte*)triangles.FirstItemOf(block);
            byte* end = first + (nint)items * ib;
            bool last = ((byte*)triangles.nextitem >= first) && ((byte*)triangles.nextitem <= end);
            int count = last ? (int)(((byte*)triangles.nextitem - first) / ib) : items;
            for (int s = 0; s < count; s += 65536)
            {
                runs.Add(((nint)(first + (nint)s * ib), Math.Min(65536, count - s)));
            }
            if (last)
            {
                break;
            }
            block = (void**)*block;
            items = triangles.itemsperblock;
        }
        int nruns = runs.Count;
        int[] firstindex = new int[nruns + 1];
        var po = new ParallelOptions { MaxDegreeOfParallelism = meshthreads };
        long dead = (long)triangles.maxitems - triangles.items;
        if (dead * 16 < triangles.maxitems)
        {
            // Few dead triangles (after Delaunay, just the ghosts): every dead
            // triangle is on the pool's dead stack, so subtract those from
            // each run instead of reading the whole pool twice.
            var order = new int[nruns];
            var starts = new nint[nruns];
            for (int r = 0; r < nruns; r++)
            {
                order[r] = r;
                starts[r] = runs[r].start;
                firstindex[r + 1] = runs[r].count;
            }
            Array.Sort(starts, order);
            for (void* d = triangles.deaditemstack; d != null; d = *(void**)d)
            {
                int r = Array.BinarySearch(starts, (nint)d);
                if (r < 0)
                {
                    r = ~r - 1;
                }
                firstindex[order[r] + 1]--;
            }
        }
        else
        {
            Parallel.For(0, nruns, po, r =>
            {
                byte* p = (byte*)runs[r].start;
                int live = 0;
                for (int i = 0; i < runs[r].count; i++)
                {
                    live += ((nint*)(p + (nint)i * ib))[1] != 0 ? 1 : 0;
                }
                firstindex[r + 1] = live;
            });
        }
        for (int r = 0; r < nruns; r++)
        {
            firstindex[r + 1] += firstindex[r];
        }
        Parallel.For(0, nruns, po, r =>
        {
            byte* p = (byte*)runs[r].start;
            int index = firstindex[r];
            Otri triangleloop;
            triangleloop.orient = 0;
            for (int i = 0; i < runs[r].count; i++)
            {
                triangleloop.tri = (nint*)(p + (nint)i * ib);
                if (Otri.DeadTri(triangleloop.tri))
                {
                    continue;
                }
                tlist[3 * index] = VertexMark(triangleloop.Org());
                tlist[3 * index + 1] = VertexMark(triangleloop.Dest());
                tlist[3 * index + 2] = VertexMark(triangleloop.Apex());
                for (int e = 0; e < eextras; e++)
                {
                    talist[(nint)index * eextras + e] = ElemAttribute(triangleloop, e);
                }
                index++;
            }
        });
    }
}
