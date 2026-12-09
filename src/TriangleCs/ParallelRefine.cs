// Quality refinement on many threads (MeshingMode.ParallelRefinement).
//
// The domain is cut into regions, and the regions are refined at the same
// time, each by its own worker, in the one mesh:
//
// 1. Coarse pass.  Ordinary refinement with every area limit multiplied by a
//    power of two, so that the mesh has a few hundred triangles per region.
// 2. Cuts.  Recursive coordinate bisection splits the coarse triangles into
//    regions of about equal final size (area / area limit).  The edges between
//    regions become locked subsegments (marker LockMark), which nothing splits
//    or flips, and are split beforehand into pieces about as long as the side
//    of an equilateral triangle at the area limit.
// 3. Workers.  One Mesh per region, with its own pools and queues, works on
//    the shared mesh.  Nothing a worker does crosses a locked subsegment:
//    point location stops at subsegments, flips stop at subsegments,
//    TestTriangle()'s walks around a vertex stop at the first subsegment, and
//    CheckSeg4Encroach() ignores locked ones.  So no two workers touch the
//    same triangle, and each region's result depends only on the region.
// 4. Cleanup.  The workers' pools are spliced into the mesh's, the locks are
//    removed (input segments that lay on a cut get their markers back), Lawson
//    flips restore the Delaunay property across the old cuts, and ordinary
//    sequential refinement fixes the few triangles near the cuts that stayed
//    bad because their circumcenters lay across a lock.
//
// The number of regions follows the expected size of the mesh, not the number
// of threads, so the output is the same for any number of threads.

using System;
using System.Collections.Generic;
using System.Runtime.ExceptionServices;
using System.Threading.Tasks;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    /// <summary>Marker of the locked subsegments along the cuts between regions.</summary>
    internal const int LockMark = int.MinValue + 0x10C4;

    /// <summary>MeshingMode.ParallelRefinement.</summary>
    public bool parallelrefine;

    /// <summary>Locked subsegments exist: CheckSeg4Encroach() and InsertVertex() leave them alone.</summary>
    public bool locking;

    /// <summary>Expected final triangles per region.</summary>
    internal static int RefineRegionTriangles = 30000;

    /// <summary>Meshes expected to be smaller than this are refined sequentially.</summary>
    internal static int RefineMinTriangles = 100000;

    /// <summary>Coarse triangles per region after the coarse pass.</summary>
    internal static int CoarsePerRegion = 75;

    /// <summary>Length of the pieces of a cut, times the square root of the area limit.</summary>
    internal static double CutSpacing = 1.2;

    /// <summary>Test hook: what the last parallel refinement did.</summary>
    internal static string LastRefineReport = "";

    /// <summary>Quality refinement: enforcequality(), split into regions when that is asked for and worthwhile.</summary>
    public void RefineQuality()
    {
        if (!parallelrefine || !(fixedarea || vararea) || (steiner >= 0) || !TryParallelRefine())
        {
            EnforceQuality();
        }
    }

    /// <summary>The area limit of a triangle: the smaller of -a's and its regional one, or +infinity.</summary>
    private double AreaLimit(in Otri t)
    {
        double limit = fixedarea ? maxarea : double.PositiveInfinity;
        if (vararea)
        {
            double bound = AreaBound(t);
            if ((bound > 0.0) && (bound < limit))
            {
                limit = bound;
            }
        }
        return limit;
    }

    private static double TriArea(in Otri t)
    {
        double* a = t.Org();
        double* b = t.Dest();
        double* c = t.Apex();
        return 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));
    }

    /// <summary>Multiplies every area limit by <paramref name="scale"/>, a power of two, so it can be undone exactly.</summary>
    private void ScaleAreaLimits(double scale)
    {
        if (fixedarea)
        {
            maxarea *= scale;
        }
        if (vararea)
        {
            triangles.TraversalInit();
            Otri t;
            t.orient = 0;
            for (t.tri = TriangleTraverse(); t.tri != null; t.tri = TriangleTraverse())
            {
                double bound = AreaBound(t);
                if (bound > 0.0)
                {
                    SetAreaBound(t, bound * scale);
                }
            }
        }
    }

    private List<nint> LiveTriangles()
    {
        var list = new List<nint>(triangles.items);
        triangles.TraversalInit();
        for (nint* t = TriangleTraverse(); t != null; t = TriangleTraverse())
        {
            list.Add((nint)t);
        }
        return list;
    }

    private bool TryParallelRefine()
    {
        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
        // Expected size: about 1.6 triangles per area limit's worth of area.
        double expected = 0.0;
        {
            triangles.TraversalInit();
            Otri t;
            t.orient = 0;
            for (t.tri = TriangleTraverse(); t.tri != null; t.tri = TriangleTraverse())
            {
                double limit = AreaLimit(t);
                if (double.IsPositiveInfinity(limit))
                {
                    // A region without an area limit: its size is unknown.
                    return false;
                }
                expected += TriArea(t) / limit;
            }
        }
        expected *= 1.6;
        if (expected < RefineMinTriangles)
        {
            return false;
        }
        int regioncount = (int)Math.Clamp(expected / RefineRegionTriangles, 2.0, 4096.0);
        double scale = 1.0;
        while (scale * 2.0 <= expected / ((double)CoarsePerRegion * regioncount))
        {
            scale *= 2.0;
        }
        if (scale < 4.0)
        {
            return false;
        }

        // 1. Coarse pass.
        bool wasquiet = quiet;
        quiet = true;
        ScaleAreaLimits(scale);
        EnforceQuality();
        FreeQualityState();
        ScaleAreaLimits(1.0 / scale);
        long t1 = System.Diagnostics.Stopwatch.GetTimestamp();

        // 2. Cuts.
        List<nint> coarse = LiveTriangles();
        int[] part = Partition(coarse, regioncount);
        // Indexes, not addresses, so that the cuts do not depend on where the pools' blocks are.
        var indexof = new Dictionary<nint, int>(coarse.Count);
        for (int i = 0; i < coarse.Count; i++)
        {
            indexof[coarse[i]] = i;
        }
        locking = true;
        var restore = new List<(nint vertex, int mark, int type)>();
        var restored = new HashSet<nint>();
        var realmarks = new Dictionary<(nint, nint), int>();
        var cuts = new List<(nint ss, double limit)>();
        for (int i = 0; i < coarse.Count; i++)
        {
            for (int o = 0; o < 3; o++)
            {
                Otri e = new Otri((nint*)coarse[i], o);
                Otri nb = e.Sym();
                if ((nb.tri == dummytri) || !indexof.TryGetValue((nint)nb.tri, out int j) ||
                    (j < i) || (part[j] == part[i]))
                {
                    continue;
                }
                double* eorg = e.Org();
                double* edest = e.Dest();
                PinCutVertex(eorg, restore, restored);
                PinCutVertex(edest, restore, restored);
                Osub s = e.Tspivot();
                if (s.ss != dummysub)
                {
                    // An input segment on the cut: lock it for now.
                    realmarks[SegmentKey(s)] = s.Mark();
                    s.SetMark(LockMark);
                }
                else
                {
                    s = new Osub(MakeSubseg(), 0);
                    s.SetSorg(edest);
                    s.SetSdest(eorg);
                    s.SetSegorg(edest);
                    s.SetSegdest(eorg);
                    Osub.Tsbond(e, s);
                    Osub back = s.Ssym();
                    Osub.Tsbond(nb, back);
                    s.SetMark(LockMark);
                }
                cuts.Add(((nint)s.ss, Math.Min(AreaLimit(e), AreaLimit(nb))));
            }
        }

        // Split the cuts into pieces short enough that the triangles along them
        // can meet the area limit without splitting them.
        badsubsegs.Init(sizeof(BadSubseg), BADSUBSEGPERBLOCK, BADSUBSEGPERBLOCK, 0);
        int cutpoints = 0;
        foreach (var (ss, limit) in cuts)
        {
            Osub cur = new Osub((nint*)ss, 0);
            double* a = cur.Sorg();
            double* b = cur.Sdest();
            bool real = realmarks.TryGetValue(SegmentKey(cur), out int realmark);
            double length = Math.Sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]));
            int pieces = (int)Math.Ceiling(length / (CutSpacing * Math.Sqrt(limit)));
            for (int j = 1; j < pieces; j++)
            {
                double split = (double)j / pieces;
                double* newvertex = (double*)vertices.Alloc();
                for (int i = 0; i < 2 + nextras; i++)
                {
                    newvertex[i] = a[i] + split * (b[i] - a[i]);
                }
                if (!noexact)
                {
                    // Onto the line through a and b, as SplitEncSegs() does.
                    double multiplier = CounterClockwise(a, b, newvertex);
                    double divisor = (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]);
                    if ((multiplier != 0.0) && (divisor != 0.0))
                    {
                        multiplier = multiplier / divisor;
                        if (!double.IsNaN(multiplier))
                        {
                            newvertex[0] += multiplier * (b[1] - a[1]);
                            newvertex[1] += multiplier * (a[0] - b[0]);
                        }
                    }
                }
                int mark = real ? realmark : 0;
                SetVertexMark(newvertex, mark);
                SetVertexType(newvertex, SEGMENTVERTEX);
                Otri instri = cur.Stpivot();
                Osub splitseg = cur;
                InsertVertexResult success = InsertVertex(newvertex, ref instri, &splitseg, true, false);
                if ((success != InsertVertexResult.Successful) && (success != InsertVertexResult.Encroaching))
                {
                    InternalError();
                }
                restore.Add(((nint)newvertex, mark, real ? SEGMENTVERTEX : FREEVERTEX));
                restored.Add((nint)newvertex);
                cur = splitseg;
                cur.SnextSelf();
                cutpoints++;
            }
        }
        // The new vertices may encroach upon input segments.  Splitting them
        // can delete free vertices from the coarse pass, which tests the new
        // triangles, so the bad triangle queues must exist (the workers test
        // every triangle again anyway).
        InitBadTriQueues();
        SplitEncSegs(false);
        FreeQualityState();
        long t2 = System.Diagnostics.Stopwatch.GetTimestamp();

        // 3. Workers, one per connected region.
        List<List<nint>> regionlists = Regions();
        // Detach the regions: across a cut, bond() would otherwise write into
        // the other region's triangles while its worker reuses or flips them.
        // Each side of a locked subsegment keeps its own triangle slot current.
        var locked = new List<nint>();
        subsegs.TraversalInit();
        for (nint* ss = SubsegTraverse(); ss != null; ss = SubsegTraverse())
        {
            Osub s = new Osub(ss, 0);
            if (s.Mark() == LockMark)
            {
                locked.Add((nint)ss);
                Otri left = s.Stpivot();
                Otri right = s.Ssym().Stpivot();
                if (left.tri != dummytri)
                {
                    Dissolve(left);
                }
                if (right.tri != dummytri)
                {
                    Dissolve(right);
                }
            }
        }
        var workers = new Mesh[regionlists.Count];
        var order = new int[regionlists.Count];
        for (int r = 0; r < order.Length; r++)
        {
            order[r] = r;
        }
        Array.Sort(order, (x, y) => regionlists[y].Count.CompareTo(regionlists[x].Count));
        Exception failure = null;
        try
        {
            Parallel.For(0, order.Length, new ParallelOptions { MaxDegreeOfParallelism = meshthreads }, k =>
            {
                int r = order[k];
                Mesh w = CreateRefineWorker();
                workers[r] = w;
                w.RefineRegion(regionlists[r]);
            });
        }
        catch (AggregateException e)
        {
            failure = e.InnerExceptions[0];
        }
        long t3 = System.Diagnostics.Stopwatch.GetTimestamp();

        // 4. Cleanup.
        int vmi = vertexmarkindex;
        foreach (Mesh w in workers)
        {
            if (w == null)
            {
                continue;
            }
            triangles.Absorb(ref w.triangles, p => Otri.KillTri((nint*)p));
            subsegs.Absorb(ref w.subsegs, p => Osub.KillSubseg((nint*)p));
            vertices.Absorb(ref w.vertices, p => ((int*)p)[vmi + 1] = DEADVERTEX);
            hullsize += w.hullsize;
            if ((w.fault != TriangleStatus.Ok) && (fault == TriangleStatus.Ok))
            {
                fault = w.fault;
            }
            w.FreeQualityState();
        }
        if (failure != null)
        {
            ExceptionDispatchInfo.Capture(failure).Throw();
        }
        ReportFault();

        // Reattach the regions.
        foreach (nint ss in locked)
        {
            Osub s = new Osub((nint*)ss, 0);
            Otri left = s.Stpivot();
            Otri right = s.Ssym().Stpivot();
            if ((left.tri != dummytri) && (right.tri != dummytri))
            {
                Otri.Bond(left, right);
            }
        }

        // Remove the locks, then make the old cuts Delaunay again.
        locking = false;
        var flipstack = new Stack<Otri>();
        subsegs.TraversalInit();
        for (nint* ss = SubsegTraverse(); ss != null; ss = SubsegTraverse())
        {
            Osub s = new Osub(ss, 0);
            if (s.Mark() != LockMark)
            {
                continue;
            }
            if (realmarks.TryGetValue(SegmentKey(s), out int realmark))
            {
                s.SetMark(realmark);
                continue;
            }
            Otri left = s.Stpivot();
            Otri right = s.Ssym().Stpivot();
            if (left.tri != dummytri)
            {
                Tsdissolve(left);
                flipstack.Push(left);
            }
            if (right.tri != dummytri)
            {
                Tsdissolve(right);
            }
            SubsegDealloc(ss);
        }
        foreach (var (v, mark, type) in restore)
        {
            SetVertexMark((double*)v, mark);
            SetVertexType((double*)v, type);
        }
        int flips = LawsonFlips(flipstack);
        long t4 = System.Diagnostics.Stopwatch.GetTimestamp();

        int before = triangles.items;
        EnforceQuality(true);
        quiet = wasquiet;
        long t5 = System.Diagnostics.Stopwatch.GetTimestamp();
        double f = 1000.0 / System.Diagnostics.Stopwatch.Frequency;
        LastRefineReport = $"regions {regionlists.Count} (asked {regioncount}), scale {scale}, coarse {coarse.Count} tris, " +
                           $"cut points {cutpoints}, flips {flips}, cleanup +{triangles.items - before} tris | ms: " +
                           $"coarse {(t1 - t0) * f:F1} cuts {(t2 - t1) * f:F1} workers {(t3 - t2) * f:F1} " +
                           $"merge+unlock {(t4 - t3) * f:F1} cleanup {(t5 - t4) * f:F1}";
        return true;
    }

    /// <summary>
    /// Notes a cut vertex's marker and type, to restore after the cuts go, and
    /// makes a free one a segment vertex: SplitEncSegs() deletes free vertices.
    /// </summary>
    private void PinCutVertex(double* v, List<(nint vertex, int mark, int type)> restore, HashSet<nint> restored)
    {
        if (restored.Add((nint)v))
        {
            restore.Add(((nint)v, VertexMark(v), VertexType(v)));
            if (VertexType(v) == FREEVERTEX)
            {
                SetVertexType(v, SEGMENTVERTEX);
            }
        }
    }

    /// <summary>An input segment's identity, the same from either side and after splits.</summary>
    private static (nint, nint) SegmentKey(Osub s)
    {
        nint a = (nint)s.Segorg(), b = (nint)s.Segdest();
        return a < b ? (a, b) : (b, a);
    }

    /// <summary>
    /// Recursive coordinate bisection of the triangles by centroid into
    /// <paramref name="count"/> parts of about equal weight (area / area limit).
    /// </summary>
    private int[] Partition(List<nint> tris, int count)
    {
        int n = tris.Count;
        var cx = new double[n];
        var cy = new double[n];
        var w = new double[n];
        for (int i = 0; i < n; i++)
        {
            Otri t = new Otri((nint*)tris[i], 0);
            double* a = t.Org();
            double* b = t.Dest();
            double* c = t.Apex();
            cx[i] = (a[0] + b[0] + c[0]) / 3.0;
            cy[i] = (a[1] + b[1] + c[1]) / 3.0;
            w[i] = TriArea(t) / AreaLimit(t);
        }
        var idx = new int[n];
        for (int i = 0; i < n; i++)
        {
            idx[i] = i;
        }
        var part = new int[n];
        var keys = new double[n];
        Bisect(idx, keys, 0, n, 0, count, cx, cy, w, part);
        return part;
    }

    private static void Bisect(int[] idx, double[] keys, int lo, int hi, int first, int count,
                               double[] cx, double[] cy, double[] w, int[] part)
    {
        if ((count <= 1) || (hi - lo <= 1))
        {
            for (int i = lo; i < hi; i++)
            {
                part[idx[i]] = first;
            }
            return;
        }
        double xlo = double.MaxValue, xhi = double.MinValue, ylo = double.MaxValue, yhi = double.MinValue, total = 0.0;
        for (int i = lo; i < hi; i++)
        {
            int k = idx[i];
            xlo = Math.Min(xlo, cx[k]);
            xhi = Math.Max(xhi, cx[k]);
            ylo = Math.Min(ylo, cy[k]);
            yhi = Math.Max(yhi, cy[k]);
            total += w[k];
        }
        double[] axis = (xhi - xlo >= yhi - ylo) ? cx : cy;
        for (int i = lo; i < hi; i++)
        {
            keys[i] = axis[idx[i]];
        }
        // Array.Sort is deterministic, so the parts are too.
        Array.Sort(keys, idx, lo, hi - lo);
        int c1 = count / 2;
        double target = total * c1 / count, sum = 0.0;
        int mid = lo;
        while ((mid < hi - 1) && (sum + w[idx[mid]] <= target))
        {
            sum += w[idx[mid]];
            mid++;
        }
        if (mid == lo)
        {
            mid = lo + 1;
        }
        Bisect(idx, keys, lo, mid, first, c1, cx, cy, w, part);
        Bisect(idx, keys, mid, hi, first + c1, count - c1, cx, cy, w, part);
    }

    /// <summary>The live triangles grouped into the regions the locked subsegments separate.</summary>
    private List<List<nint>> Regions()
    {
        var seen = new HashSet<nint>(triangles.items);
        var result = new List<List<nint>>();
        var queue = new Queue<nint>();
        triangles.TraversalInit();
        for (nint* start = TriangleTraverse(); start != null; start = TriangleTraverse())
        {
            if (!seen.Add((nint)start))
            {
                continue;
            }
            var list = new List<nint>();
            queue.Enqueue((nint)start);
            while (queue.Count > 0)
            {
                nint t = queue.Dequeue();
                list.Add(t);
                for (int o = 0; o < 3; o++)
                {
                    Otri e = new Otri((nint*)t, o);
                    Otri nb = e.Sym();
                    if (nb.tri == dummytri)
                    {
                        continue;
                    }
                    Osub s = e.Tspivot();
                    if ((s.ss != dummysub) && (s.Mark() == LockMark))
                    {
                        continue;
                    }
                    if (seen.Add((nint)nb.tri))
                    {
                        queue.Enqueue((nint)nb.tri);
                    }
                }
            }
            result.Add(list);
        }
        return result;
    }

    /// <summary>A Mesh with this one's settings and mesh memory but its own pools and queues.</summary>
    private Mesh CreateRefineWorker()
    {
        var w = new Mesh();
        w.TriangleInit();
        w.poly = poly;
        w.quality = quality;
        w.vararea = vararea;
        w.fixedarea = fixedarea;
        w.regionattrib = regionattrib;
        w.convex = convex;
        w.noexact = noexact;
        w.nobisect = nobisect;
        w.steiner = steiner;
        w.steinerleft = -1;
        w.minangle = minangle;
        w.goodangle = goodangle;
        w.offconstant = offconstant;
        w.maxarea = maxarea;
        w.quiet = true;
        w.verbose = 0;
        w.usesegments = usesegments;
        w.mesh_dim = mesh_dim;
        w.nextras = nextras;
        w.eextras = eextras;
        w.vertexmarkindex = vertexmarkindex;
        w.vertex2triindex = vertex2triindex;
        w.elemattribindex = elemattribindex;
        w.areaboundindex = areaboundindex;
        w.checksegments = checksegments;
        w.dummytri = dummytri;
        w.dummysub = dummysub;
        w.invertices = invertices;
        w.matchtriangle = false;
        w.locking = true;
        w.triangles.Init(triangles.itembytes, TRIPERBLOCK, TRIPERBLOCK, triangles.alignbytes);
        w.subsegs.Init(subsegs.itembytes, SUBSEGPERBLOCK, SUBSEGPERBLOCK, subsegs.alignbytes);
        w.vertices.Init(vertices.itembytes, VERTEXPERBLOCK, VERTEXPERBLOCK, vertices.alignbytes);
        return w;
    }

    /// <summary>A worker's refinement of the triangles of one region.</summary>
    private void RefineRegion(List<nint> tris)
    {
        badsubsegs.Init(sizeof(BadSubseg), BADSUBSEGPERBLOCK, BADSUBSEGPERBLOCK, 0);
        InitBadTriQueues();
        Otri t;
        t.orient = 0;
        foreach (nint tri in tris)
        {
            t.tri = (nint*)tri;
            TestTriangle(t);
        }
        flipstackers.Init(sizeof(FlipStacker), FLIPSTACKERPERBLOCK, FLIPSTACKERPERBLOCK, 0);
        checkquality = true;
        RefineLoop();
    }

    /// <summary>
    /// Lawson's flips from the given edges until every edge that is not a
    /// subsegment is locally Delaunay.  Returns the number of flips.
    /// </summary>
    private int LawsonFlips(Stack<Otri> stack)
    {
        int flips = 0;
        while (stack.Count > 0)
        {
            Otri e = stack.Pop();
            if (Otri.DeadTri(e.tri))
            {
                continue;
            }
            Osub s = e.Tspivot();
            if (s.ss != dummysub)
            {
                continue;
            }
            Otri top = e.Sym();
            if (top.tri == dummytri)
            {
                continue;
            }
            if (InCircle(e.Org(), e.Dest(), e.Apex(), top.Apex()) <= 0.0)
            {
                continue;
            }
            Flip(ref e);
            flips++;
            Otri other = e.Sym();
            stack.Push(e.Lnext());
            stack.Push(e.Lprev());
            stack.Push(other.Lnext());
            stack.Push(other.Lprev());
        }
        return flips;
    }

    /// <summary>TallyFaces() on many threads: the bad triangles are found in parallel and queued in pool order.</summary>
    private void TallyFacesParallel()
    {
        var runs = new List<(nint start, int count)>();
        int ib = triangles.itembytes;
        void** block = triangles.firstblock;
        int items = triangles.itemsfirstblock;
        while (block != null)
        {
            byte* first = (byte*)triangles.FirstItemOf(block);
            byte* end = first + (nint)items * ib;
            bool last = ((byte*)triangles.nextitem >= first) && ((byte*)triangles.nextitem <= end);
            int count = last ? (int)(((byte*)triangles.nextitem - first) / ib) : items;
            for (int s = 0; s < count; s += 16384)
            {
                runs.Add(((nint)(first + (nint)s * ib), Math.Min(16384, count - s)));
            }
            if (last)
            {
                break;
            }
            block = (void**)*block;
            items = triangles.itemsperblock;
        }
        var found = new List<(nint tri, double minedge)>[runs.Count];
        Parallel.For(0, runs.Count, new ParallelOptions { MaxDegreeOfParallelism = meshthreads }, r =>
        {
            var list = new List<(nint, double)>();
            byte* p = (byte*)runs[r].start;
            Otri t;
            t.orient = 0;
            for (int i = 0; i < runs[r].count; i++)
            {
                t.tri = (nint*)(p + (nint)i * ib);
                if (!Otri.DeadTri(t.tri) && IsBadTriangle(t, out double minedge))
                {
                    list.Add(((nint)t.tri, minedge));
                }
            }
            found[r] = list;
        });
        foreach (var list in found)
        {
            foreach (var (tri, minedge) in list)
            {
                Otri t = new Otri((nint*)tri, 0);
                EnqueueBadTri(t, minedge, t.Apex(), t.Org(), t.Dest());
            }
        }
    }
}
