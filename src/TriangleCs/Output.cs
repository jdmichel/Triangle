// In-memory transfer and output routines, and triangulatemesh().

using System;
using System.Diagnostics;
using System.Runtime.Intrinsics;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    public void TransferNodes(double* pointlist, double* pointattriblist, int* pointmarkerlist,
                              int numberofpoints, int numberofpointattribs)
    {
        invertices = numberofpoints;
        mesh_dim = 2;
        nextras = numberofpointattribs;
        readnodefile = false;
        if (invertices < 3)
        {
            Print("Error:  Input must have at least three input vertices.\n");
            throw new TriangleExitException(TriangleStatus.TooFewVertices);
        }
        InitializeVertexPool();

        int distinct = -1;
        if (UseParallel)
        {
            BoundingBoxParallel(pointlist);
            distinct = OrderInputParallel(pointlist);
        }
        else
        {
            for (int i = 0; i < invertices; i++)
            {
                double x = pointlist[2 * i];
                double y = pointlist[2 * i + 1];
                if (i == 0)
                {
                    xmin = xmax = x;
                    ymin = ymax = y;
                }
                else
                {
                    xmin = (x < xmin) ? x : xmin;
                    xmax = (x > xmax) ? x : xmax;
                    ymin = (y < ymin) ? y : ymin;
                    ymax = (y > ymax) ? y : ymax;
                }
            }
        }

        if (distinct < 0)
        {
            distinct = OrderInput(pointlist);
        }
        if (!matchtriangle)
        {
            // The same seed whichever ordering ran, so the output does not
            // depend on the number of threads.
            randomseed = 1;
        }
        sortedcount = distinct;
        undeads = invertices - distinct;

        // Lay the vertices out in divide-and-conquer order, then the duplicates.
        sortarray = (double**)Mem.Alloc((nuint)invertices * (nuint)sizeof(double*));
        inputvertex = (double**)Mem.Alloc((nuint)invertices * (nuint)sizeof(double*));
        // The sorted keys hold the distinct vertices' coordinates in this
        // order already, so read them sequentially instead of gathering from
        // pointlist (a cache miss per vertex).
        double* sortedx = (double*)sortkeys;
        double* sortedy = sortedx + invertices;
        if (!UseParallel || !TransferParallel(pointlist, pointattriblist, pointmarkerlist, numberofpointattribs, distinct))
        {
            for (int k = 0; k < invertices; k++)
            {
                int index = k < distinct ? keyindex[k] : duplicates[k - distinct];
                double* vertexloop = (double*)vertices.Alloc();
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
        }
        Mem.Free(sortkeys);
        sortkeys = null;
        keyindex = null;
        Mem.Free(duplicates);
        duplicates = null;
    }

    public void WriteNodes(double* plist, double* palist, int* pmlist)
    {
        if (!quiet)
        {
            Print("Writing vertices.\n");
        }
        if (UseParallel && !jettison)
        {
            WriteNodesParallel(plist, palist, pmlist);
            return;
        }
        int coordindex = 0;
        int attribindex = 0;
        OrderedTraversalInit();
        int vertexnumber = firstnumber;
        double* vertexloop = OrderedTraverse();
        while (vertexloop != null)
        {
            if (!jettison || (VertexType(vertexloop) != UNDEADVERTEX))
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
            }
            vertexloop = OrderedTraverse();
        }
    }

    public void NumberNodes()
    {
        OrderedTraversalInit();
        int vertexnumber = firstnumber;
        double* vertexloop = OrderedTraverse();
        while (vertexloop != null)
        {
            SetVertexMark(vertexloop, vertexnumber);
            if (!jettison || (VertexType(vertexloop) != UNDEADVERTEX))
            {
                vertexnumber++;
            }
            vertexloop = OrderedTraverse();
        }
    }

    public void WriteElements(int* tlist, double* talist)
    {
        if (!quiet)
        {
            Print("Writing triangles.\n");
        }
        if (UseParallel)
        {
            WriteElementsParallel(tlist, talist);
            return;
        }
        int vertexindex = 0;
        int attribindex = 0;
        triangles.TraversalInit();
        Otri triangleloop;
        triangleloop.tri = TriangleTraverse();
        triangleloop.orient = 0;
        while (triangleloop.tri != null)
        {
            tlist[vertexindex++] = VertexMark(triangleloop.Org());
            tlist[vertexindex++] = VertexMark(triangleloop.Dest());
            tlist[vertexindex++] = VertexMark(triangleloop.Apex());
            for (int i = 0; i < eextras; i++)
            {
                talist[attribindex++] = ElemAttribute(triangleloop, i);
            }
            triangleloop.tri = TriangleTraverse();
        }
    }

    public void WritePoly(int* slist, int* smlist)
    {
        if (!quiet)
        {
            Print("Writing segments.\n");
        }
        int index = 0;
        subsegs.TraversalInit();
        Osub subsegloop;
        subsegloop.ss = SubsegTraverse();
        subsegloop.ssorient = 0;
        int subsegnumber = firstnumber;
        while (subsegloop.ss != null)
        {
            slist[index++] = VertexMark(subsegloop.Sorg());
            slist[index++] = VertexMark(subsegloop.Sdest());
            if (!nobound)
            {
                smlist[subsegnumber - firstnumber] = subsegloop.Mark();
            }
            subsegloop.ss = SubsegTraverse();
            subsegnumber++;
        }
    }

    public void MakeTriBlocks()
    {
        int count = 0;
        for (void** block = triangles.firstblock; block != null; block = (void**)*block)
        {
            count++;
        }
        triblocks = (TriBlock*)Mem.Alloc((nuint)count * (nuint)sizeof(TriBlock));
        triblockcount = count;

        count = 0;
        int items = triangles.itemsfirstblock;
        for (void** block = triangles.firstblock; block != null; block = (void**)*block)
        {
            nuint alignptr = (nuint)(block + 1);
            nuint alignbytes = (nuint)triangles.alignbytes;
            triblocks[count].start = alignptr + alignbytes - (alignptr % alignbytes);
            triblocks[count].end = triblocks[count].start + (nuint)items * (nuint)triangles.itembytes;
            triblocks[count].order = count;
            count++;
            items = triangles.itemsperblock;
        }
        new Span<TriBlock>(triblocks, count).Sort(static (a, b) => a.start.CompareTo(b.start));
    }

    private TriBlock* TriBlockFind(nint* tri)
    {
        nuint address = (nuint)tri;
        int low = 0;
        int high = triblockcount - 1;
        while (low < high)
        {
            int middle = low + (high - low + 1) / 2;
            if (triblocks[middle].start <= address)
            {
                low = middle;
            }
            else
            {
                high = middle - 1;
            }
        }
        return &triblocks[low];
    }

    public void WriteEdges(int* elist, int* emlist)
    {
        if (!quiet)
        {
            Print("Writing edges.\n");
        }
        int index = 0;
        triangles.TraversalInit();
        Otri triangleloop;
        triangleloop.orient = 0;
        triangleloop.tri = TriangleTraverse();
        int edgenumber = firstnumber;
        TriBlock* block = null;
        while (triangleloop.tri != null)
        {
            if ((block == null) || ((nuint)triangleloop.tri < block->start) ||
                ((nuint)triangleloop.tri >= block->end))
            {
                block = TriBlockFind(triangleloop.tri);
            }
            for (triangleloop.orient = 0; triangleloop.orient < 3; triangleloop.orient++)
            {
                Otri trisym = triangleloop.Sym();
                bool first;
                if (trisym.tri == dummytri)
                {
                    first = true;
                }
                else if (((nuint)trisym.tri >= block->start) && ((nuint)trisym.tri < block->end))
                {
                    first = triangleloop.tri < trisym.tri;
                }
                else
                {
                    first = block->order < TriBlockFind(trisym.tri)->order;
                }
                if (first)
                {
                    elist[index++] = VertexMark(triangleloop.Org());
                    elist[index++] = VertexMark(triangleloop.Dest());
                    if (!nobound)
                    {
                        if (usesegments)
                        {
                            Osub checkmark = triangleloop.Tspivot();
                            emlist[edgenumber - firstnumber] =
                                checkmark.ss == dummysub ? 0 : checkmark.Mark();
                        }
                        else
                        {
                            emlist[edgenumber - firstnumber] = trisym.tri == dummytri ? 1 : 0;
                        }
                    }
                    edgenumber++;
                }
            }
            triangleloop.tri = TriangleTraverse();
        }
    }

    public void WriteNeighbors(int* nlist)
    {
        if (!quiet)
        {
            Print("Writing neighbors.\n");
        }
        int index = 0;
        triangles.TraversalInit();
        Otri triangleloop;
        triangleloop.orient = 0;
        triangleloop.tri = TriangleTraverse();
        int elementnumber = firstnumber;
        while (triangleloop.tri != null)
        {
            *(int*)(triangleloop.tri + 6) = elementnumber;
            triangleloop.tri = TriangleTraverse();
            elementnumber++;
        }
        *(int*)(dummytri + 6) = -1;

        triangles.TraversalInit();
        triangleloop.tri = TriangleTraverse();
        while (triangleloop.tri != null)
        {
            triangleloop.orient = 1;
            Otri trisym = triangleloop.Sym();
            int neighbor1 = *(int*)(trisym.tri + 6);
            triangleloop.orient = 2;
            trisym = triangleloop.Sym();
            int neighbor2 = *(int*)(trisym.tri + 6);
            triangleloop.orient = 0;
            trisym = triangleloop.Sym();
            int neighbor3 = *(int*)(trisym.tri + 6);
            nlist[index++] = neighbor1;
            nlist[index++] = neighbor2;
            nlist[index++] = neighbor3;
            triangleloop.tri = TriangleTraverse();
        }
    }

    // ---- The library interface --------------------------------------------

    private static void InvalidInput(string message)
    {
        Print($"Error:  {message}.\n");
        throw new TriangleExitException(TriangleStatus.InvalidInput);
    }

    private void ValidateInput(TriangulateIO input)
    {
        if (input.NumberOfPointAttributes < 0)
        {
            InvalidInput("numberofpointattributes is negative");
        }
        if (input.NumberOfPoints < 0)
        {
            InvalidInput("numberofpoints is negative");
        }
        if (input.NumberOfPoints < 3)
        {
            Print("Error:  Input must have at least three input vertices.\n");
            throw new TriangleExitException(TriangleStatus.TooFewVertices);
        }
        if (input.PointList == null)
        {
            InvalidInput("pointlist is NULL");
        }
        if ((input.NumberOfPointAttributes > 0) && (input.PointAttributeList == null))
        {
            InvalidInput("pointattributelist is NULL");
        }
        if (poly)
        {
            if ((input.NumberOfSegments < 0) ||
                ((input.NumberOfSegments > 0) && (input.SegmentList == null)))
            {
                InvalidInput("segmentlist is NULL or numberofsegments is negative");
            }
            if (noholes)
            {
                if (input.NumberOfHoles < 0)
                {
                    InvalidInput("numberofholes is negative");
                }
            }
            else if ((input.NumberOfHoles < 0) ||
                     ((input.NumberOfHoles > 0) && (input.HoleList == null)))
            {
                InvalidInput("holelist is NULL or numberofholes is negative");
            }
            if ((input.NumberOfRegions < 0) ||
                ((input.NumberOfRegions > 0) && (input.RegionList == null)))
            {
                InvalidInput("regionlist is NULL or numberofregions is negative");
            }
        }
        if (input.NumberOfPoints > int.MaxValue / 2)
        {
            InvalidInput("too many points");
        }

        // C# addition: the arrays must be as long as the counts say, since a
        // managed array, unlike a C pointer, knows its length.
        long n = input.NumberOfPoints;
        if ((input.PointList.LongLength < 2 * n) ||
            ((input.NumberOfPointAttributes > 0) &&
             (input.PointAttributeList.LongLength < n * input.NumberOfPointAttributes)) ||
            ((input.PointMarkerList != null) && (input.PointMarkerList.LongLength < n)))
        {
            InvalidInput("a point array is shorter than numberofpoints");
        }
        if (poly)
        {
            if (((input.NumberOfSegments > 0) && (input.SegmentList.LongLength < 2L * input.NumberOfSegments)) ||
                ((input.NumberOfSegments > 0) && (input.SegmentMarkerList != null) &&
                 (input.SegmentMarkerList.LongLength < input.NumberOfSegments)) ||
                (!noholes && (input.NumberOfHoles > 0) && (input.HoleList.LongLength < 2L * input.NumberOfHoles)) ||
                ((input.NumberOfRegions > 0) && (input.RegionList.LongLength < 4L * input.NumberOfRegions)))
            {
                InvalidInput("a segment, hole or region array is shorter than its count");
            }
        }

        if (!AllFinite(input.PointList, 2 * n))
        {
            Print("Error:  Input contains a NaN or infinite coordinate.\n");
            throw new TriangleExitException(TriangleStatus.NonFinite);
        }
    }

    /// <summary>Whether the first <paramref name="count"/> values are finite (x - x == 0).</summary>
    private bool AllFinite(double[] values, long count)
    {
        fixed (double* p = values)
        {
            double* pl = p;
            if ((meshthreads > 1) && (count >= 2 * ParallelMinVertices))
            {
                int bad = 0;
                int chunks = Math.Min(meshthreads * 4, (int)(count / 65536) + 1);
                System.Threading.Tasks.Parallel.For(0, chunks,
                    new System.Threading.Tasks.ParallelOptions { MaxDegreeOfParallelism = meshthreads }, c =>
                {
                    long lo = count * c / chunks, hi = count * (c + 1) / chunks;
                    if (!FiniteRange(pl + lo, hi - lo))
                    {
                        bad = 1;
                    }
                });
                return bad == 0;
            }
            return FiniteRange(pl, count);
        }
    }

    private static bool FiniteRange(double* p, long count)
    {
        long i = 0;
        Vector256<double> acc = Vector256<double>.Zero;
        for (; i + 4 <= count; i += 4)
        {
            Vector256<double> v = Vector256.Load(p + i);
            // NaN and infinity give NaN, which sticks in the sum.
            acc += v - v;
        }
        bool ok = Vector256.EqualsAll(acc, Vector256<double>.Zero);
        for (; i < count; i++)
        {
            ok &= p[i] - p[i] == 0.0;
        }
        return ok;
    }

    private static T[] OutputArray<T>(T[] existing, long count, int per) where T : unmanaged
    {
        long length = count * per;
        if ((existing != null) && (existing.LongLength >= length))
        {
            return existing;
        }
        return GC.AllocateUninitializedArray<T>(checked((int)length));
    }

    private static long Ms(long from, long to) => (to - from) * 1000 / Stopwatch.Frequency;

    public void TriangulateMesh(string triswitches, TriangulateIO input, TriangulateIO output)
    {
        long tv0 = Stopwatch.GetTimestamp(), tv1 = 0, tv2 = 0, tv3 = 0, tv4 = 0, tv5 = 0;

        ParseCommandLine(triswitches);
        ValidateInput(input);
        steinerleft = steiner;

        fixed (double* pointlist = input.PointList)
        fixed (double* pointattriblist = input.PointAttributeList)
        fixed (int* pointmarkerlist = input.PointMarkerList)
        fixed (int* segmentlist = input.SegmentList)
        fixed (int* segmentmarkerlist = input.SegmentMarkerList)
        fixed (double* holelist = input.HoleList)
        fixed (double* regionlist = input.RegionList)
        {
            TransferNodes(pointlist, pointattriblist, pointmarkerlist,
                          input.NumberOfPoints, input.NumberOfPointAttributes);

            if (!quiet)
            {
                tv1 = Stopwatch.GetTimestamp();
            }

            hullsize = Delaunay();

            if (!quiet)
            {
                tv2 = Stopwatch.GetTimestamp();
                Print($"Delaunay milliseconds:  {Ms(tv1, tv2)}\n");
            }

            if (usesegments)
            {
                checksegments = true;
                FormSkeleton(segmentlist, segmentmarkerlist, input.NumberOfSegments);
            }

            if (!quiet)
            {
                tv3 = Stopwatch.GetTimestamp();
                if (usesegments)
                {
                    Print($"Segment milliseconds:  {Ms(tv2, tv3)}\n");
                }
            }

            if (poly && (triangles.items > 0))
            {
                holes = input.NumberOfHoles;
                regions = input.NumberOfRegions;
                CarveHoles(holelist, holes, regionlist, regions);
            }
            else
            {
                holes = 0;
                regions = 0;
            }

            if (!quiet)
            {
                tv4 = Stopwatch.GetTimestamp();
                if (poly)
                {
                    Print($"Hole milliseconds:  {Ms(tv3, tv4)}\n");
                }
            }

            if (quality && (triangles.items > 0))
            {
                RefineQuality();
            }

            if (!quiet)
            {
                tv5 = Stopwatch.GetTimestamp();
                if (quality)
                {
                    Print($"Quality milliseconds:  {Ms(tv4, tv5)}\n");
                }
            }
        }

        long edgecount = (3L * triangles.items + hullsize) / 2L;
        if (edgecount > int.MaxValue)
        {
            Print("Internal error in triangulate():\n");
            Print("  The mesh has too many edges for the output's counts.\n");
            InternalError();
        }
        edges = (int)edgecount;

        if (!quiet)
        {
            Print("\n");
        }

        int outvertices = jettison ? vertices.items - undeads : vertices.items;
        output.NumberOfPoints = outvertices;
        output.NumberOfPointAttributes = nextras;
        output.NumberOfTriangles = triangles.items;
        output.NumberOfCorners = 3;
        output.NumberOfTriangleAttributes = eextras;
        output.NumberOfEdges = edges;
        output.NumberOfSegments = usesegments ? subsegs.items : hullsize;

        bool writenodefile = !(nonodewritten || (noiterationnum && readnodefile));
        bool writepolyfile = (poly || convex) && !(nopolywritten || noiterationnum);

        if (writenodefile)
        {
            output.PointList = OutputArray(output.PointList, outvertices, 2);
            if (nextras > 0)
            {
                output.PointAttributeList = OutputArray(output.PointAttributeList, outvertices, nextras);
            }
            if (!nobound)
            {
                output.PointMarkerList = OutputArray(output.PointMarkerList, outvertices, 1);
            }
        }
        if (!noelewritten)
        {
            output.TriangleList = OutputArray(output.TriangleList, triangles.items, 3);
            if (eextras > 0)
            {
                output.TriangleAttributeList = OutputArray(output.TriangleAttributeList, triangles.items, eextras);
            }
        }
        if (writepolyfile)
        {
            output.SegmentList = OutputArray(output.SegmentList, subsegs.items, 2);
            if (!nobound)
            {
                output.SegmentMarkerList = OutputArray(output.SegmentMarkerList, subsegs.items, 1);
            }
        }
        if (edgesout)
        {
            output.EdgeList = OutputArray(output.EdgeList, edges, 2);
            if (!nobound)
            {
                output.EdgeMarkerList = OutputArray(output.EdgeMarkerList, edges, 1);
            }
            MakeTriBlocks();
        }
        if (neighbors)
        {
            output.NeighborList = OutputArray(output.NeighborList, triangles.items, 3);
        }

        if (writenodefile)
        {
            fixed (double* plist = output.PointList)
            fixed (double* palist = output.PointAttributeList)
            fixed (int* pmlist = output.PointMarkerList)
            {
                WriteNodes(plist, palist, pmlist);
            }
        }
        else
        {
            if (!quiet)
            {
                Print("NOT writing vertices.\n");
            }
            NumberNodes();
        }
        if (noelewritten)
        {
            if (!quiet)
            {
                Print("NOT writing triangles.\n");
            }
        }
        else
        {
            fixed (int* tlist = output.TriangleList)
            fixed (double* talist = output.TriangleAttributeList)
            {
                WriteElements(tlist, talist);
            }
        }
        if (poly || convex)
        {
            if (!writepolyfile)
            {
                if (!quiet)
                {
                    Print("NOT writing segments.\n");
                }
            }
            else
            {
                fixed (int* slist = output.SegmentList)
                fixed (int* smlist = output.SegmentMarkerList)
                {
                    WritePoly(slist, smlist);
                }
                output.NumberOfHoles = holes;
                output.NumberOfRegions = regions;
                if (poly)
                {
                    output.HoleList = input.HoleList;
                    output.RegionList = input.RegionList;
                }
                else
                {
                    output.HoleList = null;
                    output.RegionList = null;
                }
            }
        }
        if (edgesout)
        {
            fixed (int* elist = output.EdgeList)
            fixed (int* emlist = output.EdgeMarkerList)
            {
                WriteEdges(elist, emlist);
            }
        }
        if (neighbors)
        {
            fixed (int* nlist = output.NeighborList)
            {
                WriteNeighbors(nlist);
            }
        }

        if (!quiet)
        {
            long tv6 = Stopwatch.GetTimestamp();
            Print($"\nOutput milliseconds:  {Ms(tv5, tv6)}\n");
            Print($"Total running milliseconds:  {Ms(tv0, tv6)}\n");
        }
    }
}
