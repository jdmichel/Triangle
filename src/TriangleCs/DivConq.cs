// Divide-and-conquer Delaunay triangulation.

using System;
using System.Globalization;
using System.Threading.Tasks;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    /// <summary>printf's %.12g, near enough for messages.</summary>
    public static string G12(double x) =>
        x.ToString("G12", CultureInfo.InvariantCulture).Replace('E', 'e');

    /// <summary>
    /// mergehulls().  The two triangles it creates go in the pool slots at
    /// <paramref name="tris"/>: the base edge's first, the closing triangle's next.
    /// </summary>
    public void MergeHulls(ref Otri farleft, ref Otri innerleft, ref Otri innerright, ref Otri farright, int axis,
                           byte* tris)
    {
        Otri leftcand, rightcand, baseedge, nextedge;
        Otri sidecasing, topcasing, outercasing, checkedge;
        double* innerleftdest = innerleft.Dest();
        double* innerleftapex = innerleft.Apex();
        double* innerrightorg = innerright.Org();
        double* innerrightapex = innerright.Apex();
        double* farleftpt;
        double* farrightpt;
        double* farleftapex;
        double* farrightapex;
        double* lowerleft;
        double* lowerright;
        double* upperleft;
        double* upperright;
        double* nextapex;
        double* checkvertex;
        bool changemade, badedge, leftfinished, rightfinished;

        if (dwyer && (axis == 1))
        {
            farleftpt = farleft.Org();
            farleftapex = farleft.Apex();
            farrightpt = farright.Dest();
            farrightapex = farright.Apex();
            while (farleftapex[1] < farleftpt[1])
            {
                farleft.LnextSelf();
                farleft.SymSelf();
                farleftpt = farleftapex;
                farleftapex = farleft.Apex();
            }
            checkedge = innerleft.Sym();
            checkvertex = checkedge.Apex();
            while (checkvertex[1] > innerleftdest[1])
            {
                innerleft = checkedge.Lnext();
                innerleftapex = innerleftdest;
                innerleftdest = checkvertex;
                checkedge = innerleft.Sym();
                checkvertex = checkedge.Apex();
            }
            while (innerrightapex[1] < innerrightorg[1])
            {
                innerright.LnextSelf();
                innerright.SymSelf();
                innerrightorg = innerrightapex;
                innerrightapex = innerright.Apex();
            }
            checkedge = farright.Sym();
            checkvertex = checkedge.Apex();
            while (checkvertex[1] > farrightpt[1])
            {
                farright = checkedge.Lnext();
                farrightapex = farrightpt;
                farrightpt = checkvertex;
                checkedge = farright.Sym();
                checkvertex = checkedge.Apex();
            }
        }
        do
        {
            changemade = false;
            if (CounterClockwise(innerleftdest, innerleftapex, innerrightorg) > 0.0)
            {
                innerleft.LprevSelf();
                innerleft.SymSelf();
                innerleftdest = innerleftapex;
                innerleftapex = innerleft.Apex();
                changemade = true;
            }
            if (CounterClockwise(innerrightapex, innerrightorg, innerleftdest) > 0.0)
            {
                innerright.LnextSelf();
                innerright.SymSelf();
                innerrightorg = innerrightapex;
                innerrightapex = innerright.Apex();
                changemade = true;
            }
        } while (changemade);

        leftcand = innerleft.Sym();
        rightcand = innerright.Sym();
        baseedge = new Otri(InitTriangle((nint*)tris), 0);
        Otri.Bond(baseedge, innerleft);
        baseedge.LnextSelf();
        Otri.Bond(baseedge, innerright);
        baseedge.LnextSelf();
        baseedge.SetOrg(innerrightorg);
        baseedge.SetDest(innerleftdest);

        farleftpt = farleft.Org();
        if (innerleftdest == farleftpt)
        {
            farleft = baseedge.Lnext();
        }
        farrightpt = farright.Dest();
        if (innerrightorg == farrightpt)
        {
            farright = baseedge.Lprev();
        }
        lowerleft = innerleftdest;
        lowerright = innerrightorg;
        upperleft = leftcand.Apex();
        upperright = rightcand.Apex();

        while (true)
        {
            leftfinished = CounterClockwise(upperleft, lowerleft, lowerright) <= 0.0;
            rightfinished = CounterClockwise(upperright, lowerleft, lowerright) <= 0.0;
            if (leftfinished && rightfinished)
            {
                nextedge = new Otri(InitTriangle((nint*)(tris + triangles.itembytes)), 0);
                nextedge.SetOrg(lowerleft);
                nextedge.SetDest(lowerright);
                Otri.Bond(nextedge, baseedge);
                nextedge.LnextSelf();
                Otri.Bond(nextedge, rightcand);
                nextedge.LnextSelf();
                Otri.Bond(nextedge, leftcand);
                if (dwyer && (axis == 1))
                {
                    farleftpt = farleft.Org();
                    farleftapex = farleft.Apex();
                    farrightpt = farright.Dest();
                    farrightapex = farright.Apex();
                    checkedge = farleft.Sym();
                    checkvertex = checkedge.Apex();
                    while (checkvertex[0] < farleftpt[0])
                    {
                        farleft = checkedge.Lprev();
                        farleftapex = farleftpt;
                        farleftpt = checkvertex;
                        checkedge = farleft.Sym();
                        checkvertex = checkedge.Apex();
                    }
                    while (farrightapex[0] > farrightpt[0])
                    {
                        farright.LprevSelf();
                        farright.SymSelf();
                        farrightpt = farrightapex;
                        farrightapex = farright.Apex();
                    }
                }
                return;
            }
            if (!leftfinished)
            {
                nextedge = leftcand.Lprev();
                nextedge.SymSelf();
                nextapex = nextedge.Apex();
                if (nextapex != null)
                {
                    badedge = InCircle(lowerleft, lowerright, upperleft, nextapex) > 0.0;
                    while (badedge)
                    {
                        nextedge.LnextSelf();
                        topcasing = nextedge.Sym();
                        nextedge.LnextSelf();
                        sidecasing = nextedge.Sym();
                        Otri.Bond(nextedge, topcasing);
                        Otri.Bond(leftcand, sidecasing);
                        leftcand.LnextSelf();
                        outercasing = leftcand.Sym();
                        nextedge.LprevSelf();
                        Otri.Bond(nextedge, outercasing);
                        leftcand.SetOrg(lowerleft);
                        leftcand.SetDest(null);
                        leftcand.SetApex(nextapex);
                        nextedge.SetOrg(null);
                        nextedge.SetDest(upperleft);
                        nextedge.SetApex(nextapex);
                        upperleft = nextapex;
                        nextedge = sidecasing;
                        nextapex = nextedge.Apex();
                        if (nextapex != null)
                        {
                            badedge = InCircle(lowerleft, lowerright, upperleft, nextapex) > 0.0;
                        }
                        else
                        {
                            badedge = false;
                        }
                    }
                }
            }
            if (!rightfinished)
            {
                nextedge = rightcand.Lnext();
                nextedge.SymSelf();
                nextapex = nextedge.Apex();
                if (nextapex != null)
                {
                    badedge = InCircle(lowerleft, lowerright, upperright, nextapex) > 0.0;
                    while (badedge)
                    {
                        nextedge.LprevSelf();
                        topcasing = nextedge.Sym();
                        nextedge.LprevSelf();
                        sidecasing = nextedge.Sym();
                        Otri.Bond(nextedge, topcasing);
                        Otri.Bond(rightcand, sidecasing);
                        rightcand.LprevSelf();
                        outercasing = rightcand.Sym();
                        nextedge.LnextSelf();
                        Otri.Bond(nextedge, outercasing);
                        rightcand.SetOrg(null);
                        rightcand.SetDest(lowerright);
                        rightcand.SetApex(nextapex);
                        nextedge.SetOrg(upperright);
                        nextedge.SetDest(null);
                        nextedge.SetApex(nextapex);
                        upperright = nextapex;
                        nextedge = sidecasing;
                        nextapex = nextedge.Apex();
                        if (nextapex != null)
                        {
                            badedge = InCircle(lowerleft, lowerright, upperright, nextapex) > 0.0;
                        }
                        else
                        {
                            badedge = false;
                        }
                    }
                }
            }
            if (leftfinished || (!rightfinished &&
                                 (InCircle(upperleft, lowerleft, lowerright, upperright) > 0.0)))
            {
                Otri.Bond(baseedge, rightcand);
                baseedge = rightcand.Lprev();
                baseedge.SetDest(lowerleft);
                lowerright = upperright;
                rightcand = baseedge.Sym();
                upperright = rightcand.Apex();
            }
            else
            {
                Otri.Bond(baseedge, leftcand);
                baseedge = leftcand.Lnext();
                baseedge.SetOrg(lowerright);
                lowerleft = upperleft;
                leftcand = baseedge.Sym();
                upperleft = leftcand.Apex();
            }
        }
    }

    /// <summary>
    /// divconqrecurse().  A triangulation of n vertices makes exactly 2n - 2
    /// triangles (2 for two vertices, 4 for three, 2 per merge) and frees none,
    /// so each subproblem's triangles fill a run of pool slots known in
    /// advance: the left half's, then the right half's, then the merge's two.
    /// <paramref name="tris"/> is the first slot of this subproblem's run; the
    /// slots, and so the whole mesh, are the ones triangle.c's sequential
    /// allocation would fill.
    /// </summary>
    public void DivConqRecurse(double** sortarray, int vertices, int axis, byte* tris, out Otri farleft, out Otri farright)
    {
        Otri midtri, tri1, tri2, tri3, innerleft, innerright;
        double area;
        nint tb = triangles.itembytes;

        if (vertices == 2)
        {
            farleft = new Otri(InitTriangle((nint*)tris), 0);
            farleft.SetOrg(sortarray[0]);
            farleft.SetDest(sortarray[1]);
            farright = new Otri(InitTriangle((nint*)(tris + tb)), 0);
            farright.SetOrg(sortarray[1]);
            farright.SetDest(sortarray[0]);
            Otri.Bond(farleft, farright);
            farleft.LprevSelf();
            farright.LnextSelf();
            Otri.Bond(farleft, farright);
            farleft.LprevSelf();
            farright.LnextSelf();
            Otri.Bond(farleft, farright);
            farleft = farright.Lprev();
            return;
        }
        else if (vertices == 3)
        {
            midtri = new Otri(InitTriangle((nint*)tris), 0);
            tri1 = new Otri(InitTriangle((nint*)(tris + tb)), 0);
            tri2 = new Otri(InitTriangle((nint*)(tris + 2 * tb)), 0);
            tri3 = new Otri(InitTriangle((nint*)(tris + 3 * tb)), 0);
            area = CounterClockwise(sortarray[0], sortarray[1], sortarray[2]);
            if (area == 0.0)
            {
                midtri.SetOrg(sortarray[0]);
                midtri.SetDest(sortarray[1]);
                tri1.SetOrg(sortarray[1]);
                tri1.SetDest(sortarray[0]);
                tri2.SetOrg(sortarray[2]);
                tri2.SetDest(sortarray[1]);
                tri3.SetOrg(sortarray[1]);
                tri3.SetDest(sortarray[2]);
                Otri.Bond(midtri, tri1);
                Otri.Bond(tri2, tri3);
                midtri.LnextSelf();
                tri1.LprevSelf();
                tri2.LnextSelf();
                tri3.LprevSelf();
                Otri.Bond(midtri, tri3);
                Otri.Bond(tri1, tri2);
                midtri.LnextSelf();
                tri1.LprevSelf();
                tri2.LnextSelf();
                tri3.LprevSelf();
                Otri.Bond(midtri, tri1);
                Otri.Bond(tri2, tri3);
                farleft = tri1;
                farright = tri2;
            }
            else
            {
                midtri.SetOrg(sortarray[0]);
                tri1.SetDest(sortarray[0]);
                tri3.SetOrg(sortarray[0]);
                if (area > 0.0)
                {
                    midtri.SetDest(sortarray[1]);
                    tri1.SetOrg(sortarray[1]);
                    tri2.SetDest(sortarray[1]);
                    midtri.SetApex(sortarray[2]);
                    tri2.SetOrg(sortarray[2]);
                    tri3.SetDest(sortarray[2]);
                }
                else
                {
                    midtri.SetDest(sortarray[2]);
                    tri1.SetOrg(sortarray[2]);
                    tri2.SetDest(sortarray[2]);
                    midtri.SetApex(sortarray[1]);
                    tri2.SetOrg(sortarray[1]);
                    tri3.SetDest(sortarray[1]);
                }
                Otri.Bond(midtri, tri1);
                midtri.LnextSelf();
                Otri.Bond(midtri, tri2);
                midtri.LnextSelf();
                Otri.Bond(midtri, tri3);
                tri1.LprevSelf();
                tri2.LnextSelf();
                Otri.Bond(tri1, tri2);
                tri1.LprevSelf();
                tri3.LprevSelf();
                Otri.Bond(tri1, tri3);
                tri2.LnextSelf();
                tri3.LprevSelf();
                Otri.Bond(tri2, tri3);
                farleft = tri1;
                if (area > 0.0)
                {
                    farright = tri2;
                }
                else
                {
                    farright = farleft.Lnext();
                }
            }
            return;
        }
        else
        {
            int divider = vertices >> 1;
            DivConqRecurse(sortarray, divider, 1 - axis, tris, out farleft, out innerleft);
            DivConqRecurse(&sortarray[divider], vertices - divider, 1 - axis, tris + (2 * divider - 2) * tb,
                           out innerright, out farright);
            MergeHulls(ref farleft, ref innerleft, ref innerright, ref farright, axis, tris + (2 * vertices - 4) * tb);
        }
    }

    /// <summary>Subproblems smaller than this are not split across threads.</summary>
    internal static int ForkMinVertices = 4096;

    /// <summary>Levels of forking beyond one task per thread, for load balance.</summary>
    internal static int ForkExtraDepth = 2;

    /// <summary>
    /// DivConqRecurse() with the top levels of the recursion laid out as a
    /// complete binary tree of subproblems: the leaves are triangulated in
    /// parallel, then each level's merges run in parallel.  Subproblems touch
    /// disjoint vertices and disjoint pool slots, so they need no locking, and
    /// the result is the sequential one.
    /// </summary>
    private void DivConqLevels(double** sortarray, int vertices, byte* tris, out Otri farleft, out Otri farright)
    {
        int depth = ForkDepth();
        while ((depth > 0) && ((vertices >> depth) < ForkMinVertices))
        {
            depth--;
        }
        if (depth == 0)
        {
            DivConqRecurse(sortarray, vertices, 0, tris, out farleft, out farright);
            return;
        }
        // Heap order: node k has children 2k and 2k + 1; leaves are [2^depth, 2^(depth+1)).
        int nodes = 2 << depth;
        int[] off = new int[nodes], cnt = new int[nodes], axis = new int[nodes];
        nint[] trioff = new nint[nodes];
        cnt[1] = vertices;
        for (int k = 1; k < (1 << depth); k++)
        {
            int divider = cnt[k] >> 1;
            off[2 * k] = off[k];
            cnt[2 * k] = divider;
            trioff[2 * k] = trioff[k];
            off[2 * k + 1] = off[k] + divider;
            cnt[2 * k + 1] = cnt[k] - divider;
            trioff[2 * k + 1] = trioff[k] + 2 * divider - 2;
            axis[2 * k] = axis[2 * k + 1] = 1 - axis[k];
        }
        nint tb = triangles.itembytes;
        var far = new Otri[nodes];
        var inner = new Otri[nodes];
        var po = new ParallelOptions { MaxDegreeOfParallelism = meshthreads };
        Parallel.For(1 << depth, nodes, po, k =>
        {
            DivConqRecurse(&sortarray[off[k]], cnt[k], axis[k], tris + trioff[k] * tb, out far[k], out inner[k]);
        });
        // A node's results: far[k] is its farleft, inner[k] its farright.
        for (int level = depth - 1; level >= 0; level--)
        {
            Parallel.For(1 << level, 2 << level, po, k =>
            {
                Otri fl = far[2 * k], il = inner[2 * k], ir = far[2 * k + 1], fr = inner[2 * k + 1];
                MergeHulls(ref fl, ref il, ref ir, ref fr, axis[k], tris + (trioff[k] + 2 * cnt[k] - 4) * tb);
                far[k] = fl;
                inner[k] = fr;
            });
        }
        farleft = far[1];
        farright = inner[1];
    }

    public int RemoveGhosts(Otri startghost)
    {
        Otri searchedge = startghost.Lprev();
        searchedge.SymSelf();
        dummytri[0] = searchedge.Encode();
        Otri dissolveedge = startghost;
        Otri deadtriangle;
        int hullsize = 0;
        do
        {
            hullsize++;
            deadtriangle = dissolveedge.Lnext();
            dissolveedge.LprevSelf();
            dissolveedge.SymSelf();
            if (!poly)
            {
                if (dissolveedge.tri != dummytri)
                {
                    double* markorg = dissolveedge.Org();
                    if (VertexMark(markorg) == 0)
                    {
                        SetVertexMark(markorg, 1);
                    }
                }
            }
            Dissolve(dissolveedge);
            dissolveedge = deadtriangle.Sym();
            TriangleDealloc(deadtriangle.tri);
        } while (!Otri.Equal(dissolveedge, startghost));
        return hullsize;
    }

    public int DivConqDelaunay()
    {
        // TransferNodes() already sorted the vertices, removed duplicates
        // and alternated the axes (see Sort.cs); the duplicates follow the
        // distinct vertices in sortarray.
        if (!quiet)
        {
            for (int j = sortedcount; j < invertices; j++)
            {
                Print($"Warning:  A duplicate vertex at ({G12(sortarray[j][0])}, {G12(sortarray[j][1])}) appeared and was ignored.\n");
            }
        }
        int i = sortedcount;
        if (i < 2)
        {
            Print("Error:  All input vertices are at the same location.\n");
            throw new TriangleExitException(TriangleStatus.Identical);
        }

        byte* tris = (byte*)triangles.ReserveRun(2 * i - 2);
        if (tris == null)
        {
            // InitializeTriSubPools() sizes the first block for 2 * invertices - 2.
            InternalError();
        }
        Otri hullleft, hullright;
        if (UseParallel)
        {
            DivConqLevels(sortarray, i, tris, out hullleft, out hullright);
            // Before RemoveGhosts() reads the markers of hull vertices.
            ResolveDuplicates();
        }
        else
        {
            DivConqRecurse(sortarray, i, 0, tris, out hullleft, out hullright);
        }
        Mem.Free(sortarray);
        sortarray = null;

        return RemoveGhosts(hullleft);
    }

    public int Delaunay()
    {
        eextras = 0;
        InitializeTriSubPools();
        if (!quiet)
        {
            Print("Constructing Delaunay triangulation by divide-and-conquer method.\n");
        }
        int hulledges = DivConqDelaunay();
        if (triangles.items == 0)
        {
            return 0;
        }
        return hulledges;
    }

    public FindDirectionResult FindDirection(ref Otri searchtri, double* searchpoint)
    {
        double* startvertex = searchtri.Org();
        double* rightvertex = searchtri.Dest();
        double* leftvertex = searchtri.Apex();
        double leftccw = CounterClockwise(searchpoint, startvertex, leftvertex);
        bool leftflag = leftccw > 0.0;
        double rightccw = CounterClockwise(startvertex, searchpoint, rightvertex);
        bool rightflag = rightccw > 0.0;
        if (leftflag && rightflag)
        {
            Otri checktri = searchtri.Onext();
            if (checktri.tri == dummytri)
            {
                leftflag = false;
            }
            else
            {
                rightflag = false;
            }
        }
        while (leftflag)
        {
            searchtri.OnextSelf();
            if (searchtri.tri == dummytri)
            {
                FindDirectionError(startvertex, searchpoint);
            }
            leftvertex = searchtri.Apex();
            rightccw = leftccw;
            leftccw = CounterClockwise(searchpoint, startvertex, leftvertex);
            leftflag = leftccw > 0.0;
        }
        while (rightflag)
        {
            searchtri.OprevSelf();
            if (searchtri.tri == dummytri)
            {
                FindDirectionError(startvertex, searchpoint);
            }
            rightvertex = searchtri.Dest();
            leftccw = rightccw;
            rightccw = CounterClockwise(startvertex, searchpoint, rightvertex);
            rightflag = rightccw > 0.0;
        }
        if (leftccw == 0.0)
        {
            return FindDirectionResult.LeftCollinear;
        }
        else if (rightccw == 0.0)
        {
            return FindDirectionResult.RightCollinear;
        }
        return FindDirectionResult.Within;
    }

    private static void FindDirectionError(double* startvertex, double* searchpoint)
    {
        Print("Internal error in finddirection():  Unable to find a\n");
        Print($"  triangle leading from ({G12(startvertex[0])}, {G12(startvertex[1])}) to");
        Print($"  ({G12(searchpoint[0])}, {G12(searchpoint[1])}).\n");
        InternalError();
    }
}
