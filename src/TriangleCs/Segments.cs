// Segment insertion: recovering PSLG segments in the Delaunay triangulation.

using System;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    public void SegmentIntersection(ref Otri splittri, Osub* splitsubseg, double* endpoint2)
    {
        double* endpoint1 = splittri.Apex();
        double* torg = splittri.Org();
        double* tdest = splittri.Dest();
        double tx = tdest[0] - torg[0];
        double ty = tdest[1] - torg[1];
        double ex = endpoint2[0] - endpoint1[0];
        double ey = endpoint2[1] - endpoint1[1];
        double etx = torg[0] - endpoint2[0];
        double ety = torg[1] - endpoint2[1];
        double denom = ty * ex - tx * ey;
        if (denom == 0.0)
        {
            Print("Internal error in segmentintersection():");
            Print("  Attempt to find intersection of parallel segments.\n");
            InternalError();
        }
        double split = (ey * etx - ex * ety) / denom;
        double* newvertex = (double*)vertices.Alloc();
        for (int i = 0; i < 2 + nextras; i++)
        {
            newvertex[i] = torg[i] + split * (tdest[i] - torg[i]);
        }
        SetVertexMark(newvertex, splitsubseg->Mark());
        SetVertexType(newvertex, INPUTVERTEX);
        InsertVertexResult success = InsertVertex(newvertex, ref splittri, splitsubseg, false, false);
        if (success != InsertVertexResult.Successful)
        {
            Print("Internal error in segmentintersection():\n");
            Print("  Failure to split a segment.\n");
            InternalError();
        }
        SetVertex2Tri(newvertex, splittri.Encode());
        if (steinerleft > 0)
        {
            steinerleft--;
        }

        splitsubseg->SsymSelf();
        Osub opposubseg = splitsubseg->Spivot();
        Sdissolve(*splitsubseg);
        Sdissolve(opposubseg);
        do
        {
            splitsubseg->SetSegorg(newvertex);
            splitsubseg->SnextSelf();
        } while (splitsubseg->ss != dummysub);
        do
        {
            opposubseg.SetSegorg(newvertex);
            opposubseg.SnextSelf();
        } while (opposubseg.ss != dummysub);

        FindDirection(ref splittri, endpoint1);
        double* rightvertex = splittri.Dest();
        double* leftvertex = splittri.Apex();
        if ((leftvertex[0] == endpoint1[0]) && (leftvertex[1] == endpoint1[1]))
        {
            splittri.OnextSelf();
        }
        else if ((rightvertex[0] != endpoint1[0]) || (rightvertex[1] != endpoint1[1]))
        {
            Print("Internal error in segmentintersection():\n");
            Print("  Topological inconsistency after splitting a segment.\n");
            InternalError();
        }
    }

    public bool ScoutSegment(ref Otri searchtri, double* endpoint2, int newmark)
    {
        while (true)
        {
            FindDirectionResult collinear = FindDirection(ref searchtri, endpoint2);
            double* rightvertex = searchtri.Dest();
            double* leftvertex = searchtri.Apex();
            if (((leftvertex[0] == endpoint2[0]) && (leftvertex[1] == endpoint2[1])) ||
                ((rightvertex[0] == endpoint2[0]) && (rightvertex[1] == endpoint2[1])))
            {
                if ((leftvertex[0] == endpoint2[0]) && (leftvertex[1] == endpoint2[1]))
                {
                    searchtri.LprevSelf();
                }
                InsertSubseg(searchtri, newmark);
                return true;
            }
            else if (collinear == FindDirectionResult.LeftCollinear)
            {
                searchtri.LprevSelf();
                InsertSubseg(searchtri, newmark);
                // Tail call: insert the remainder of the segment.
            }
            else if (collinear == FindDirectionResult.RightCollinear)
            {
                InsertSubseg(searchtri, newmark);
                searchtri.LnextSelf();
            }
            else
            {
                Otri crosstri = searchtri.Lnext();
                Osub crosssubseg = crosstri.Tspivot();
                if (crosssubseg.ss == dummysub)
                {
                    return false;
                }
                SegmentIntersection(ref crosstri, &crosssubseg, endpoint2);
                searchtri = crosstri;
                InsertSubseg(searchtri, newmark);
            }
        }
    }

    public void DelaunayFixup(ref Otri fixuptri, bool leftside)
    {
        Otri neartri = fixuptri.Lnext();
        Otri fartri = neartri.Sym();
        if (fartri.tri == dummytri)
        {
            return;
        }
        Osub faredge = neartri.Tspivot();
        if (faredge.ss != dummysub)
        {
            return;
        }
        double* nearvertex = neartri.Apex();
        double* leftvertex = neartri.Org();
        double* rightvertex = neartri.Dest();
        double* farvertex = fartri.Apex();
        if (leftside)
        {
            if (CounterClockwise(nearvertex, leftvertex, farvertex) <= 0.0)
            {
                return;
            }
        }
        else
        {
            if (CounterClockwise(farvertex, rightvertex, nearvertex) <= 0.0)
            {
                return;
            }
        }
        if (CounterClockwise(rightvertex, leftvertex, farvertex) > 0.0)
        {
            if (InCircle(leftvertex, farvertex, rightvertex, nearvertex) <= 0.0)
            {
                return;
            }
        }
        Flip(ref neartri);
        fixuptri.LprevSelf();
        DelaunayFixup(ref fixuptri, leftside);
        DelaunayFixup(ref fartri, leftside);
    }

    public void ConstrainedEdge(Otri starttri, double* endpoint2, int newmark)
    {
        while (true)
        {
            Otri fixuptri, fixuptri2;
            Osub crosssubseg;
            double* endpoint1 = starttri.Org();
            double* farvertex;
            double area;
            bool collision = false;
            bool done = false;

            fixuptri = starttri.Lnext();
            Flip(ref fixuptri);
            do
            {
                farvertex = fixuptri.Org();
                if ((farvertex[0] == endpoint2[0]) && (farvertex[1] == endpoint2[1]))
                {
                    fixuptri2 = fixuptri.Oprev();
                    DelaunayFixup(ref fixuptri, false);
                    DelaunayFixup(ref fixuptri2, true);
                    done = true;
                }
                else
                {
                    area = CounterClockwise(endpoint1, endpoint2, farvertex);
                    if (area == 0.0)
                    {
                        collision = true;
                        fixuptri2 = fixuptri.Oprev();
                        DelaunayFixup(ref fixuptri, false);
                        DelaunayFixup(ref fixuptri2, true);
                        done = true;
                    }
                    else
                    {
                        if (area > 0.0)
                        {
                            fixuptri2 = fixuptri.Oprev();
                            DelaunayFixup(ref fixuptri2, true);
                            fixuptri.LprevSelf();
                        }
                        else
                        {
                            DelaunayFixup(ref fixuptri, false);
                            fixuptri.OprevSelf();
                        }
                        crosssubseg = fixuptri.Tspivot();
                        if (crosssubseg.ss == dummysub)
                        {
                            Flip(ref fixuptri);
                        }
                        else
                        {
                            collision = true;
                            SegmentIntersection(ref fixuptri, &crosssubseg, endpoint2);
                            done = true;
                        }
                    }
                }
            } while (!done);
            InsertSubseg(fixuptri, newmark);
            if (collision)
            {
                if (!ScoutSegment(ref fixuptri, endpoint2, newmark))
                {
                    // Tail call: constrainededge(m, b, &fixuptri, endpoint2, newmark).
                    starttri = fixuptri;
                    continue;
                }
            }
            return;
        }
    }

    public void InsertSegment(double* endpoint1, double* endpoint2, int newmark)
    {
        Otri searchtri1 = default, searchtri2 = default;
        double* checkvertex = null;
        nint encodedtri = Vertex2Tri(endpoint1);
        if (encodedtri != 0)
        {
            searchtri1 = Otri.Decode(encodedtri);
            checkvertex = searchtri1.Org();
        }
        if (checkvertex != endpoint1)
        {
            searchtri1.tri = dummytri;
            searchtri1.orient = 0;
            searchtri1.SymSelf();
            if (Locate(endpoint1, ref searchtri1) != LocateResult.OnVertex)
            {
                Print("Internal error in insertsegment():  Unable to locate PSLG vertex\n");
                Print($"  ({G12(endpoint1[0])}, {G12(endpoint1[1])}) in triangulation.\n");
                InternalError();
            }
        }
        recenttri = searchtri1;
        if (ScoutSegment(ref searchtri1, endpoint2, newmark))
        {
            return;
        }
        endpoint1 = searchtri1.Org();

        checkvertex = null;
        encodedtri = Vertex2Tri(endpoint2);
        if (encodedtri != 0)
        {
            searchtri2 = Otri.Decode(encodedtri);
            checkvertex = searchtri2.Org();
        }
        if (checkvertex != endpoint2)
        {
            searchtri2.tri = dummytri;
            searchtri2.orient = 0;
            searchtri2.SymSelf();
            if (Locate(endpoint2, ref searchtri2) != LocateResult.OnVertex)
            {
                Print("Internal error in insertsegment():  Unable to locate PSLG vertex\n");
                Print($"  ({G12(endpoint2[0])}, {G12(endpoint2[1])}) in triangulation.\n");
                InternalError();
            }
        }
        recenttri = searchtri2;
        if (ScoutSegment(ref searchtri2, endpoint1, newmark))
        {
            return;
        }
        endpoint2 = searchtri2.Org();

        ConstrainedEdge(searchtri1, endpoint2, newmark);
    }

    public void MarkHull()
    {
        Otri hulltri, nexttri, starttri;
        hulltri.tri = dummytri;
        hulltri.orient = 0;
        hulltri.SymSelf();
        starttri = hulltri;
        do
        {
            InsertSubseg(hulltri, 1);
            hulltri.LnextSelf();
            nexttri = hulltri.Oprev();
            while (nexttri.tri != dummytri)
            {
                hulltri = nexttri;
                nexttri = hulltri.Oprev();
            }
        } while (!Otri.Equal(hulltri, starttri));
    }

    public void FormSkeleton(int* segmentlist, int* segmentmarkerlist, int numberofsegments)
    {
        if (poly)
        {
            if (!quiet)
            {
                Print("Recovering segments in Delaunay triangulation.\n");
            }
            const string polyfilename = "input";
            insegments = numberofsegments;
            bool segmentmarkers = segmentmarkerlist != null;
            int index = 0;
            if (triangles.items == 0)
            {
                return;
            }
            if (insegments > 0)
            {
                MakeVertexMap();
            }

            int boundmarker = 0;
            for (int i = 0; i < insegments; i++)
            {
                int end1 = segmentlist[index++];
                int end2 = segmentlist[index++];
                if (segmentmarkers)
                {
                    boundmarker = segmentmarkerlist[i];
                }
                if ((end1 < firstnumber) || (end1 >= firstnumber + invertices))
                {
                    if (!quiet)
                    {
                        Print($"Warning:  Invalid first endpoint of segment {firstnumber + i} in {polyfilename}.\n");
                    }
                }
                else if ((end2 < firstnumber) || (end2 >= firstnumber + invertices))
                {
                    if (!quiet)
                    {
                        Print($"Warning:  Invalid second endpoint of segment {firstnumber + i} in {polyfilename}.\n");
                    }
                }
                else
                {
                    double* endpoint1 = GetVertex(end1);
                    double* endpoint2 = GetVertex(end2);
                    if ((endpoint1[0] == endpoint2[0]) && (endpoint1[1] == endpoint2[1]))
                    {
                        if (!quiet)
                        {
                            Print($"Warning:  Endpoints of segment {firstnumber + i} are coincident in {polyfilename}.\n");
                        }
                    }
                    else
                    {
                        InsertSegment(endpoint1, endpoint2, boundmarker);
                    }
                }
            }
        }
        else
        {
            insegments = 0;
        }
        if ((convex || !poly) && (triangles.items > 0))
        {
            MarkHull();
        }
    }
}
