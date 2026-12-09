// Carving out holes and concavities, and spreading regional attributes.

using System;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    public void InfectHull()
    {
        Otri hulltri, nexttri, starttri;
        hulltri.tri = dummytri;
        hulltri.orient = 0;
        hulltri.SymSelf();
        starttri = hulltri;
        do
        {
            if (!hulltri.Infected())
            {
                Osub hullsubseg = hulltri.Tspivot();
                if (hullsubseg.ss == dummysub)
                {
                    if (!hulltri.Infected())
                    {
                        hulltri.Infect();
                        nint** deadtriangle = (nint**)viri.Alloc();
                        *deadtriangle = hulltri.tri;
                    }
                }
                else
                {
                    if (hullsubseg.Mark() == 0)
                    {
                        hullsubseg.SetMark(1);
                        double* horg = hulltri.Org();
                        double* hdest = hulltri.Dest();
                        if (VertexMark(horg) == 0)
                        {
                            SetVertexMark(horg, 1);
                        }
                        if (VertexMark(hdest) == 0)
                        {
                            SetVertexMark(hdest, 1);
                        }
                    }
                }
            }
            hulltri.LnextSelf();
            nexttri = hulltri.Oprev();
            while (nexttri.tri != dummytri)
            {
                hulltri = nexttri;
                nexttri = hulltri.Oprev();
            }
        } while (!Otri.Equal(hulltri, starttri));
    }

    public void Plague()
    {
        Otri testtri = default, neighbor;
        Osub neighborsubseg;
        nint** virusloop;
        nint** deadtriangle;
        double* testvertex;
        bool killorg;

        viri.TraversalInit();
        virusloop = (nint**)viri.Traverse();
        while (virusloop != null)
        {
            testtri.tri = *virusloop;
            testtri.Uninfect();
            for (testtri.orient = 0; testtri.orient < 3; testtri.orient++)
            {
                neighbor = testtri.Sym();
                neighborsubseg = testtri.Tspivot();
                if ((neighbor.tri == dummytri) || neighbor.Infected())
                {
                    if (neighborsubseg.ss != dummysub)
                    {
                        SubsegDealloc(neighborsubseg.ss);
                        if (neighbor.tri != dummytri)
                        {
                            neighbor.Uninfect();
                            Tsdissolve(neighbor);
                            neighbor.Infect();
                        }
                    }
                }
                else
                {
                    if (neighborsubseg.ss == dummysub)
                    {
                        neighbor.Infect();
                        deadtriangle = (nint**)viri.Alloc();
                        *deadtriangle = neighbor.tri;
                    }
                    else
                    {
                        Stdissolve(neighborsubseg);
                        if (neighborsubseg.Mark() == 0)
                        {
                            neighborsubseg.SetMark(1);
                        }
                        double* norg = neighbor.Org();
                        double* ndest = neighbor.Dest();
                        if (VertexMark(norg) == 0)
                        {
                            SetVertexMark(norg, 1);
                        }
                        if (VertexMark(ndest) == 0)
                        {
                            SetVertexMark(ndest, 1);
                        }
                    }
                }
            }
            testtri.Infect();
            virusloop = (nint**)viri.Traverse();
        }

        viri.TraversalInit();
        virusloop = (nint**)viri.Traverse();
        while (virusloop != null)
        {
            testtri.tri = *virusloop;
            for (testtri.orient = 0; testtri.orient < 3; testtri.orient++)
            {
                testvertex = testtri.Org();
                if (testvertex != null)
                {
                    killorg = true;
                    testtri.SetOrg(null);
                    neighbor = testtri.Onext();
                    while ((neighbor.tri != dummytri) && (!Otri.Equal(neighbor, testtri)))
                    {
                        if (neighbor.Infected())
                        {
                            neighbor.SetOrg(null);
                        }
                        else
                        {
                            killorg = false;
                        }
                        neighbor.OnextSelf();
                    }
                    if (neighbor.tri == dummytri)
                    {
                        neighbor = testtri.Oprev();
                        while (neighbor.tri != dummytri)
                        {
                            if (neighbor.Infected())
                            {
                                neighbor.SetOrg(null);
                            }
                            else
                            {
                                killorg = false;
                            }
                            neighbor.OprevSelf();
                        }
                    }
                    if (killorg)
                    {
                        SetVertexType(testvertex, UNDEADVERTEX);
                        undeads++;
                    }
                }
            }

            for (testtri.orient = 0; testtri.orient < 3; testtri.orient++)
            {
                neighbor = testtri.Sym();
                if (neighbor.tri == dummytri)
                {
                    hullsize--;
                }
                else
                {
                    Dissolve(neighbor);
                    hullsize++;
                }
            }
            TriangleDealloc(testtri.tri);
            virusloop = (nint**)viri.Traverse();
        }
        viri.Restart();
    }

    public void RegionPlague(double attribute, double area)
    {
        Otri testtri = default, neighbor;
        Osub neighborsubseg;
        nint** virusloop;
        nint** regiontri;

        viri.TraversalInit();
        virusloop = (nint**)viri.Traverse();
        while (virusloop != null)
        {
            testtri.tri = *virusloop;
            testtri.orient = 0;
            testtri.Uninfect();
            if (regionattrib)
            {
                SetElemAttribute(testtri, eextras, attribute);
            }
            if (vararea)
            {
                SetAreaBound(testtri, area);
            }
            for (testtri.orient = 0; testtri.orient < 3; testtri.orient++)
            {
                neighbor = testtri.Sym();
                neighborsubseg = testtri.Tspivot();
                if ((neighbor.tri != dummytri) && !neighbor.Infected() && (neighborsubseg.ss == dummysub))
                {
                    neighbor.Infect();
                    regiontri = (nint**)viri.Alloc();
                    *regiontri = neighbor.tri;
                }
            }
            testtri.Infect();
            virusloop = (nint**)viri.Traverse();
        }

        viri.TraversalInit();
        virusloop = (nint**)viri.Traverse();
        while (virusloop != null)
        {
            testtri.tri = *virusloop;
            testtri.Uninfect();
            virusloop = (nint**)viri.Traverse();
        }
        viri.Restart();
    }

    public void CarveHoles(double* holelist, int holes, double* regionlist, int regions)
    {
        Otri searchtri, triangleloop;
        Otri* regiontris;
        nint** holetri;
        nint** regiontri;
        double* searchorg;
        double* searchdest;
        LocateResult intersect;

        if (!(quiet || (noholes && convex)))
        {
            Print("Removing unwanted triangles.\n");
        }

        if (regions > 0)
        {
            regiontris = (Otri*)Mem.Alloc((nuint)regions * (nuint)sizeof(Otri));
            this.regiontris = regiontris;
        }
        else
        {
            regiontris = null;
        }

        if (((holes > 0) && !noholes) || !convex || (regions > 0))
        {
            viri.Init(sizeof(nint*), VIRUSPERBLOCK, VIRUSPERBLOCK, 0);
        }

        if (!convex)
        {
            InfectHull();
        }

        if ((holes > 0) && !noholes)
        {
            for (int i = 0; i < 2 * holes; i += 2)
            {
                if ((holelist[i] >= xmin) && (holelist[i] <= xmax) &&
                    (holelist[i + 1] >= ymin) && (holelist[i + 1] <= ymax))
                {
                    searchtri.tri = dummytri;
                    searchtri.orient = 0;
                    searchtri.SymSelf();
                    searchorg = searchtri.Org();
                    searchdest = searchtri.Dest();
                    if (CounterClockwise(searchorg, searchdest, &holelist[i]) > 0.0)
                    {
                        intersect = Locate(&holelist[i], ref searchtri);
                        if ((intersect != LocateResult.Outside) && (!searchtri.Infected()))
                        {
                            searchtri.Infect();
                            holetri = (nint**)viri.Alloc();
                            *holetri = searchtri.tri;
                        }
                    }
                }
            }
        }

        if (regions > 0)
        {
            for (int i = 0; i < regions; i++)
            {
                regiontris[i].tri = dummytri;
                if ((regionlist[4 * i] >= xmin) && (regionlist[4 * i] <= xmax) &&
                    (regionlist[4 * i + 1] >= ymin) && (regionlist[4 * i + 1] <= ymax))
                {
                    searchtri.tri = dummytri;
                    searchtri.orient = 0;
                    searchtri.SymSelf();
                    searchorg = searchtri.Org();
                    searchdest = searchtri.Dest();
                    if (CounterClockwise(searchorg, searchdest, &regionlist[4 * i]) > 0.0)
                    {
                        intersect = Locate(&regionlist[4 * i], ref searchtri);
                        if ((intersect != LocateResult.Outside) && (!searchtri.Infected()))
                        {
                            regiontris[i] = searchtri;
                        }
                    }
                }
            }
        }

        if (viri.items > 0)
        {
            Plague();
        }

        if (regions > 0)
        {
            if (!quiet)
            {
                if (regionattrib)
                {
                    Print(vararea ? "Spreading regional attributes and area constraints.\n"
                                  : "Spreading regional attributes.\n");
                }
                else
                {
                    Print("Spreading regional area constraints.\n");
                }
            }
            if (regionattrib)
            {
                triangles.TraversalInit();
                triangleloop.orient = 0;
                triangleloop.tri = TriangleTraverse();
                while (triangleloop.tri != null)
                {
                    SetElemAttribute(triangleloop, eextras, 0.0);
                    triangleloop.tri = TriangleTraverse();
                }
            }
            for (int i = 0; i < regions; i++)
            {
                if (regiontris[i].tri != dummytri)
                {
                    if (!Otri.DeadTri(regiontris[i].tri))
                    {
                        regiontris[i].Infect();
                        regiontri = (nint**)viri.Alloc();
                        *regiontri = regiontris[i].tri;
                        RegionPlague(regionlist[4 * i + 2], regionlist[4 * i + 3]);
                    }
                }
            }
            if (regionattrib)
            {
                eextras++;
            }
        }

        if (((holes > 0) && !noholes) || !convex || (regions > 0))
        {
            viri.Deinit();
        }
        if (regions > 0)
        {
            Mem.Free(regiontris);
            this.regiontris = null;
        }
    }

    public void TallyEncs()
    {
        Osub subsegloop;
        subsegs.TraversalInit();
        subsegloop.ssorient = 0;
        subsegloop.ss = SubsegTraverse();
        while (subsegloop.ss != null)
        {
            CheckSeg4Encroach(subsegloop);
            subsegloop.ss = SubsegTraverse();
        }
    }

    public static void PrecisionError()
    {
        Print("Try increasing the area criterion and/or reducing the minimum\n");
        Print("  allowable angle so that tiny triangles are not created.\n");
    }
}
