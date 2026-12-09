// Point location, edge flips and vertex insertion.

using System;
using System.Runtime.CompilerServices;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    /// <summary>
    /// The C code marks "vertex inserted on an edge" by pointing the first
    /// flip's prevflip at insertvertex itself.  Any non-null address that is
    /// never a pool item does the same job.
    /// </summary>
    private static readonly FlipStacker* InsertVertexSentinel = (FlipStacker*)(nint)0x10;

    public void MakeVertexMap()
    {
        Otri triangleloop;
        triangles.TraversalInit();
        triangleloop.tri = TriangleTraverse();
        while (triangleloop.tri != null)
        {
            for (triangleloop.orient = 0; triangleloop.orient < 3; triangleloop.orient++)
            {
                double* triorg = triangleloop.Org();
                SetVertex2Tri(triorg, triangleloop.Encode());
            }
            triangleloop.tri = TriangleTraverse();
        }
    }

    public LocateResult PreciseLocate(double* searchpoint, ref Otri searchtriref, bool stopatsubsegment)
    {
        // A local copy, so the walk keeps it in registers.
        Otri searchtri = searchtriref;
        Otri backtracktri;
        double* forg = searchtri.Org();
        double* fdest = searchtri.Dest();
        double* fapex = searchtri.Apex();
        bool moveleft;

        while (true)
        {
            if ((fapex[0] == searchpoint[0]) && (fapex[1] == searchpoint[1]))
            {
                searchtri.LprevSelf();
                searchtriref = searchtri;
                return LocateResult.OnVertex;
            }
            double destorient = CounterClockwise(forg, fapex, searchpoint);
            double orgorient = CounterClockwise(fapex, fdest, searchpoint);
            if (destorient > 0.0)
            {
                if (orgorient > 0.0)
                {
                    moveleft = (fapex[0] - searchpoint[0]) * (fdest[0] - forg[0]) +
                               (fapex[1] - searchpoint[1]) * (fdest[1] - forg[1]) > 0.0;
                }
                else
                {
                    moveleft = true;
                }
            }
            else
            {
                if (orgorient > 0.0)
                {
                    moveleft = false;
                }
                else
                {
                    if (destorient == 0.0)
                    {
                        searchtri.LprevSelf();
                        searchtriref = searchtri;
                return LocateResult.OnEdge;
                    }
                    if (orgorient == 0.0)
                    {
                        searchtri.LnextSelf();
                        searchtriref = searchtri;
                return LocateResult.OnEdge;
                    }
                    searchtriref = searchtri;
                return LocateResult.InTriangle;
                }
            }

            if (moveleft)
            {
                backtracktri = searchtri.Lprev();
                fdest = fapex;
            }
            else
            {
                backtracktri = searchtri.Lnext();
                forg = fapex;
            }
            searchtri = backtracktri.Sym();

            if (checksegments && stopatsubsegment)
            {
                Osub checkedge = backtracktri.Tspivot();
                if (checkedge.ss != dummysub)
                {
                    searchtri = backtracktri;
                    searchtriref = searchtri;
                return LocateResult.Outside;
                }
            }
            if (searchtri.tri == dummytri)
            {
                searchtri = backtracktri;
                searchtriref = searchtri;
                return LocateResult.Outside;
            }

            fapex = searchtri.Apex();
        }
    }

    public LocateResult Locate(double* searchpoint, ref Otri searchtri)
    {
        if (seedreplay != null)
        {
            AwaitSeed();
        }
        Otri sampletri;
        double* torg = searchtri.Org();
        double* tdest;
        double dist;
        double searchdist = (searchpoint[0] - torg[0]) * (searchpoint[0] - torg[0]) +
                            (searchpoint[1] - torg[1]) * (searchpoint[1] - torg[1]);

        if (recenttri.tri != null)
        {
            if (!Otri.DeadTri(recenttri.tri))
            {
                torg = recenttri.Org();
                if ((torg[0] == searchpoint[0]) && (torg[1] == searchpoint[1]))
                {
                    searchtri = recenttri;
                    return LocateResult.OnVertex;
                }
                dist = (searchpoint[0] - torg[0]) * (searchpoint[0] - torg[0]) +
                       (searchpoint[1] - torg[1]) * (searchpoint[1] - torg[1]);
                if (dist < searchdist)
                {
                    searchtri = recenttri;
                    searchdist = dist;
                }
            }
        }

        while (SAMPLEFACTOR * samples * samples * samples < triangles.items)
        {
            samples++;
        }

        int samplesperblock = (samples * TRIPERBLOCK - 1) / triangles.maxitems + 1;
        int samplesleft = (samples * triangles.itemsfirstblock - 1) / triangles.maxitems + 1;
        int totalsamplesleft = samples;
        int population = triangles.itemsfirstblock;
        int totalpopulation = triangles.maxitems;
        void** sampleblock = triangles.firstblock;
        sampletri.orient = 0;
        while (totalsamplesleft > 0)
        {
            if (population > totalpopulation)
            {
                population = totalpopulation;
            }
            byte* firsttri = (byte*)AlignUp(sampleblock + 1, triangles.alignbytes);

            do
            {
                // 32-bit unsigned product, as `unsigned long' in the C build.
                uint offset = RandomNation((uint)population) * (uint)triangles.itembytes;
                sampletri.tri = (nint*)(firsttri + offset);
                if (!Otri.DeadTri(sampletri.tri))
                {
                    torg = sampletri.Org();
                    dist = (searchpoint[0] - torg[0]) * (searchpoint[0] - torg[0]) +
                           (searchpoint[1] - torg[1]) * (searchpoint[1] - torg[1]);
                    if (dist < searchdist)
                    {
                        searchtri = sampletri;
                        searchdist = dist;
                    }
                }
                samplesleft--;
                totalsamplesleft--;
            } while ((samplesleft > 0) && (totalsamplesleft > 0));

            if (totalsamplesleft > 0)
            {
                sampleblock = (void**)*sampleblock;
                samplesleft = samplesperblock;
                totalpopulation -= population;
                population = TRIPERBLOCK;
            }
        }

        torg = searchtri.Org();
        tdest = searchtri.Dest();
        if ((torg[0] == searchpoint[0]) && (torg[1] == searchpoint[1]))
        {
            return LocateResult.OnVertex;
        }
        if ((tdest[0] == searchpoint[0]) && (tdest[1] == searchpoint[1]))
        {
            searchtri.LnextSelf();
            return LocateResult.OnVertex;
        }
        double ahead = CounterClockwise(torg, tdest, searchpoint);
        if (ahead < 0.0)
        {
            searchtri.SymSelf();
        }
        else if (ahead == 0.0)
        {
            if (((torg[0] < searchpoint[0]) == (searchpoint[0] < tdest[0])) &&
                ((torg[1] < searchpoint[1]) == (searchpoint[1] < tdest[1])))
            {
                return LocateResult.OnEdge;
            }
        }
        return PreciseLocate(searchpoint, ref searchtri, false);
    }

    public void InsertSubseg(Otri tri, int subsegmark)
    {
        double* triorg = tri.Org();
        double* tridest = tri.Dest();
        if (VertexMark(triorg) == 0)
        {
            SetVertexMark(triorg, subsegmark);
        }
        if (VertexMark(tridest) == 0)
        {
            SetVertexMark(tridest, subsegmark);
        }
        Osub newsubseg = tri.Tspivot();
        if (newsubseg.ss == dummysub)
        {
            newsubseg = new Osub(MakeSubseg(), 0);
            newsubseg.SetSorg(tridest);
            newsubseg.SetSdest(triorg);
            newsubseg.SetSegorg(tridest);
            newsubseg.SetSegdest(triorg);
            Osub.Tsbond(tri, newsubseg);
            Otri oppotri = tri.Sym();
            newsubseg.SsymSelf();
            Osub.Tsbond(oppotri, newsubseg);
            newsubseg.SetMark(subsegmark);
        }
        else
        {
            if (newsubseg.Mark() == 0)
            {
                newsubseg.SetMark(subsegmark);
            }
        }
    }

    public void Flip(ref Otri flipedge)
    {
        double* rightvertex = flipedge.Org();
        double* leftvertex = flipedge.Dest();
        double* botvertex = flipedge.Apex();
        Otri top = flipedge.Sym();
        double* farvertex = top.Apex();

        Otri topleft = top.Lprev();
        Otri toplcasing = topleft.Sym();
        Otri topright = top.Lnext();
        Otri toprcasing = topright.Sym();
        Otri botleft = flipedge.Lnext();
        Otri botlcasing = botleft.Sym();
        Otri botright = flipedge.Lprev();
        Otri botrcasing = botright.Sym();
        Otri.Bond(topleft, botlcasing);
        Otri.Bond(botleft, botrcasing);
        Otri.Bond(botright, toprcasing);
        Otri.Bond(topright, toplcasing);

        if (checksegments)
        {
            Osub toplsubseg = topleft.Tspivot();
            Osub botlsubseg = botleft.Tspivot();
            Osub botrsubseg = botright.Tspivot();
            Osub toprsubseg = topright.Tspivot();
            if (toplsubseg.ss == dummysub) Tsdissolve(topright); else Osub.Tsbond(topright, toplsubseg);
            if (botlsubseg.ss == dummysub) Tsdissolve(topleft); else Osub.Tsbond(topleft, botlsubseg);
            if (botrsubseg.ss == dummysub) Tsdissolve(botleft); else Osub.Tsbond(botleft, botrsubseg);
            if (toprsubseg.ss == dummysub) Tsdissolve(botright); else Osub.Tsbond(botright, toprsubseg);
        }

        flipedge.SetOrg(farvertex);
        flipedge.SetDest(botvertex);
        flipedge.SetApex(rightvertex);
        top.SetOrg(botvertex);
        top.SetDest(farvertex);
        top.SetApex(leftvertex);
    }

    public void Unflip(ref Otri flipedge)
    {
        double* rightvertex = flipedge.Org();
        double* leftvertex = flipedge.Dest();
        double* botvertex = flipedge.Apex();
        Otri top = flipedge.Sym();
        double* farvertex = top.Apex();

        Otri topleft = top.Lprev();
        Otri toplcasing = topleft.Sym();
        Otri topright = top.Lnext();
        Otri toprcasing = topright.Sym();
        Otri botleft = flipedge.Lnext();
        Otri botlcasing = botleft.Sym();
        Otri botright = flipedge.Lprev();
        Otri botrcasing = botright.Sym();
        Otri.Bond(topleft, toprcasing);
        Otri.Bond(botleft, toplcasing);
        Otri.Bond(botright, botlcasing);
        Otri.Bond(topright, botrcasing);

        if (checksegments)
        {
            Osub toplsubseg = topleft.Tspivot();
            Osub botlsubseg = botleft.Tspivot();
            Osub botrsubseg = botright.Tspivot();
            Osub toprsubseg = topright.Tspivot();
            if (toplsubseg.ss == dummysub) Tsdissolve(botleft); else Osub.Tsbond(botleft, toplsubseg);
            if (botlsubseg.ss == dummysub) Tsdissolve(botright); else Osub.Tsbond(botright, botlsubseg);
            if (botrsubseg.ss == dummysub) Tsdissolve(topright); else Osub.Tsbond(topright, botrsubseg);
            if (toprsubseg.ss == dummysub) Tsdissolve(topleft); else Osub.Tsbond(topleft, toprsubseg);
        }

        flipedge.SetOrg(botvertex);
        flipedge.SetDest(farvertex);
        flipedge.SetApex(leftvertex);
        top.SetOrg(farvertex);
        top.SetDest(botvertex);
        top.SetApex(rightvertex);
    }

    public InsertVertexResult InsertVertex(double* newvertex, ref Otri searchtri, Osub* splitseg,
                                           bool segmentflaws, bool triflaws)
    {
        Otri horiz, top, botleft, botright, topleft, topright;
        Otri newbotleft, newbotright, newtopright = default;
        Otri botlcasing, botrcasing, toplcasing, toprcasing = default;
        Otri testtri;
        Osub botlsubseg, botrsubseg, toplsubseg, toprsubseg;
        Osub brokensubseg, checksubseg, rightsubseg, newsubseg;
        BadSubseg* encroached;
        FlipStacker* newflip;
        double* first;
        double* leftvertex;
        double* rightvertex;
        double* botvertex;
        double* topvertex;
        double* farvertex;
        double* segmentorg;
        double* segmentdest;
        double attrib, area;
        InsertVertexResult success;
        LocateResult intersect;
        bool doflip, mirrorflag, enq;
        int i;

        if (splitseg == null)
        {
            if (searchtri.tri == dummytri)
            {
                Otri start = new Otri(dummytri, 0).Sym();
                intersect = Locate(newvertex, ref start);
                horiz = start;
            }
            else
            {
                Otri start = searchtri;
                intersect = PreciseLocate(newvertex, ref start, true);
                horiz = start;
            }
        }
        else
        {
            horiz = searchtri;
            intersect = LocateResult.OnEdge;
        }

        if (intersect == LocateResult.OnVertex)
        {
            searchtri = horiz;
            recenttri = horiz;
            return InsertVertexResult.Duplicate;
        }
        if ((intersect == LocateResult.OnEdge) || (intersect == LocateResult.Outside))
        {
            if (checksegments && (splitseg == null))
            {
                brokensubseg = horiz.Tspivot();
                if (brokensubseg.ss != dummysub)
                {
                    if (segmentflaws)
                    {
                        enq = nobisect != 2;
                        if (enq && (nobisect == 1))
                        {
                            testtri = horiz.Sym();
                            enq = testtri.tri != dummytri;
                        }
                        if (enq && locking && (brokensubseg.Mark() == LockMark))
                        {
                            // A locked cut between regions is never split.
                            enq = false;
                        }
                        if (enq)
                        {
                            encroached = (BadSubseg*)badsubsegs.Alloc();
                            encroached->encsubseg = brokensubseg.Sencode();
                            encroached->subsegorg = brokensubseg.Sorg();
                            encroached->subsegdest = brokensubseg.Sdest();
                        }
                    }
                    searchtri = horiz;
                    recenttri = horiz;
                    return InsertVertexResult.Violating;
                }
            }

            botright = horiz.Lprev();
            botrcasing = botright.Sym();
            topright = horiz.Sym();
            mirrorflag = topright.tri != dummytri;
            if (mirrorflag)
            {
                topright.LnextSelf();
                toprcasing = topright.Sym();
                newtopright = new Otri(MakeTriangle(), 0);
            }
            else
            {
                hullsize++;
            }
            newbotright = new Otri(MakeTriangle(), 0);

            rightvertex = horiz.Org();
            leftvertex = horiz.Dest();
            botvertex = horiz.Apex();
            newbotright.SetOrg(botvertex);
            newbotright.SetDest(rightvertex);
            newbotright.SetApex(newvertex);
            horiz.SetOrg(newvertex);
            for (i = 0; i < eextras; i++)
            {
                SetElemAttribute(newbotright, i, ElemAttribute(botright, i));
            }
            if (vararea)
            {
                SetAreaBound(newbotright, AreaBound(botright));
            }
            if (mirrorflag)
            {
                topvertex = topright.Dest();
                newtopright.SetOrg(rightvertex);
                newtopright.SetDest(topvertex);
                newtopright.SetApex(newvertex);
                topright.SetOrg(newvertex);
                for (i = 0; i < eextras; i++)
                {
                    SetElemAttribute(newtopright, i, ElemAttribute(topright, i));
                }
                if (vararea)
                {
                    SetAreaBound(newtopright, AreaBound(topright));
                }
            }

            if (checksegments)
            {
                botrsubseg = botright.Tspivot();
                if (botrsubseg.ss != dummysub)
                {
                    Tsdissolve(botright);
                    Osub.Tsbond(newbotright, botrsubseg);
                }
                if (mirrorflag)
                {
                    toprsubseg = topright.Tspivot();
                    if (toprsubseg.ss != dummysub)
                    {
                        Tsdissolve(topright);
                        Osub.Tsbond(newtopright, toprsubseg);
                    }
                }
            }

            Otri.Bond(newbotright, botrcasing);
            newbotright.LprevSelf();
            Otri.Bond(newbotright, botright);
            newbotright.LprevSelf();
            if (mirrorflag)
            {
                Otri.Bond(newtopright, toprcasing);
                newtopright.LnextSelf();
                Otri.Bond(newtopright, topright);
                newtopright.LnextSelf();
                Otri.Bond(newtopright, newbotright);
            }

            if (splitseg != null)
            {
                splitseg->SetSdest(newvertex);
                segmentorg = splitseg->Segorg();
                segmentdest = splitseg->Segdest();
                splitseg->SsymSelf();
                rightsubseg = splitseg->Spivot();
                InsertSubseg(newbotright, splitseg->Mark());
                newsubseg = newbotright.Tspivot();
                newsubseg.SetSegorg(segmentorg);
                newsubseg.SetSegdest(segmentdest);
                Osub.Sbond(*splitseg, newsubseg);
                newsubseg.SsymSelf();
                Osub.Sbond(newsubseg, rightsubseg);
                splitseg->SsymSelf();
                if (VertexMark(newvertex) == 0)
                {
                    SetVertexMark(newvertex, splitseg->Mark());
                }
            }

            if (checkquality)
            {
                flipstackers.Restart();
                lastflip = (FlipStacker*)flipstackers.Alloc();
                lastflip->flippedtri = (nint*)horiz.Encode();
                lastflip->prevflip = InsertVertexSentinel;
            }

            horiz.LnextSelf();
        }
        else
        {
            botleft = horiz.Lnext();
            botright = horiz.Lprev();
            botlcasing = botleft.Sym();
            botrcasing = botright.Sym();
            newbotleft = new Otri(MakeTriangle(), 0);
            newbotright = new Otri(MakeTriangle(), 0);

            rightvertex = horiz.Org();
            leftvertex = horiz.Dest();
            botvertex = horiz.Apex();
            newbotleft.SetOrg(leftvertex);
            newbotleft.SetDest(botvertex);
            newbotleft.SetApex(newvertex);
            newbotright.SetOrg(botvertex);
            newbotright.SetDest(rightvertex);
            newbotright.SetApex(newvertex);
            horiz.SetApex(newvertex);
            for (i = 0; i < eextras; i++)
            {
                attrib = ElemAttribute(horiz, i);
                SetElemAttribute(newbotleft, i, attrib);
                SetElemAttribute(newbotright, i, attrib);
            }
            if (vararea)
            {
                area = AreaBound(horiz);
                SetAreaBound(newbotleft, area);
                SetAreaBound(newbotright, area);
            }

            if (checksegments)
            {
                botlsubseg = botleft.Tspivot();
                if (botlsubseg.ss != dummysub)
                {
                    Tsdissolve(botleft);
                    Osub.Tsbond(newbotleft, botlsubseg);
                }
                botrsubseg = botright.Tspivot();
                if (botrsubseg.ss != dummysub)
                {
                    Tsdissolve(botright);
                    Osub.Tsbond(newbotright, botrsubseg);
                }
            }

            Otri.Bond(newbotleft, botlcasing);
            Otri.Bond(newbotright, botrcasing);
            newbotleft.LnextSelf();
            newbotright.LprevSelf();
            Otri.Bond(newbotleft, newbotright);
            newbotleft.LnextSelf();
            Otri.Bond(botleft, newbotleft);
            newbotright.LprevSelf();
            Otri.Bond(botright, newbotright);

            if (checkquality)
            {
                flipstackers.Restart();
                lastflip = (FlipStacker*)flipstackers.Alloc();
                lastflip->flippedtri = (nint*)horiz.Encode();
                lastflip->prevflip = null;
            }
        }

        success = InsertVertexResult.Successful;
        first = horiz.Org();
        rightvertex = first;
        leftvertex = horiz.Dest();
        while (true)
        {
            doflip = true;

            if (checksegments)
            {
                checksubseg = horiz.Tspivot();
                if (checksubseg.ss != dummysub)
                {
                    doflip = false;
                    if (segmentflaws)
                    {
                        if (CheckSeg4Encroach(checksubseg) != 0)
                        {
                            success = InsertVertexResult.Encroaching;
                        }
                    }
                }
            }

            if (doflip)
            {
                top = horiz.Sym();
                if (top.tri == dummytri)
                {
                    doflip = false;
                }
                else
                {
                    farvertex = top.Apex();
                    doflip = InCircle(leftvertex, newvertex, rightvertex, farvertex) > 0.0;
                    if (doflip)
                    {
                        topleft = top.Lprev();
                        toplcasing = topleft.Sym();
                        topright = top.Lnext();
                        toprcasing = topright.Sym();
                        botleft = horiz.Lnext();
                        botlcasing = botleft.Sym();
                        botright = horiz.Lprev();
                        botrcasing = botright.Sym();
                        Otri.Bond(topleft, botlcasing);
                        Otri.Bond(botleft, botrcasing);
                        Otri.Bond(botright, toprcasing);
                        Otri.Bond(topright, toplcasing);
                        if (checksegments)
                        {
                            toplsubseg = topleft.Tspivot();
                            botlsubseg = botleft.Tspivot();
                            botrsubseg = botright.Tspivot();
                            toprsubseg = topright.Tspivot();
                            if (toplsubseg.ss == dummysub) Tsdissolve(topright); else Osub.Tsbond(topright, toplsubseg);
                            if (botlsubseg.ss == dummysub) Tsdissolve(topleft); else Osub.Tsbond(topleft, botlsubseg);
                            if (botrsubseg.ss == dummysub) Tsdissolve(botleft); else Osub.Tsbond(botleft, botrsubseg);
                            if (toprsubseg.ss == dummysub) Tsdissolve(botright); else Osub.Tsbond(botright, toprsubseg);
                        }
                        horiz.SetOrg(farvertex);
                        horiz.SetDest(newvertex);
                        horiz.SetApex(rightvertex);
                        top.SetOrg(newvertex);
                        top.SetDest(farvertex);
                        top.SetApex(leftvertex);
                        for (i = 0; i < eextras; i++)
                        {
                            attrib = 0.5 * (ElemAttribute(top, i) + ElemAttribute(horiz, i));
                            SetElemAttribute(top, i, attrib);
                            SetElemAttribute(horiz, i, attrib);
                        }
                        if (vararea)
                        {
                            if ((AreaBound(top) <= 0.0) || (AreaBound(horiz) <= 0.0))
                            {
                                area = -1.0;
                            }
                            else
                            {
                                area = 0.5 * (AreaBound(top) + AreaBound(horiz));
                            }
                            SetAreaBound(top, area);
                            SetAreaBound(horiz, area);
                        }

                        if (checkquality)
                        {
                            newflip = (FlipStacker*)flipstackers.Alloc();
                            newflip->flippedtri = (nint*)horiz.Encode();
                            newflip->prevflip = lastflip;
                            lastflip = newflip;
                        }

                        horiz.LprevSelf();
                        leftvertex = farvertex;
                    }
                }
            }
            if (!doflip)
            {
                if (triflaws)
                {
                    TestTriangle(horiz);
                }
                horiz.LnextSelf();
                testtri = horiz.Sym();
                if ((leftvertex == first) || (testtri.tri == dummytri))
                {
                    searchtri = horiz.Lnext();
                    recenttri = horiz.Lnext();
                    return success;
                }
                horiz = testtri.Lnext();
                rightvertex = leftvertex;
                leftvertex = horiz.Dest();
            }
        }
    }
}
