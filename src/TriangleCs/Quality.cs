// Mesh quality maintenance: splitting encroached subsegments and bad triangles.

using System;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics.X86;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    public void SplitEncSegs(bool triflaws)
    {
        Otri enctri, testtri;
        Osub testsh, currentenc;
        BadSubseg* encloop;
        double* eorg;
        double* edest;
        double* eapex;
        double* newvertex;
        InsertVertexResult success;
        double segmentlength, nearestpoweroftwo, split, multiplier, divisor;
        bool acuteorg, acuteorg2, acutedest, acutedest2;

        while ((badsubsegs.items > 0) && (steinerleft != 0))
        {
            badsubsegs.TraversalInit();
            encloop = BadSubsegTraverse();
            while ((encloop != null) && (steinerleft != 0))
            {
                currentenc = Osub.Sdecode(encloop->encsubseg);
                eorg = currentenc.Sorg();
                edest = currentenc.Sdest();
                if (!Osub.DeadSubseg(currentenc.ss) &&
                    (eorg == encloop->subsegorg) && (edest == encloop->subsegdest))
                {
                    enctri = currentenc.Stpivot();
                    testtri = enctri.Lnext();
                    testsh = testtri.Tspivot();
                    acuteorg = testsh.ss != dummysub;
                    testtri.LnextSelf();
                    testsh = testtri.Tspivot();
                    acutedest = testsh.ss != dummysub;

                    if (!acuteorg && !acutedest)
                    {
                        eapex = enctri.Apex();
                        while ((VertexType(eapex) == FREEVERTEX) &&
                               ((eorg[0] - eapex[0]) * (edest[0] - eapex[0]) +
                                (eorg[1] - eapex[1]) * (edest[1] - eapex[1]) < 0.0))
                        {
                            Otri deltri = testtri;
                            DeleteVertex(ref deltri);
                            enctri = currentenc.Stpivot();
                            eapex = enctri.Apex();
                            testtri = enctri.Lprev();
                        }
                    }

                    testtri = enctri.Sym();
                    if (testtri.tri != dummytri)
                    {
                        testtri.LnextSelf();
                        testsh = testtri.Tspivot();
                        acutedest2 = testsh.ss != dummysub;
                        acutedest = acutedest || acutedest2;
                        testtri.LnextSelf();
                        testsh = testtri.Tspivot();
                        acuteorg2 = testsh.ss != dummysub;
                        acuteorg = acuteorg || acuteorg2;

                        if (!acuteorg2 && !acutedest2)
                        {
                            eapex = testtri.Org();
                            while ((VertexType(eapex) == FREEVERTEX) &&
                                   ((eorg[0] - eapex[0]) * (edest[0] - eapex[0]) +
                                    (eorg[1] - eapex[1]) * (edest[1] - eapex[1]) < 0.0))
                            {
                                Otri deltri = testtri;
                                DeleteVertex(ref deltri);
                                testtri = enctri.Sym();
                                eapex = testtri.Apex();
                                testtri.LprevSelf();
                            }
                        }
                    }

                    if (acuteorg || acutedest)
                    {
                        segmentlength = Math.Sqrt((edest[0] - eorg[0]) * (edest[0] - eorg[0]) +
                                                  (edest[1] - eorg[1]) * (edest[1] - eorg[1]));
                        nearestpoweroftwo = 1.0;
                        while (segmentlength > 3.0 * nearestpoweroftwo)
                        {
                            nearestpoweroftwo *= 2.0;
                        }
                        while (segmentlength < 1.5 * nearestpoweroftwo)
                        {
                            nearestpoweroftwo *= 0.5;
                        }
                        split = nearestpoweroftwo / segmentlength;
                        if (acutedest)
                        {
                            split = 1.0 - split;
                        }
                    }
                    else
                    {
                        split = 0.5;
                    }

                    newvertex = (double*)vertices.Alloc();
                    for (int i = 0; i < 2 + nextras; i++)
                    {
                        newvertex[i] = eorg[i] + split * (edest[i] - eorg[i]);
                    }

                    if (!noexact)
                    {
                        multiplier = CounterClockwise(eorg, edest, newvertex);
                        divisor = ((eorg[0] - edest[0]) * (eorg[0] - edest[0]) +
                                   (eorg[1] - edest[1]) * (eorg[1] - edest[1]));
                        if ((multiplier != 0.0) && (divisor != 0.0))
                        {
                            multiplier = multiplier / divisor;
                            if (!double.IsNaN(multiplier))
                            {
                                newvertex[0] += multiplier * (edest[1] - eorg[1]);
                                newvertex[1] += multiplier * (eorg[0] - edest[0]);
                            }
                        }
                    }

                    SetVertexMark(newvertex, currentenc.Mark());
                    SetVertexType(newvertex, SEGMENTVERTEX);
                    if (((newvertex[0] == eorg[0]) && (newvertex[1] == eorg[1])) ||
                        ((newvertex[0] == edest[0]) && (newvertex[1] == edest[1])))
                    {
                        Print($"Error:  Ran out of precision at ({G12(newvertex[0])}, {G12(newvertex[1])}).\n");
                        Print("I attempted to split a segment to a smaller size than\n");
                        Print("  can be accommodated by the finite precision of\n");
                        Print("  floating point arithmetic.\n");
                        PrecisionError();
                        throw new TriangleExitException(TriangleStatus.Precision);
                    }
                    // Temporaries, so enctri and currentenc stay in registers.
                    Otri instri = enctri;
                    Osub splitseg = currentenc;
                    success = InsertVertex(newvertex, ref instri, &splitseg, true, triflaws);
                    if ((success != InsertVertexResult.Successful) && (success != InsertVertexResult.Encroaching))
                    {
                        Print("Internal error in splitencsegs():\n");
                        Print("  Failure to split a segment.\n");
                        InternalError();
                    }
                    if (steinerleft > 0)
                    {
                        steinerleft--;
                    }
                    CheckSeg4Encroach(currentenc);
                    currentenc.SnextSelf();
                    CheckSeg4Encroach(currentenc);
                }

                BadSubsegDealloc(encloop);
                encloop = BadSubsegTraverse();
            }
        }
    }

    public void TallyFaces()
    {
        Otri triangleloop;
        triangles.TraversalInit();
        triangleloop.orient = 0;
        triangleloop.tri = TriangleTraverse();
        while (triangleloop.tri != null)
        {
            TestTriangle(triangleloop);
            triangleloop.tri = TriangleTraverse();
        }
    }

    public void SplitTriangle(BadTriang* badtri)
    {
        Otri badotri = Otri.Decode((nint)badtri->poortri);
        double* borg = badotri.Org();
        double* bdest = badotri.Dest();
        double* bapex = badotri.Apex();
        if (!Otri.DeadTri(badotri.tri) && (borg == badtri->triangorg) &&
            (bdest == badtri->triangdest) && (bapex == badtri->triangapex))
        {
            bool errorflag = false;
            double* newvertex = (double*)vertices.Alloc();
            FindCircumcenter(borg, bdest, bapex, newvertex, out double xi, out double eta, true);

            if (((newvertex[0] == borg[0]) && (newvertex[1] == borg[1])) ||
                ((newvertex[0] == bdest[0]) && (newvertex[1] == bdest[1])) ||
                ((newvertex[0] == bapex[0]) && (newvertex[1] == bapex[1])))
            {
                if (!quiet)
                {
                    Print($"Warning:  New vertex ({G12(newvertex[0])}, {G12(newvertex[1])}) falls on existing vertex.\n");
                    errorflag = true;
                }
                VertexDealloc(newvertex);
            }
            else
            {
                for (int i = 2; i < 2 + nextras; i++)
                {
                    newvertex[i] = borg[i] + xi * (bdest[i] - borg[i]) + eta * (bapex[i] - borg[i]);
                }
                SetVertexMark(newvertex, 0);
                SetVertexType(newvertex, FREEVERTEX);

                if (eta < xi)
                {
                    badotri.LprevSelf();
                }

                Otri instri = badotri;
                InsertVertexResult success = InsertVertex(newvertex, ref instri, null, true, true);
                if (success == InsertVertexResult.Successful)
                {
                    if (steinerleft > 0)
                    {
                        steinerleft--;
                    }
                }
                else if (success == InsertVertexResult.Encroaching)
                {
                    UndoVertex();
                    VertexDealloc(newvertex);
                }
                else if (success == InsertVertexResult.Violating)
                {
                    VertexDealloc(newvertex);
                }
                else
                {
                    if (!quiet)
                    {
                        Print($"Warning:  New vertex ({G12(newvertex[0])}, {G12(newvertex[1])}) falls on existing vertex.\n");
                        errorflag = true;
                    }
                    VertexDealloc(newvertex);
                }
            }
            if (errorflag)
            {
                Print("This probably means that I am trying to refine triangles\n");
                Print("  to a smaller size than can be accommodated by the finite\n");
                Print("  precision of floating point arithmetic.  (You can be\n");
                Print("  sure of this if I fail to terminate.)\n");
                PrecisionError();
            }
        }
    }

    /// <summary>How many queue entries ahead to prefetch triangles; a test hook.</summary>
    internal static int PrefetchAhead = 24;

    /// <summary>The queue's n-th entry after its head (n &lt; BADTRICHUNK), or null.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static BadTriang* NthQueued(BadTriQueue* queue, int n)
    {
        BadTriChunk* chunk = queue->first;
        int index = queue->head + n;
        if (index >= BADTRICHUNK)
        {
            index -= BADTRICHUNK;
            chunk = chunk->next;
        }
        if ((chunk == null) || ((chunk == queue->last) && (index >= queue->tail)))
        {
            return null;
        }
        return BadTriChunk.Items(chunk) + index;
    }

    /// <summary>
    /// Prefetch what the coming iterations of the refinement loop will read,
    /// if no triangle of higher priority is queued meanwhile: the next entry's
    /// triangle and vertices, and the triangle of an entry further on.  The
    /// queue walks the mesh in no spatial order, so each of these is a cache
    /// miss otherwise.  Most dequeued triangles turn out to be stale and cost
    /// little but that miss, so one entry ahead is too close to hide it.  A
    /// hint only: nothing the mesh computes depends on it.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void PrefetchNextBadTriang()
    {
        int q = firstnonemptyq;
        if (q >= 0)
        {
            BadTriQueue* queue = badqueues + q;
            BadTriang* next = BadTriChunk.Items(queue->first) + queue->head;
            Sse.Prefetch0(next->poortri);
            Sse.Prefetch0(next->triangorg);
            Sse.Prefetch0(next->triangdest);
            Sse.Prefetch0(next->triangapex);
            BadTriang* far = NthQueued(queue, PrefetchAhead);
            if (far != null)
            {
                Sse.Prefetch0(far->poortri);
            }
        }
    }

    private void ReportFault()
    {
        if (fault != TriangleStatus.Ok)
        {
            Print("Error:  Quality refinement met a triangle edge of zero or\n");
            Print("  infinite length.  Two mesh vertices coincide.\n");
            throw new TriangleExitException(fault);
        }
    }

    public void EnforceQuality() => EnforceQuality(false);

    /// <summary>enforcequality(); with <paramref name="paralleltally"/>, the bad triangles are found on many threads.</summary>
    private void EnforceQuality(bool paralleltally)
    {
        if (!quiet)
        {
            Print("Adding Steiner points to enforce quality.\n");
        }
        badsubsegs.Init(sizeof(BadSubseg), BADSUBSEGPERBLOCK, BADSUBSEGPERBLOCK, 0);
        if (paralleltally)
        {
            // After parallel refinement there are free vertices, which
            // SplitEncSegs() may delete, testing the triangles that fill the hole.
            InitBadTriQueues();
        }
        TallyEncs();
        SplitEncSegs(false);

        if ((minangle > 0.0) || vararea || fixedarea)
        {
            if (!paralleltally)
            {
                InitBadTriQueues();
            }
            if (paralleltally)
            {
                TallyFacesParallel();
            }
            else
            {
                TallyFaces();
            }
            flipstackers.Init(sizeof(FlipStacker), FLIPSTACKERPERBLOCK, FLIPSTACKERPERBLOCK, 0);
            checkquality = true;
            RefineLoop();
        }
    }

    private void InitBadTriQueues()
    {
        badtrichunks.Init(sizeof(BadTriChunk) + BADTRICHUNK * sizeof(BadTriang), BADTRICHUNKPERBLOCK, BADTRICHUNKPERBLOCK, 64);
        badqueues = (BadTriQueue*)Mem.Alloc(4096 * (nuint)sizeof(BadTriQueue));
        new Span<byte>(badqueues, 4096 * sizeof(BadTriQueue)).Clear();
        badtricount = 0;
        nextnonemptyq = (int*)Mem.Alloc(4096 * sizeof(int));
        firstnonemptyq = -1;
    }

    /// <summary>Frees what EnforceQuality() set up, so it can run again.</summary>
    private void FreeQualityState()
    {
        badsubsegs.Deinit();
        badtrichunks.Deinit();
        flipstackers.Deinit();
        Mem.Free(badqueues);
        badqueues = null;
        Mem.Free(nextnonemptyq);
        nextnonemptyq = null;
        badtricount = 0;
        firstnonemptyq = -1;
        checkquality = false;
    }

    /// <summary>The main loop of enforcequality(): split bad triangles until none are queued.</summary>
    private void RefineLoop()
    {
        BadTriang badrecord;
        BadTriang* badtri = &badrecord;
        while ((badtricount > 0) && (steinerleft != 0))
        {
            ReportFault();
            if (!DequeueBadTriang(badtri))
            {
                Print("Internal error in enforcequality():\n");
                Print("  The bad triangle queues are empty, but the pool is not.\n");
                InternalError();
            }
            PrefetchNextBadTriang();
            SplitTriangle(badtri);
            if (badsubsegs.items > 0)
            {
                EnqueueBadTriang(badtri);
                SplitEncSegs(true);
            }
        }
        ReportFault();
    }
}
