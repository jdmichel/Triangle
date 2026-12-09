// Polygon retriangulation, vertex deletion and undoing a vertex insertion.

using System;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    public void TriangulatePolygon(Otri firstedge, ref Otri lastedge, int edgecount, bool doflip, bool triflaws)
    {
        Otri testtri, besttri, tempedge;
        double* leftbasevertex = lastedge.Apex();
        double* rightbasevertex = firstedge.Dest();
        double* testvertex;
        double* bestvertex;
        int bestnumber;

        besttri = firstedge.Onext();
        bestvertex = besttri.Dest();
        testtri = besttri;
        bestnumber = 1;
        for (int i = 2; i <= edgecount - 2; i++)
        {
            testtri.OnextSelf();
            testvertex = testtri.Dest();
            if (InCircle(leftbasevertex, rightbasevertex, bestvertex, testvertex) > 0.0)
            {
                besttri = testtri;
                bestvertex = testvertex;
                bestnumber = i;
            }
        }
        if (bestnumber > 1)
        {
            tempedge = besttri.Oprev();
            TriangulatePolygon(firstedge, ref tempedge, bestnumber + 1, true, triflaws);
        }
        if (bestnumber < edgecount - 2)
        {
            tempedge = besttri.Sym();
            TriangulatePolygon(besttri, ref lastedge, edgecount - bestnumber, true, triflaws);
            besttri = tempedge.Sym();
        }
        if (doflip)
        {
            Flip(ref besttri);
            if (triflaws)
            {
                testtri = besttri.Sym();
                TestTriangle(testtri);
            }
        }
        lastedge = besttri;
    }

    public void DeleteVertex(ref Otri deltri)
    {
        Otri countingtri, firstedge, lastedge, deltriright;
        Otri lefttri, righttri, leftcasing, rightcasing;
        Osub leftsubseg, rightsubseg;
        double* delvertex = deltri.Org();
        double* neworg;
        int edgecount;

        VertexDealloc(delvertex);

        countingtri = deltri.Onext();
        edgecount = 1;
        while (!Otri.Equal(deltri, countingtri))
        {
            edgecount++;
            countingtri.OnextSelf();
        }

        if (edgecount > 3)
        {
            firstedge = deltri.Onext();
            lastedge = deltri.Oprev();
            TriangulatePolygon(firstedge, ref lastedge, edgecount, false, nobisect == 0);
        }
        deltriright = deltri.Lprev();
        lefttri = deltri.Dnext();
        leftcasing = lefttri.Sym();
        righttri = deltriright.Oprev();
        rightcasing = righttri.Sym();
        Otri.Bond(deltri, leftcasing);
        Otri.Bond(deltriright, rightcasing);
        leftsubseg = lefttri.Tspivot();
        if (leftsubseg.ss != dummysub)
        {
            Osub.Tsbond(deltri, leftsubseg);
        }
        rightsubseg = righttri.Tspivot();
        if (rightsubseg.ss != dummysub)
        {
            Osub.Tsbond(deltriright, rightsubseg);
        }

        neworg = lefttri.Org();
        deltri.SetOrg(neworg);
        if (nobisect == 0)
        {
            TestTriangle(deltri);
        }

        TriangleDealloc(lefttri.tri);
        TriangleDealloc(righttri.tri);
    }

    public void UndoVertex()
    {
        Otri fliptri, botleft, botright, topright;
        Otri botlcasing, botrcasing, toprcasing, gluetri;
        Osub botlsubseg, botrsubseg, toprsubseg;
        double* botvertex;
        double* rightvertex;

        while (lastflip != null)
        {
            fliptri = Otri.Decode((nint)lastflip->flippedtri);

            if (lastflip->prevflip == null)
            {
                botleft = fliptri.Dprev();
                botleft.LnextSelf();
                botright = fliptri.Onext();
                botright.LprevSelf();
                botlcasing = botleft.Sym();
                botrcasing = botright.Sym();
                botvertex = botleft.Dest();

                fliptri.SetApex(botvertex);
                fliptri.LnextSelf();
                Otri.Bond(fliptri, botlcasing);
                botlsubseg = botleft.Tspivot();
                Osub.Tsbond(fliptri, botlsubseg);
                fliptri.LnextSelf();
                Otri.Bond(fliptri, botrcasing);
                botrsubseg = botright.Tspivot();
                Osub.Tsbond(fliptri, botrsubseg);

                TriangleDealloc(botleft.tri);
                TriangleDealloc(botright.tri);
            }
            else if (lastflip->prevflip == InsertVertexSentinel)
            {
                gluetri = fliptri.Lprev();
                botright = gluetri.Sym();
                botright.LnextSelf();
                botrcasing = botright.Sym();
                rightvertex = botright.Dest();

                fliptri.SetOrg(rightvertex);
                Otri.Bond(gluetri, botrcasing);
                botrsubseg = botright.Tspivot();
                Osub.Tsbond(gluetri, botrsubseg);

                TriangleDealloc(botright.tri);

                gluetri = fliptri.Sym();
                if (gluetri.tri != dummytri)
                {
                    gluetri.LnextSelf();
                    topright = gluetri.Dnext();
                    toprcasing = topright.Sym();

                    gluetri.SetOrg(rightvertex);
                    Otri.Bond(gluetri, toprcasing);
                    toprsubseg = topright.Tspivot();
                    Osub.Tsbond(gluetri, toprsubseg);

                    TriangleDealloc(topright.tri);
                }

                lastflip->prevflip = null;
            }
            else
            {
                Unflip(ref fliptri);
            }

            lastflip = lastflip->prevflip;
        }
    }
}
