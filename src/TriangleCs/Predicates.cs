// Shewchuk's adaptive exact predicates, ported operation for operation.
// RyuJIT neither reassociates nor contracts floating-point expressions into
// FMA, so these give bit-identical results to the C build under /fp:strict.

using System;
using System.Runtime.CompilerServices;

[module: SkipLocalsInit]

namespace TriangleCs;

internal static unsafe class Predicates
{
    public const double splitter = 134217729.0;
    public const double resulterrbound = 3.3306690738754706e-16;
    public const double ccwerrboundA = 3.3306690738754716e-16;
    public const double ccwerrboundB = 2.2204460492503146e-16;
    public const double ccwerrboundC = 1.1093356479670487e-31;
    public const double iccerrboundA = 1.1102230246251577e-15;
    public const double iccerrboundB = 4.440892098500632e-16;
    public const double iccerrboundC = 5.423418723394464e-31;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    // Math.Abs compiles to a branch-free vandpd; C's `a >= 0.0 ? a : -a`
    // becomes data-dependent branches under RyuJIT.  They differ only in the
    // sign of zero, which no error bound comparison can see.
    public static double Absolute(double a) => Math.Abs(a);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void FastTwoSum(double a, double b, out double x, out double y)
    {
        x = a + b;
        double bvirt = x - a;
        y = b - bvirt;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoSum(double a, double b, out double x, out double y)
    {
        x = a + b;
        double bvirt = x - a;
        double avirt = x - bvirt;
        double bround = b - bvirt;
        double around = a - avirt;
        y = around + bround;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoDiffTail(double a, double b, double x, out double y)
    {
        double bvirt = a - x;
        double avirt = x + bvirt;
        double bround = bvirt - b;
        double around = a - avirt;
        y = around + bround;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoDiff(double a, double b, out double x, out double y)
    {
        x = a - b;
        TwoDiffTail(a, b, x, out y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void Split(double a, out double ahi, out double alo)
    {
        double c = splitter * a;
        double abig = c - a;
        ahi = c - abig;
        alo = a - ahi;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoProductTail(double a, double b, double x, out double y)
    {
        Split(a, out double ahi, out double alo);
        Split(b, out double bhi, out double blo);
        double err1 = x - (ahi * bhi);
        double err2 = err1 - (alo * bhi);
        double err3 = err2 - (ahi * blo);
        y = (alo * blo) - err3;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoProduct(double a, double b, out double x, out double y)
    {
        x = a * b;
        TwoProductTail(a, b, x, out y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoProductPresplit(double a, double b, double bhi, double blo, out double x, out double y)
    {
        x = a * b;
        Split(a, out double ahi, out double alo);
        double err1 = x - (ahi * bhi);
        double err2 = err1 - (alo * bhi);
        double err3 = err2 - (ahi * blo);
        y = (alo * blo) - err3;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void Square(double a, out double x, out double y)
    {
        x = a * a;
        Split(a, out double ahi, out double alo);
        double err1 = x - (ahi * ahi);
        double err3 = err1 - ((ahi + ahi) * alo);
        y = (alo * alo) - err3;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoOneSum(double a1, double a0, double b, out double x2, out double x1, out double x0)
    {
        TwoSum(a0, b, out double _i, out x0);
        TwoSum(a1, _i, out x2, out x1);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoOneDiff(double a1, double a0, double b, out double x2, out double x1, out double x0)
    {
        TwoDiff(a0, b, out double _i, out x0);
        TwoSum(a1, _i, out x2, out x1);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoTwoSum(double a1, double a0, double b1, double b0,
                                 out double x3, out double x2, out double x1, out double x0)
    {
        TwoOneSum(a1, a0, b0, out double _j, out double _0, out x0);
        TwoOneSum(_j, _0, b1, out x3, out x2, out x1);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void TwoTwoDiff(double a1, double a0, double b1, double b0,
                                  out double x3, out double x2, out double x1, out double x0)
    {
        TwoOneDiff(a1, a0, b0, out double _j, out double _0, out x0);
        TwoOneDiff(_j, _0, b1, out x3, out x2, out x1);
    }

    /// <summary>Two_Two_Diff into a 4-element array.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void TwoTwoDiff(double a1, double a0, double b1, double b0, double* x)
    {
        TwoTwoDiff(a1, a0, b1, b0, out x[3], out x[2], out x[1], out x[0]);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void TwoTwoSum(double a1, double a0, double b1, double b0, double* x)
    {
        TwoTwoSum(a1, a0, b1, b0, out x[3], out x[2], out x[1], out x[0]);
    }

    public static int FastExpansionSumZeroelim(int elen, double* e, int flen, double* f, double* h)
    {
        double Q, Qnew, hh;
        int eindex, findex, hindex;
        double enow, fnow;

        enow = e[0];
        fnow = f[0];
        eindex = findex = 0;
        if ((fnow > enow) == (fnow > -enow))
        {
            Q = enow;
            enow = e[++eindex];
        }
        else
        {
            Q = fnow;
            fnow = f[++findex];
        }
        hindex = 0;
        if ((eindex < elen) && (findex < flen))
        {
            if ((fnow > enow) == (fnow > -enow))
            {
                FastTwoSum(enow, Q, out Qnew, out hh);
                enow = e[++eindex];
            }
            else
            {
                FastTwoSum(fnow, Q, out Qnew, out hh);
                fnow = f[++findex];
            }
            Q = Qnew;
            if (hh != 0.0)
            {
                h[hindex++] = hh;
            }
            while ((eindex < elen) && (findex < flen))
            {
                if ((fnow > enow) == (fnow > -enow))
                {
                    TwoSum(Q, enow, out Qnew, out hh);
                    enow = e[++eindex];
                }
                else
                {
                    TwoSum(Q, fnow, out Qnew, out hh);
                    fnow = f[++findex];
                }
                Q = Qnew;
                if (hh != 0.0)
                {
                    h[hindex++] = hh;
                }
            }
        }
        while (eindex < elen)
        {
            TwoSum(Q, enow, out Qnew, out hh);
            enow = e[++eindex];
            Q = Qnew;
            if (hh != 0.0)
            {
                h[hindex++] = hh;
            }
        }
        while (findex < flen)
        {
            TwoSum(Q, fnow, out Qnew, out hh);
            fnow = f[++findex];
            Q = Qnew;
            if (hh != 0.0)
            {
                h[hindex++] = hh;
            }
        }
        if ((Q != 0.0) || (hindex == 0))
        {
            h[hindex++] = Q;
        }
        return hindex;
    }

    public static int ScaleExpansionZeroelim(int elen, double* e, double b, double* h)
    {
        double Q, sum, hh, product1, product0, enow;
        int eindex, hindex;

        Split(b, out double bhi, out double blo);
        TwoProductPresplit(e[0], b, bhi, blo, out Q, out hh);
        hindex = 0;
        if (hh != 0)
        {
            h[hindex++] = hh;
        }
        for (eindex = 1; eindex < elen; eindex++)
        {
            enow = e[eindex];
            TwoProductPresplit(enow, b, bhi, blo, out product1, out product0);
            TwoSum(Q, product0, out sum, out hh);
            if (hh != 0)
            {
                h[hindex++] = hh;
            }
            FastTwoSum(product1, sum, out Q, out hh);
            if (hh != 0)
            {
                h[hindex++] = hh;
            }
        }
        if ((Q != 0.0) || (hindex == 0))
        {
            h[hindex++] = Q;
        }
        return hindex;
    }

    public static double Estimate(int elen, double* e)
    {
        double Q = e[0];
        for (int eindex = 1; eindex < elen; eindex++)
        {
            Q += e[eindex];
        }
        return Q;
    }

    public static double CounterClockwiseAdapt(double* pa, double* pb, double* pc, double detsum)
    {
        double acx, acy, bcx, bcy;
        double acxtail, acytail, bcxtail, bcytail;
        double detleft, detright, detlefttail, detrighttail;
        double det, errbound;
        double* B = stackalloc double[4];
        double* C1 = stackalloc double[8];
        double* C2 = stackalloc double[12];
        double* D = stackalloc double[16];
        double* u = stackalloc double[4];
        int C1length, C2length, Dlength;
        double s1, t1, s0, t0;

        acx = pa[0] - pc[0];
        bcx = pb[0] - pc[0];
        acy = pa[1] - pc[1];
        bcy = pb[1] - pc[1];

        TwoProduct(acx, bcy, out detleft, out detlefttail);
        TwoProduct(acy, bcx, out detright, out detrighttail);

        TwoTwoDiff(detleft, detlefttail, detright, detrighttail, B);

        det = Estimate(4, B);
        errbound = ccwerrboundB * detsum;
        if ((det >= errbound) || (-det >= errbound))
        {
            return det;
        }

        TwoDiffTail(pa[0], pc[0], acx, out acxtail);
        TwoDiffTail(pb[0], pc[0], bcx, out bcxtail);
        TwoDiffTail(pa[1], pc[1], acy, out acytail);
        TwoDiffTail(pb[1], pc[1], bcy, out bcytail);

        if ((acxtail == 0.0) && (acytail == 0.0) && (bcxtail == 0.0) && (bcytail == 0.0))
        {
            return det;
        }

        errbound = ccwerrboundC * detsum + resulterrbound * Absolute(det);
        det += (acx * bcytail + bcy * acxtail) - (acy * bcxtail + bcx * acytail);
        if ((det >= errbound) || (-det >= errbound))
        {
            return det;
        }

        TwoProduct(acxtail, bcy, out s1, out s0);
        TwoProduct(acytail, bcx, out t1, out t0);
        TwoTwoDiff(s1, s0, t1, t0, u);
        C1length = FastExpansionSumZeroelim(4, B, 4, u, C1);

        TwoProduct(acx, bcytail, out s1, out s0);
        TwoProduct(acy, bcxtail, out t1, out t0);
        TwoTwoDiff(s1, s0, t1, t0, u);
        C2length = FastExpansionSumZeroelim(C1length, C1, 4, u, C2);

        TwoProduct(acxtail, bcytail, out s1, out s0);
        TwoProduct(acytail, bcxtail, out t1, out t0);
        TwoTwoDiff(s1, s0, t1, t0, u);
        Dlength = FastExpansionSumZeroelim(C2length, C2, 4, u, D);

        return D[Dlength - 1];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static double CounterClockwise(double* pa, double* pb, double* pc, bool noexact)
    {
        double detleft = (pa[0] - pc[0]) * (pb[1] - pc[1]);
        double detright = (pa[1] - pc[1]) * (pb[0] - pc[0]);
        double det = detleft - detright;

        double errbound = ccwerrboundA * (Absolute(detleft) + Absolute(detright));
        if ((det >= errbound) || (-det >= errbound) || noexact)
        {
            return det;
        }
        return CounterClockwiseSlow(pa, pb, pc, detleft, detright, det);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static double CounterClockwiseSlow(double* pa, double* pb, double* pc,
                                               double detleft, double detright, double det)
    {
        double detsum;
        if (detleft > 0.0)
        {
            if (detright <= 0.0)
            {
                return det;
            }
            detsum = detleft + detright;
        }
        else if (detleft < 0.0)
        {
            if (detright >= 0.0)
            {
                return det;
            }
            detsum = -detleft - detright;
        }
        else
        {
            return det;
        }

        double errbound = ccwerrboundA * detsum;
        if ((det >= errbound) || (-det >= errbound))
        {
            return det;
        }
        return CounterClockwiseAdapt(pa, pb, pc, detsum);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static double InCircle(double* pa, double* pb, double* pc, double* pd, bool noexact)
    {
        double adx = pa[0] - pd[0];
        double bdx = pb[0] - pd[0];
        double cdx = pc[0] - pd[0];
        double ady = pa[1] - pd[1];
        double bdy = pb[1] - pd[1];
        double cdy = pc[1] - pd[1];

        double bdxcdy = bdx * cdy;
        double cdxbdy = cdx * bdy;
        double alift = adx * adx + ady * ady;

        double cdxady = cdx * ady;
        double adxcdy = adx * cdy;
        double blift = bdx * bdx + bdy * bdy;

        double adxbdy = adx * bdy;
        double bdxady = bdx * ady;
        double clift = cdx * cdx + cdy * cdy;

        double det = alift * (bdxcdy - cdxbdy)
                   + blift * (cdxady - adxcdy)
                   + clift * (adxbdy - bdxady);

        if (noexact)
        {
            return det;
        }

        double permanent = (Absolute(bdxcdy) + Absolute(cdxbdy)) * alift
                         + (Absolute(cdxady) + Absolute(adxcdy)) * blift
                         + (Absolute(adxbdy) + Absolute(bdxady)) * clift;
        double errbound = iccerrboundA * permanent;
        if ((det > errbound) || (-det > errbound))
        {
            return det;
        }
        return InCircleAdapt(pa, pb, pc, pd, permanent);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    public static double InCircleAdapt(double* pa, double* pb, double* pc, double* pd, double permanent)
    {
        double adx, bdx, cdx, ady, bdy, cdy;
        double det, errbound;

        double bdxcdy1, cdxbdy1, cdxady1, adxcdy1, adxbdy1, bdxady1;
        double bdxcdy0, cdxbdy0, cdxady0, adxcdy0, adxbdy0, bdxady0;
        double* bc = stackalloc double[4];
        double* ca = stackalloc double[4];
        double* ab = stackalloc double[4];
        double* axbc = stackalloc double[8];
        double* axxbc = stackalloc double[16];
        double* aybc = stackalloc double[8];
        double* ayybc = stackalloc double[16];
        double* adet = stackalloc double[32];
        int axbclen, axxbclen, aybclen, ayybclen, alen;
        double* bxca = stackalloc double[8];
        double* bxxca = stackalloc double[16];
        double* byca = stackalloc double[8];
        double* byyca = stackalloc double[16];
        double* bdet = stackalloc double[32];
        int bxcalen, bxxcalen, bycalen, byycalen, blen;
        double* cxab = stackalloc double[8];
        double* cxxab = stackalloc double[16];
        double* cyab = stackalloc double[8];
        double* cyyab = stackalloc double[16];
        double* cdet = stackalloc double[32];
        int cxablen, cxxablen, cyablen, cyyablen, clen;
        double* abdet = stackalloc double[64];
        int ablen;
        double* fin1 = stackalloc double[1152];
        double* fin2 = stackalloc double[1152];
        double* finnow;
        double* finother;
        double* finswap;
        int finlength;

        double adxtail, bdxtail, cdxtail, adytail, bdytail, cdytail;
        double adxadx1, adyady1, bdxbdx1, bdybdy1, cdxcdx1, cdycdy1;
        double adxadx0, adyady0, bdxbdx0, bdybdy0, cdxcdx0, cdycdy0;
        double* aa = stackalloc double[4];
        double* bb = stackalloc double[4];
        double* cc = stackalloc double[4];
        double ti1, tj1, ti0, tj0;
        double* u = stackalloc double[4];
        double* v = stackalloc double[4];
        double* temp8 = stackalloc double[8];
        double* temp16a = stackalloc double[16];
        double* temp16b = stackalloc double[16];
        double* temp16c = stackalloc double[16];
        double* temp32a = stackalloc double[32];
        double* temp32b = stackalloc double[32];
        double* temp48 = stackalloc double[48];
        double* temp64 = stackalloc double[64];
        int temp8len, temp16alen, temp16blen, temp16clen;
        int temp32alen, temp32blen, temp48len, temp64len;
        double* axtbb = stackalloc double[8];
        double* axtcc = stackalloc double[8];
        double* aytbb = stackalloc double[8];
        double* aytcc = stackalloc double[8];
        int axtbblen, axtcclen, aytbblen, aytcclen;
        double* bxtaa = stackalloc double[8];
        double* bxtcc = stackalloc double[8];
        double* bytaa = stackalloc double[8];
        double* bytcc = stackalloc double[8];
        int bxtaalen, bxtcclen, bytaalen, bytcclen;
        double* cxtaa = stackalloc double[8];
        double* cxtbb = stackalloc double[8];
        double* cytaa = stackalloc double[8];
        double* cytbb = stackalloc double[8];
        int cxtaalen, cxtbblen, cytaalen, cytbblen;
        double* axtbc = stackalloc double[8];
        double* aytbc = stackalloc double[8];
        double* bxtca = stackalloc double[8];
        double* bytca = stackalloc double[8];
        double* cxtab = stackalloc double[8];
        double* cytab = stackalloc double[8];
        int axtbclen = 0, aytbclen = 0, bxtcalen = 0, bytcalen = 0, cxtablen = 0, cytablen = 0;
        double* axtbct = stackalloc double[16];
        double* aytbct = stackalloc double[16];
        double* bxtcat = stackalloc double[16];
        double* bytcat = stackalloc double[16];
        double* cxtabt = stackalloc double[16];
        double* cytabt = stackalloc double[16];
        int axtbctlen, aytbctlen, bxtcatlen, bytcatlen, cxtabtlen, cytabtlen;
        double* axtbctt = stackalloc double[8];
        double* aytbctt = stackalloc double[8];
        double* bxtcatt = stackalloc double[8];
        double* bytcatt = stackalloc double[8];
        double* cxtabtt = stackalloc double[8];
        double* cytabtt = stackalloc double[8];
        int axtbcttlen, aytbcttlen, bxtcattlen, bytcattlen, cxtabttlen, cytabttlen;
        double* abt = stackalloc double[8];
        double* bct = stackalloc double[8];
        double* cat = stackalloc double[8];
        int abtlen, bctlen, catlen;
        double* abtt = stackalloc double[4];
        double* bctt = stackalloc double[4];
        double* catt = stackalloc double[4];
        int abttlen, bcttlen, cattlen;
        double negate;

        adx = pa[0] - pd[0];
        bdx = pb[0] - pd[0];
        cdx = pc[0] - pd[0];
        ady = pa[1] - pd[1];
        bdy = pb[1] - pd[1];
        cdy = pc[1] - pd[1];

        TwoProduct(bdx, cdy, out bdxcdy1, out bdxcdy0);
        TwoProduct(cdx, bdy, out cdxbdy1, out cdxbdy0);
        TwoTwoDiff(bdxcdy1, bdxcdy0, cdxbdy1, cdxbdy0, bc);
        axbclen = ScaleExpansionZeroelim(4, bc, adx, axbc);
        axxbclen = ScaleExpansionZeroelim(axbclen, axbc, adx, axxbc);
        aybclen = ScaleExpansionZeroelim(4, bc, ady, aybc);
        ayybclen = ScaleExpansionZeroelim(aybclen, aybc, ady, ayybc);
        alen = FastExpansionSumZeroelim(axxbclen, axxbc, ayybclen, ayybc, adet);

        TwoProduct(cdx, ady, out cdxady1, out cdxady0);
        TwoProduct(adx, cdy, out adxcdy1, out adxcdy0);
        TwoTwoDiff(cdxady1, cdxady0, adxcdy1, adxcdy0, ca);
        bxcalen = ScaleExpansionZeroelim(4, ca, bdx, bxca);
        bxxcalen = ScaleExpansionZeroelim(bxcalen, bxca, bdx, bxxca);
        bycalen = ScaleExpansionZeroelim(4, ca, bdy, byca);
        byycalen = ScaleExpansionZeroelim(bycalen, byca, bdy, byyca);
        blen = FastExpansionSumZeroelim(bxxcalen, bxxca, byycalen, byyca, bdet);

        TwoProduct(adx, bdy, out adxbdy1, out adxbdy0);
        TwoProduct(bdx, ady, out bdxady1, out bdxady0);
        TwoTwoDiff(adxbdy1, adxbdy0, bdxady1, bdxady0, ab);
        cxablen = ScaleExpansionZeroelim(4, ab, cdx, cxab);
        cxxablen = ScaleExpansionZeroelim(cxablen, cxab, cdx, cxxab);
        cyablen = ScaleExpansionZeroelim(4, ab, cdy, cyab);
        cyyablen = ScaleExpansionZeroelim(cyablen, cyab, cdy, cyyab);
        clen = FastExpansionSumZeroelim(cxxablen, cxxab, cyyablen, cyyab, cdet);

        ablen = FastExpansionSumZeroelim(alen, adet, blen, bdet, abdet);
        finlength = FastExpansionSumZeroelim(ablen, abdet, clen, cdet, fin1);

        det = Estimate(finlength, fin1);
        errbound = iccerrboundB * permanent;
        if ((det >= errbound) || (-det >= errbound))
        {
            return det;
        }

        TwoDiffTail(pa[0], pd[0], adx, out adxtail);
        TwoDiffTail(pa[1], pd[1], ady, out adytail);
        TwoDiffTail(pb[0], pd[0], bdx, out bdxtail);
        TwoDiffTail(pb[1], pd[1], bdy, out bdytail);
        TwoDiffTail(pc[0], pd[0], cdx, out cdxtail);
        TwoDiffTail(pc[1], pd[1], cdy, out cdytail);
        if ((adxtail == 0.0) && (bdxtail == 0.0) && (cdxtail == 0.0)
            && (adytail == 0.0) && (bdytail == 0.0) && (cdytail == 0.0))
        {
            return det;
        }

        errbound = iccerrboundC * permanent + resulterrbound * Absolute(det);
        det += ((adx * adx + ady * ady) * ((bdx * cdytail + cdy * bdxtail)
                                           - (bdy * cdxtail + cdx * bdytail))
                + 2.0 * (adx * adxtail + ady * adytail) * (bdx * cdy - bdy * cdx))
             + ((bdx * bdx + bdy * bdy) * ((cdx * adytail + ady * cdxtail)
                                           - (cdy * adxtail + adx * cdytail))
                + 2.0 * (bdx * bdxtail + bdy * bdytail) * (cdx * ady - cdy * adx))
             + ((cdx * cdx + cdy * cdy) * ((adx * bdytail + bdy * adxtail)
                                           - (ady * bdxtail + bdx * adytail))
                + 2.0 * (cdx * cdxtail + cdy * cdytail) * (adx * bdy - ady * bdx));
        if ((det >= errbound) || (-det >= errbound))
        {
            return det;
        }

        finnow = fin1;
        finother = fin2;

        if ((bdxtail != 0.0) || (bdytail != 0.0) || (cdxtail != 0.0) || (cdytail != 0.0))
        {
            Square(adx, out adxadx1, out adxadx0);
            Square(ady, out adyady1, out adyady0);
            TwoTwoSum(adxadx1, adxadx0, adyady1, adyady0, aa);
        }
        if ((cdxtail != 0.0) || (cdytail != 0.0) || (adxtail != 0.0) || (adytail != 0.0))
        {
            Square(bdx, out bdxbdx1, out bdxbdx0);
            Square(bdy, out bdybdy1, out bdybdy0);
            TwoTwoSum(bdxbdx1, bdxbdx0, bdybdy1, bdybdy0, bb);
        }
        if ((adxtail != 0.0) || (adytail != 0.0) || (bdxtail != 0.0) || (bdytail != 0.0))
        {
            Square(cdx, out cdxcdx1, out cdxcdx0);
            Square(cdy, out cdycdy1, out cdycdy0);
            TwoTwoSum(cdxcdx1, cdxcdx0, cdycdy1, cdycdy0, cc);
        }

        if (adxtail != 0.0)
        {
            axtbclen = ScaleExpansionZeroelim(4, bc, adxtail, axtbc);
            temp16alen = ScaleExpansionZeroelim(axtbclen, axtbc, 2.0 * adx, temp16a);
            axtcclen = ScaleExpansionZeroelim(4, cc, adxtail, axtcc);
            temp16blen = ScaleExpansionZeroelim(axtcclen, axtcc, bdy, temp16b);
            axtbblen = ScaleExpansionZeroelim(4, bb, adxtail, axtbb);
            temp16clen = ScaleExpansionZeroelim(axtbblen, axtbb, -cdy, temp16c);
            temp32alen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32a);
            temp48len = FastExpansionSumZeroelim(temp16clen, temp16c, temp32alen, temp32a, temp48);
            finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
            finswap = finnow; finnow = finother; finother = finswap;
        }
        if (adytail != 0.0)
        {
            aytbclen = ScaleExpansionZeroelim(4, bc, adytail, aytbc);
            temp16alen = ScaleExpansionZeroelim(aytbclen, aytbc, 2.0 * ady, temp16a);
            aytbblen = ScaleExpansionZeroelim(4, bb, adytail, aytbb);
            temp16blen = ScaleExpansionZeroelim(aytbblen, aytbb, cdx, temp16b);
            aytcclen = ScaleExpansionZeroelim(4, cc, adytail, aytcc);
            temp16clen = ScaleExpansionZeroelim(aytcclen, aytcc, -bdx, temp16c);
            temp32alen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32a);
            temp48len = FastExpansionSumZeroelim(temp16clen, temp16c, temp32alen, temp32a, temp48);
            finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
            finswap = finnow; finnow = finother; finother = finswap;
        }
        if (bdxtail != 0.0)
        {
            bxtcalen = ScaleExpansionZeroelim(4, ca, bdxtail, bxtca);
            temp16alen = ScaleExpansionZeroelim(bxtcalen, bxtca, 2.0 * bdx, temp16a);
            bxtaalen = ScaleExpansionZeroelim(4, aa, bdxtail, bxtaa);
            temp16blen = ScaleExpansionZeroelim(bxtaalen, bxtaa, cdy, temp16b);
            bxtcclen = ScaleExpansionZeroelim(4, cc, bdxtail, bxtcc);
            temp16clen = ScaleExpansionZeroelim(bxtcclen, bxtcc, -ady, temp16c);
            temp32alen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32a);
            temp48len = FastExpansionSumZeroelim(temp16clen, temp16c, temp32alen, temp32a, temp48);
            finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
            finswap = finnow; finnow = finother; finother = finswap;
        }
        if (bdytail != 0.0)
        {
            bytcalen = ScaleExpansionZeroelim(4, ca, bdytail, bytca);
            temp16alen = ScaleExpansionZeroelim(bytcalen, bytca, 2.0 * bdy, temp16a);
            bytcclen = ScaleExpansionZeroelim(4, cc, bdytail, bytcc);
            temp16blen = ScaleExpansionZeroelim(bytcclen, bytcc, adx, temp16b);
            bytaalen = ScaleExpansionZeroelim(4, aa, bdytail, bytaa);
            temp16clen = ScaleExpansionZeroelim(bytaalen, bytaa, -cdx, temp16c);
            temp32alen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32a);
            temp48len = FastExpansionSumZeroelim(temp16clen, temp16c, temp32alen, temp32a, temp48);
            finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
            finswap = finnow; finnow = finother; finother = finswap;
        }
        if (cdxtail != 0.0)
        {
            cxtablen = ScaleExpansionZeroelim(4, ab, cdxtail, cxtab);
            temp16alen = ScaleExpansionZeroelim(cxtablen, cxtab, 2.0 * cdx, temp16a);
            cxtbblen = ScaleExpansionZeroelim(4, bb, cdxtail, cxtbb);
            temp16blen = ScaleExpansionZeroelim(cxtbblen, cxtbb, ady, temp16b);
            cxtaalen = ScaleExpansionZeroelim(4, aa, cdxtail, cxtaa);
            temp16clen = ScaleExpansionZeroelim(cxtaalen, cxtaa, -bdy, temp16c);
            temp32alen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32a);
            temp48len = FastExpansionSumZeroelim(temp16clen, temp16c, temp32alen, temp32a, temp48);
            finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
            finswap = finnow; finnow = finother; finother = finswap;
        }
        if (cdytail != 0.0)
        {
            cytablen = ScaleExpansionZeroelim(4, ab, cdytail, cytab);
            temp16alen = ScaleExpansionZeroelim(cytablen, cytab, 2.0 * cdy, temp16a);
            cytaalen = ScaleExpansionZeroelim(4, aa, cdytail, cytaa);
            temp16blen = ScaleExpansionZeroelim(cytaalen, cytaa, bdx, temp16b);
            cytbblen = ScaleExpansionZeroelim(4, bb, cdytail, cytbb);
            temp16clen = ScaleExpansionZeroelim(cytbblen, cytbb, -adx, temp16c);
            temp32alen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32a);
            temp48len = FastExpansionSumZeroelim(temp16clen, temp16c, temp32alen, temp32a, temp48);
            finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
            finswap = finnow; finnow = finother; finother = finswap;
        }

        if ((adxtail != 0.0) || (adytail != 0.0))
        {
            if ((bdxtail != 0.0) || (bdytail != 0.0) || (cdxtail != 0.0) || (cdytail != 0.0))
            {
                TwoProduct(bdxtail, cdy, out ti1, out ti0);
                TwoProduct(bdx, cdytail, out tj1, out tj0);
                TwoTwoSum(ti1, ti0, tj1, tj0, u);
                negate = -bdy;
                TwoProduct(cdxtail, negate, out ti1, out ti0);
                negate = -bdytail;
                TwoProduct(cdx, negate, out tj1, out tj0);
                TwoTwoSum(ti1, ti0, tj1, tj0, v);
                bctlen = FastExpansionSumZeroelim(4, u, 4, v, bct);

                TwoProduct(bdxtail, cdytail, out ti1, out ti0);
                TwoProduct(cdxtail, bdytail, out tj1, out tj0);
                TwoTwoDiff(ti1, ti0, tj1, tj0, bctt);
                bcttlen = 4;
            }
            else
            {
                bct[0] = 0.0;
                bctlen = 1;
                bctt[0] = 0.0;
                bcttlen = 1;
            }

            if (adxtail != 0.0)
            {
                temp16alen = ScaleExpansionZeroelim(axtbclen, axtbc, adxtail, temp16a);
                axtbctlen = ScaleExpansionZeroelim(bctlen, bct, adxtail, axtbct);
                temp32alen = ScaleExpansionZeroelim(axtbctlen, axtbct, 2.0 * adx, temp32a);
                temp48len = FastExpansionSumZeroelim(temp16alen, temp16a, temp32alen, temp32a, temp48);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
                finswap = finnow; finnow = finother; finother = finswap;
                if (bdytail != 0.0)
                {
                    temp8len = ScaleExpansionZeroelim(4, cc, adxtail, temp8);
                    temp16alen = ScaleExpansionZeroelim(temp8len, temp8, bdytail, temp16a);
                    finlength = FastExpansionSumZeroelim(finlength, finnow, temp16alen, temp16a, finother);
                    finswap = finnow; finnow = finother; finother = finswap;
                }
                if (cdytail != 0.0)
                {
                    temp8len = ScaleExpansionZeroelim(4, bb, -adxtail, temp8);
                    temp16alen = ScaleExpansionZeroelim(temp8len, temp8, cdytail, temp16a);
                    finlength = FastExpansionSumZeroelim(finlength, finnow, temp16alen, temp16a, finother);
                    finswap = finnow; finnow = finother; finother = finswap;
                }

                temp32alen = ScaleExpansionZeroelim(axtbctlen, axtbct, adxtail, temp32a);
                axtbcttlen = ScaleExpansionZeroelim(bcttlen, bctt, adxtail, axtbctt);
                temp16alen = ScaleExpansionZeroelim(axtbcttlen, axtbctt, 2.0 * adx, temp16a);
                temp16blen = ScaleExpansionZeroelim(axtbcttlen, axtbctt, adxtail, temp16b);
                temp32blen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32b);
                temp64len = FastExpansionSumZeroelim(temp32alen, temp32a, temp32blen, temp32b, temp64);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp64len, temp64, finother);
                finswap = finnow; finnow = finother; finother = finswap;
            }
            if (adytail != 0.0)
            {
                temp16alen = ScaleExpansionZeroelim(aytbclen, aytbc, adytail, temp16a);
                aytbctlen = ScaleExpansionZeroelim(bctlen, bct, adytail, aytbct);
                temp32alen = ScaleExpansionZeroelim(aytbctlen, aytbct, 2.0 * ady, temp32a);
                temp48len = FastExpansionSumZeroelim(temp16alen, temp16a, temp32alen, temp32a, temp48);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
                finswap = finnow; finnow = finother; finother = finswap;

                temp32alen = ScaleExpansionZeroelim(aytbctlen, aytbct, adytail, temp32a);
                aytbcttlen = ScaleExpansionZeroelim(bcttlen, bctt, adytail, aytbctt);
                temp16alen = ScaleExpansionZeroelim(aytbcttlen, aytbctt, 2.0 * ady, temp16a);
                temp16blen = ScaleExpansionZeroelim(aytbcttlen, aytbctt, adytail, temp16b);
                temp32blen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32b);
                temp64len = FastExpansionSumZeroelim(temp32alen, temp32a, temp32blen, temp32b, temp64);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp64len, temp64, finother);
                finswap = finnow; finnow = finother; finother = finswap;
            }
        }
        if ((bdxtail != 0.0) || (bdytail != 0.0))
        {
            if ((cdxtail != 0.0) || (cdytail != 0.0) || (adxtail != 0.0) || (adytail != 0.0))
            {
                TwoProduct(cdxtail, ady, out ti1, out ti0);
                TwoProduct(cdx, adytail, out tj1, out tj0);
                TwoTwoSum(ti1, ti0, tj1, tj0, u);
                negate = -cdy;
                TwoProduct(adxtail, negate, out ti1, out ti0);
                negate = -cdytail;
                TwoProduct(adx, negate, out tj1, out tj0);
                TwoTwoSum(ti1, ti0, tj1, tj0, v);
                catlen = FastExpansionSumZeroelim(4, u, 4, v, cat);

                TwoProduct(cdxtail, adytail, out ti1, out ti0);
                TwoProduct(adxtail, cdytail, out tj1, out tj0);
                TwoTwoDiff(ti1, ti0, tj1, tj0, catt);
                cattlen = 4;
            }
            else
            {
                cat[0] = 0.0;
                catlen = 1;
                catt[0] = 0.0;
                cattlen = 1;
            }

            if (bdxtail != 0.0)
            {
                temp16alen = ScaleExpansionZeroelim(bxtcalen, bxtca, bdxtail, temp16a);
                bxtcatlen = ScaleExpansionZeroelim(catlen, cat, bdxtail, bxtcat);
                temp32alen = ScaleExpansionZeroelim(bxtcatlen, bxtcat, 2.0 * bdx, temp32a);
                temp48len = FastExpansionSumZeroelim(temp16alen, temp16a, temp32alen, temp32a, temp48);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
                finswap = finnow; finnow = finother; finother = finswap;
                if (cdytail != 0.0)
                {
                    temp8len = ScaleExpansionZeroelim(4, aa, bdxtail, temp8);
                    temp16alen = ScaleExpansionZeroelim(temp8len, temp8, cdytail, temp16a);
                    finlength = FastExpansionSumZeroelim(finlength, finnow, temp16alen, temp16a, finother);
                    finswap = finnow; finnow = finother; finother = finswap;
                }
                if (adytail != 0.0)
                {
                    temp8len = ScaleExpansionZeroelim(4, cc, -bdxtail, temp8);
                    temp16alen = ScaleExpansionZeroelim(temp8len, temp8, adytail, temp16a);
                    finlength = FastExpansionSumZeroelim(finlength, finnow, temp16alen, temp16a, finother);
                    finswap = finnow; finnow = finother; finother = finswap;
                }

                temp32alen = ScaleExpansionZeroelim(bxtcatlen, bxtcat, bdxtail, temp32a);
                bxtcattlen = ScaleExpansionZeroelim(cattlen, catt, bdxtail, bxtcatt);
                temp16alen = ScaleExpansionZeroelim(bxtcattlen, bxtcatt, 2.0 * bdx, temp16a);
                temp16blen = ScaleExpansionZeroelim(bxtcattlen, bxtcatt, bdxtail, temp16b);
                temp32blen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32b);
                temp64len = FastExpansionSumZeroelim(temp32alen, temp32a, temp32blen, temp32b, temp64);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp64len, temp64, finother);
                finswap = finnow; finnow = finother; finother = finswap;
            }
            if (bdytail != 0.0)
            {
                temp16alen = ScaleExpansionZeroelim(bytcalen, bytca, bdytail, temp16a);
                bytcatlen = ScaleExpansionZeroelim(catlen, cat, bdytail, bytcat);
                temp32alen = ScaleExpansionZeroelim(bytcatlen, bytcat, 2.0 * bdy, temp32a);
                temp48len = FastExpansionSumZeroelim(temp16alen, temp16a, temp32alen, temp32a, temp48);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
                finswap = finnow; finnow = finother; finother = finswap;

                temp32alen = ScaleExpansionZeroelim(bytcatlen, bytcat, bdytail, temp32a);
                bytcattlen = ScaleExpansionZeroelim(cattlen, catt, bdytail, bytcatt);
                temp16alen = ScaleExpansionZeroelim(bytcattlen, bytcatt, 2.0 * bdy, temp16a);
                temp16blen = ScaleExpansionZeroelim(bytcattlen, bytcatt, bdytail, temp16b);
                temp32blen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32b);
                temp64len = FastExpansionSumZeroelim(temp32alen, temp32a, temp32blen, temp32b, temp64);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp64len, temp64, finother);
                finswap = finnow; finnow = finother; finother = finswap;
            }
        }
        if ((cdxtail != 0.0) || (cdytail != 0.0))
        {
            if ((adxtail != 0.0) || (adytail != 0.0) || (bdxtail != 0.0) || (bdytail != 0.0))
            {
                TwoProduct(adxtail, bdy, out ti1, out ti0);
                TwoProduct(adx, bdytail, out tj1, out tj0);
                TwoTwoSum(ti1, ti0, tj1, tj0, u);
                negate = -ady;
                TwoProduct(bdxtail, negate, out ti1, out ti0);
                negate = -adytail;
                TwoProduct(bdx, negate, out tj1, out tj0);
                TwoTwoSum(ti1, ti0, tj1, tj0, v);
                abtlen = FastExpansionSumZeroelim(4, u, 4, v, abt);

                TwoProduct(adxtail, bdytail, out ti1, out ti0);
                TwoProduct(bdxtail, adytail, out tj1, out tj0);
                TwoTwoDiff(ti1, ti0, tj1, tj0, abtt);
                abttlen = 4;
            }
            else
            {
                abt[0] = 0.0;
                abtlen = 1;
                abtt[0] = 0.0;
                abttlen = 1;
            }

            if (cdxtail != 0.0)
            {
                temp16alen = ScaleExpansionZeroelim(cxtablen, cxtab, cdxtail, temp16a);
                cxtabtlen = ScaleExpansionZeroelim(abtlen, abt, cdxtail, cxtabt);
                temp32alen = ScaleExpansionZeroelim(cxtabtlen, cxtabt, 2.0 * cdx, temp32a);
                temp48len = FastExpansionSumZeroelim(temp16alen, temp16a, temp32alen, temp32a, temp48);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
                finswap = finnow; finnow = finother; finother = finswap;
                if (adytail != 0.0)
                {
                    temp8len = ScaleExpansionZeroelim(4, bb, cdxtail, temp8);
                    temp16alen = ScaleExpansionZeroelim(temp8len, temp8, adytail, temp16a);
                    finlength = FastExpansionSumZeroelim(finlength, finnow, temp16alen, temp16a, finother);
                    finswap = finnow; finnow = finother; finother = finswap;
                }
                if (bdytail != 0.0)
                {
                    temp8len = ScaleExpansionZeroelim(4, aa, -cdxtail, temp8);
                    temp16alen = ScaleExpansionZeroelim(temp8len, temp8, bdytail, temp16a);
                    finlength = FastExpansionSumZeroelim(finlength, finnow, temp16alen, temp16a, finother);
                    finswap = finnow; finnow = finother; finother = finswap;
                }

                temp32alen = ScaleExpansionZeroelim(cxtabtlen, cxtabt, cdxtail, temp32a);
                cxtabttlen = ScaleExpansionZeroelim(abttlen, abtt, cdxtail, cxtabtt);
                temp16alen = ScaleExpansionZeroelim(cxtabttlen, cxtabtt, 2.0 * cdx, temp16a);
                temp16blen = ScaleExpansionZeroelim(cxtabttlen, cxtabtt, cdxtail, temp16b);
                temp32blen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32b);
                temp64len = FastExpansionSumZeroelim(temp32alen, temp32a, temp32blen, temp32b, temp64);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp64len, temp64, finother);
                finswap = finnow; finnow = finother; finother = finswap;
            }
            if (cdytail != 0.0)
            {
                temp16alen = ScaleExpansionZeroelim(cytablen, cytab, cdytail, temp16a);
                cytabtlen = ScaleExpansionZeroelim(abtlen, abt, cdytail, cytabt);
                temp32alen = ScaleExpansionZeroelim(cytabtlen, cytabt, 2.0 * cdy, temp32a);
                temp48len = FastExpansionSumZeroelim(temp16alen, temp16a, temp32alen, temp32a, temp48);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp48len, temp48, finother);
                finswap = finnow; finnow = finother; finother = finswap;

                temp32alen = ScaleExpansionZeroelim(cytabtlen, cytabt, cdytail, temp32a);
                cytabttlen = ScaleExpansionZeroelim(abttlen, abtt, cdytail, cytabtt);
                temp16alen = ScaleExpansionZeroelim(cytabttlen, cytabtt, 2.0 * cdy, temp16a);
                temp16blen = ScaleExpansionZeroelim(cytabttlen, cytabtt, cdytail, temp16b);
                temp32blen = FastExpansionSumZeroelim(temp16alen, temp16a, temp16blen, temp16b, temp32b);
                temp64len = FastExpansionSumZeroelim(temp32alen, temp32a, temp32blen, temp32b, temp64);
                finlength = FastExpansionSumZeroelim(finlength, finnow, temp64len, temp64, finother);
                finswap = finnow; finnow = finother; finother = finswap;
            }
        }

        return finnow[finlength - 1];
    }
}
