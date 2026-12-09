// Input ordering for divide-and-conquer, done on contiguous key arrays.
//
// triangle.c sorts an array of vertex pointers, so every comparison loads a
// vertex from wherever the pool put it.  Here the same quicksort and the same
// median splits (the same random pivots, comparisons and swaps, so the same
// final arrangement and the same random seed afterward) run on key arrays
// x[], y[], index[].  The partition loop is computed with AVX2 compares and
// no data-dependent branches (see Partition()).  The vertex pool is then laid
// out in the final arrangement, so the divide-and-conquer merge walks the
// vertices in memory order.  inputvertex[] maps an input index to its vertex,
// which keeps the numbering of the output identical to the C code's: see
// OrderedTraverse().

using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    /// <summary>The vertex of each input index (C slot order for input vertices).</summary>
    public double** inputvertex;
    /// <summary>Vertices left after removing duplicates; sortarray[0..sortedcount) is their D&amp;C order.</summary>
    public int sortedcount;
    /// <summary>One allocation holding keyx[n], keyy[n], keyindex[n].</summary>
    private void* sortkeys;
    private int* keyindex;
    private int* duplicates;

    // ---- Branch-free partition ------------------------------------------

    private const int PartitionBlock = 64;

    /// <summary>Test hook: use the scalar partition loop of triangle.c.</summary>
    internal static bool ScalarPartition;

    /// <summary>Lane indices of the set bits of a 4-bit mask, ascending, then descending (from 3).</summary>
    private static readonly int* LaneLut = BuildLaneLut();

    private static int* BuildLaneLut()
    {
        int* lut = (int*)NativeMemory.AlignedAlloc(2 * 16 * 4 * sizeof(int), 64);
        for (int m = 0; m < 16; m++)
        {
            int f = 0, r = 0;
            for (int lane = 0; lane < 4; lane++)
            {
                lut[m * 4 + lane] = 0;
                lut[64 + m * 4 + lane] = 0;
            }
            for (int lane = 0; lane < 4; lane++)
            {
                if ((m & (1 << lane)) != 0)
                {
                    lut[m * 4 + f++] = lane;
                }
                if ((m & (1 << (3 - lane))) != 0)
                {
                    lut[64 + m * 4 + r++] = 3 - lane;
                }
            }
        }
        return lut;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int B2I(bool b) => Unsafe.BitCast<bool, byte>(b);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Swap3(double* P, double* S, int* I, int i, int j)
    {
        double tp = P[i]; P[i] = P[j]; P[j] = tp;
        double ts = S[i]; S[i] = S[j]; S[j] = ts;
        int ti = I[i]; I[i] = I[j]; I[j] = ti;
    }

    /// <summary>Not less than the pivot, lexicographically by (primary, secondary).</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static uint NotLessMask(double* P, double* S, int pos, Vector256<double> v1, Vector256<double> v2)
    {
        Vector256<double> x = Vector256.Load(P + pos);
        Vector256<double> y = Vector256.Load(S + pos);
        return (Vector256.GreaterThan(x, v1) |
                (Vector256.Equals(x, v1) & Vector256.GreaterThanOrEqual(y, v2))).ExtractMostSignificantBits();
    }

    /// <summary>Not greater than the pivot.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static uint NotGreaterMask(double* P, double* S, int pos, Vector256<double> v1, Vector256<double> v2)
    {
        Vector256<double> x = Vector256.Load(P + pos);
        Vector256<double> y = Vector256.Load(S + pos);
        return (Vector256.LessThan(x, v1) |
                (Vector256.Equals(x, v1) & Vector256.LessThanOrEqual(y, v2))).ExtractMostSignificantBits();
    }

    /// <summary>Append the positions pos..pos+3 whose mask bit is set, ascending.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int EmitAscending(int* buf, int count, uint m, int pos)
    {
        (Vector128.Load(LaneLut + m * 4) + Vector128.Create(pos)).Store(buf + count);
        return count + BitOperations.PopCount(m);
    }

    /// <summary>Append the positions pos+3..pos whose mask bit is set, descending.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int EmitDescending(int* buf, int count, uint m, int pos)
    {
        (Vector128.Load(LaneLut + 64 + m * 4) + Vector128.Create(pos)).Store(buf + count);
        return count + BitOperations.PopCount(m);
    }

    private static void ScalarPartitionLoop(double* P, double* S, int* I, int n, double p1, double p2,
                                            out int left, out int right)
    {
        left = -1;
        right = n;
        while (left < right)
        {
            do
            {
                left++;
            } while ((left <= right) && ((P[left] < p1) || ((P[left] == p1) && (S[left] < p2))));
            do
            {
                right--;
            } while ((left <= right) && ((P[right] > p1) || ((P[right] == p1) && (S[right] > p2))));
            if (left < right)
            {
                Swap3(P, S, I, left, right);
            }
        }
    }

    /// <summary>
    /// The partition loop of vertexsort() and vertexmedian(), on keys ordered
    /// by (P, S) and carried along with I:
    /// <code>
    ///   left = -1; right = arraysize;
    ///   while (left &lt; right) {
    ///     do left++;  while (left &lt;= right &amp;&amp; key[left] &lt; pivot);
    ///     do right--; while (left &lt;= right &amp;&amp; key[right] &gt; pivot);
    ///     if (left &lt; right) swap(key[left], key[right]);
    ///   }
    /// </code>
    /// computed without data-dependent branches.  Each scan stops at the
    /// positions whose original key is not less (left scan) or not greater
    /// (right scan) than the pivot, and the k-th swap exchanges the k-th stop
    /// of each.  The stops are gathered in blocks from both ends with AVX2
    /// compares (as BlockQuicksort does) and swapped in pairs; where the scans
    /// cross, the rules at the end give the loop's final left and right.
    /// </summary>
    internal static void Partition(double* P, double* S, int* I, int n, double p1, double p2,
                                   out int left, out int right)
    {
        if (ScalarPartition)
        {
            ScalarPartitionLoop(P, S, I, n, p1, p2, out left, out right);
            return;
        }
        const int B = PartitionBlock;
        int* bl = stackalloc int[4 * B + 8];
        int* br = stackalloc int[4 * B + 8];
        Vector256<double> v1 = Vector256.Create(p1);
        Vector256<double> v2 = Vector256.Create(p2);
        int nl = 0, sl = 0, nr = 0, sr = 0;
        int lo = 0, hi = n - 1;
        int lastR = n;

        while (hi - lo + 1 >= 2 * B)
        {
            if (sl == nl)
            {
                sl = nl = 0;
                for (int c = 0; c < B; c += 4)
                {
                    nl = EmitAscending(bl, nl, NotLessMask(P, S, lo + c, v1, v2), lo + c);
                }
                lo += B;
            }
            if (sr == nr)
            {
                sr = nr = 0;
                for (int c = 4; c <= B; c += 4)
                {
                    nr = EmitDescending(br, nr, NotGreaterMask(P, S, hi + 1 - c, v1, v2), hi + 1 - c);
                }
                hi -= B;
            }
            int m = Math.Min(nl - sl, nr - sr);
            for (int i = 0; i < m; i++)
            {
                Swap3(P, S, I, bl[sl + i], br[sr + i]);
            }
            if (m > 0)
            {
                lastR = br[sr + m - 1];
            }
            sl += m;
            sr += m;
        }

        // Near the crossing a scan may need stops in the region the other
        // side's blocks covered, so rescan the whole untouched zone: from the
        // first unpaired left stop (or lo) to the first unpaired right stop
        // (or hi).  Positions left of it are swapped or less than the pivot;
        // right of it, up to lastR, they are greater, so all left stops.
        int zl = sl < nl ? bl[sl] : lo;
        int zr = sr < nr ? br[sr] : hi;
        int cl = 0;
        int p = zl;
        for (; p + 3 <= zr; p += 4)
        {
            cl = EmitAscending(bl, cl, NotLessMask(P, S, p, v1, v2), p);
        }
        for (; p <= zr; p++)
        {
            bl[cl] = p;
            cl += B2I((P[p] > p1) | ((P[p] == p1) & (S[p] >= p2)));
        }
        int cr = 0;
        p = zr;
        for (; p - 3 >= zl; p -= 4)
        {
            cr = EmitDescending(br, cr, NotGreaterMask(P, S, p - 3, v1, v2), p - 3);
        }
        for (; p >= zl; p--)
        {
            br[cr] = p;
            cr += B2I((P[p] < p1) | ((P[p] == p1) & (S[p] <= p2)));
        }

        int k = 0;
        while ((k < cl) && (k < cr) && (bl[k] < br[k]))
        {
            Swap3(P, S, I, bl[k], br[k]);
            lastR = br[k];
            k++;
        }
        int slk = k < cl ? bl[k] : zr + 1;
        int srk = k < cr ? br[k] : -1;
        if (slk >= lastR)
        {
            // The left scan runs into the last swapped position.
            left = lastR;
            right = lastR - 1;
        }
        else if (slk == srk)
        {
            // Both scans stop at a key equal to the pivot.
            left = right = slk;
        }
        else
        {
            // The right scan runs past the left scan's stop.
            left = slk;
            right = slk - 1;
        }
    }

    // ---- vertexsort(), vertexmedian(), alternateaxes() on keys ---------------

    /// <summary>vertexsort() on keys: identical comparisons, swaps and random pivots.</summary>
    public void VertexSort(double* X, double* Y, int* I, int arraysize)
    {
        while (true)
        {
            if (replaycancel)
            {
                ThrowReplayCancelled();
            }
            if (arraysize == 2)
            {
                if ((X[0] > X[1]) || ((X[0] == X[1]) && (Y[0] > Y[1])))
                {
                    Swap3(X, Y, I, 0, 1);
                }
                return;
            }
            int pivot = (int)RandomNation((uint)arraysize);
            Partition(X, Y, I, arraysize, X[pivot], Y[pivot], out int left, out int right);
            if (left > 1)
            {
                VertexSort(X, Y, I, left);
            }
            if (right < arraysize - 2)
            {
                X += right + 1;
                Y += right + 1;
                I += right + 1;
                arraysize = arraysize - right - 1;
                continue;
            }
            return;
        }
    }

    /// <summary>vertexmedian() on keys ordered by (P, S): (x, y) or (y, x) by axis.</summary>
    public void VertexMedian(double* P, double* S, int* I, int arraysize, int median)
    {
        while (true)
        {
            if (replaycancel)
            {
                ThrowReplayCancelled();
            }
            if (arraysize == 2)
            {
                if ((P[0] > P[1]) || ((P[0] == P[1]) && (S[0] > S[1])))
                {
                    Swap3(P, S, I, 0, 1);
                }
                return;
            }
            int pivot = (int)RandomNation((uint)arraysize);
            Partition(P, S, I, arraysize, P[pivot], S[pivot], out int left, out int right);
            if (left > median)
            {
                arraysize = left;
                continue;
            }
            if (right < median - 1)
            {
                P += right + 1;
                S += right + 1;
                I += right + 1;
                arraysize = arraysize - right - 1;
                median = median - right - 1;
                continue;
            }
            return;
        }
    }

    public void AlternateAxes(double* X, double* Y, int* I, int arraysize, int axis)
    {
        int divider = arraysize >> 1;
        if (arraysize <= 3)
        {
            axis = 0;
        }
        if (axis == 0)
        {
            VertexMedian(X, Y, I, arraysize, divider);
        }
        else
        {
            VertexMedian(Y, X, I, arraysize, divider);
        }
        if (arraysize - divider >= 2)
        {
            if (divider >= 2)
            {
                AlternateAxes(X, Y, I, divider, 1 - axis);
            }
            AlternateAxes(X + divider, Y + divider, I + divider, arraysize - divider, 1 - axis);
        }
    }

    /// <summary>
    /// The ordering half of divconqdelaunay(), run before the vertices enter
    /// the pool: sort, remove duplicates, and alternate the cut axes.
    /// Returns the number of distinct vertices, whose input indices are left
    /// in keyindex[] in divide-and-conquer order; the duplicates' input
    /// indices are left in duplicates[0..invertices - result).
    /// </summary>
    internal int OrderInput(double* pointlist)
    {
        int n = invertices;
        sortkeys = Mem.Alloc((nuint)n * (2 * sizeof(double) + sizeof(int)));
        double* X = (double*)sortkeys;
        double* Y = X + n;
        int* I = keyindex = (int*)(Y + n);
        for (int k = 0; k < n; k++)
        {
            X[k] = pointlist[2 * k];
            Y[k] = pointlist[2 * k + 1];
            I[k] = k;
        }
        VertexSort(X, Y, I, n);

        int dupcount = 0;
        int i = 0;
        for (int j = 1; j < n; j++)
        {
            if ((X[i] == X[j]) && (Y[i] == Y[j]))
            {
                if (duplicates == null)
                {
                    duplicates = (int*)Mem.Alloc((nuint)n * sizeof(int));
                }
                if (!matchtriangle && (I[j] < I[i]))
                {
                    // Keep the lowest input index, as the parallel ordering does.
                    (I[i], I[j]) = (I[j], I[i]);
                }
                duplicates[dupcount++] = I[j];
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

        AlternateTopLevel(X, Y, I, i);
        return i;
    }

    /// <summary>The alternateaxes() calls of divconqdelaunay() on i distinct sorted vertices.</summary>
    private void AlternateTopLevel(double* X, double* Y, int* I, int i)
    {
        if (dwyer && (i >= 2))
        {
            int divider = i >> 1;
            if (i - divider >= 2)
            {
                if (divider >= 2)
                {
                    AlternateAxes(X, Y, I, divider, 1);
                }
                AlternateAxes(X + divider, Y + divider, I + divider, i - divider, 1);
            }
        }
    }

    // ---- Vertex traversal in the C code's pool order ---------------------

    private int orderedslot;

    /// <summary>
    /// Traverse the vertices in the order triangle.c's pool holds them: the
    /// input vertices in input order, then every later vertex in pool order.
    /// Later vertices occupy the same pool slots here as in C, since only the
    /// input vertices were permuted.
    /// </summary>
    public void OrderedTraversalInit()
    {
        orderedslot = 0;
        vertices.TraversalInit();
        vertices.pathitem = (byte*)vertices.pathitem + (nuint)invertices * (nuint)vertices.itembytes;
        vertices.pathitemsleft -= invertices;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public double* OrderedTraverse()
    {
        if (orderedslot < invertices)
        {
            return inputvertex[orderedslot++];
        }
        return VertexTraverse();
    }
}
