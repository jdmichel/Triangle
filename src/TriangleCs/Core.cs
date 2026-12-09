// Port of Jonathan Richard Shewchuk's Triangle (reduced library build by
// danlewis783). Data structures and mesh manipulation primitives.
//
// The port keeps Triangle's memory layout: triangles, subsegments and
// vertices live in unmanaged memory pools, and handles carry their
// orientation in the low bits of the pointer, exactly as in triangle.c.
// That keeps traversal order (and so the output numbering) identical.

using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace TriangleCs;

/// <summary>Status codes returned by triangulate(), as in triangle.h.</summary>
public enum TriangleStatus
{
    Ok = 0,
    MaxArea = 1,
    TooFewVertices = 2,
    InvalidInput = 3,
    NonFinite = 4,
    Precision = 5,
    Internal = 6,
    NoMemory = 7,
    Identical = 8,
    DegenerateEdge = 9,
}

/// <summary>Thrown inside the triangulator where triangle.c called triexit().</summary>
internal sealed class TriangleExitException : Exception
{
    public readonly TriangleStatus Status;
    public TriangleExitException(TriangleStatus status) : base(status.ToString()) { Status = status; }
}

internal enum LocateResult { InTriangle, OnEdge, OnVertex, Outside }

internal enum InsertVertexResult { Successful, Encroaching, Violating, Duplicate }

internal enum FindDirectionResult { Within, LeftCollinear, RightCollinear }

internal static class Consts
{
    public const int TRIPERBLOCK = 4092;
    public const int SUBSEGPERBLOCK = 508;
    public const int VERTEXPERBLOCK = 4092;
    public const int VIRUSPERBLOCK = 1020;
    public const int BADSUBSEGPERBLOCK = 252;
    public const int BADTRIPERBLOCK = 4092;
    public const int BADTRICHUNK = 256;
    public const int BADTRICHUNKPERBLOCK = 32;
    public const int FLIPSTACKERPERBLOCK = 252;

    public const int INPUTVERTEX = 0;
    public const int SEGMENTVERTEX = 1;
    public const int FREEVERTEX = 2;
    public const int DEADVERTEX = -32768;
    public const int UNDEADVERTEX = -32767;

    public const int SAMPLEFACTOR = 11;
    public const double PI = 3.141592653589793238462643383279502884197169399375105820974944592308;
    public const double SQUAREROOTTWO = 1.4142135623730950488016887242096980785696718753769480732;
    public const double ONETHIRD = 0.333333333333333333333333333333333333333333333333333333333333;
}

/// <summary>An oriented triangle: a triangle and one of its three edges.</summary>
internal unsafe struct Otri
{
    public nint* tri;
    public int orient;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Otri(nint* tri, int orient) { this.tri = tri; this.orient = orient; }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static int Plus1Mod3(int o) => o == 2 ? 0 : o + 1;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static int Minus1Mod3(int o) => o == 0 ? 2 : o - 1;

    /// <summary>decode(): extract the orientation from the two low bits.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Otri Decode(nint ptr)
    {
        int o = (int)(ptr & 3);
        return new Otri((nint*)(ptr ^ o), o);
    }

    /// <summary>encode(): fold the orientation into the pointer.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly nint Encode() => (nint)tri | orient;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Sym() => Decode(tri[orient]);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SymSelf() => this = Decode(tri[orient]);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Lnext() => new Otri(tri, Plus1Mod3(orient));
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void LnextSelf() => orient = Plus1Mod3(orient);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Lprev() => new Otri(tri, Minus1Mod3(orient));
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void LprevSelf() => orient = Minus1Mod3(orient);

    // onext: lprev then sym.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Onext() => Decode(tri[Minus1Mod3(orient)]);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void OnextSelf() => this = Decode(tri[Minus1Mod3(orient)]);

    // oprev: sym then lnext.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Oprev() { Otri t = Decode(tri[orient]); t.orient = Plus1Mod3(t.orient); return t; }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void OprevSelf() { this = Decode(tri[orient]); orient = Plus1Mod3(orient); }

    // dnext: sym then lprev.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Dnext() { Otri t = Decode(tri[orient]); t.orient = Minus1Mod3(t.orient); return t; }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void DnextSelf() { this = Decode(tri[orient]); orient = Minus1Mod3(orient); }

    // dprev: lnext then sym.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Dprev() => Decode(tri[Plus1Mod3(orient)]);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void DprevSelf() => this = Decode(tri[Plus1Mod3(orient)]);

    // rnext: sym, lnext, sym.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Rnext() { Otri t = Decode(tri[orient]); return Decode(t.tri[Plus1Mod3(t.orient)]); }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void RnextSelf() { Otri t = Decode(tri[orient]); this = Decode(t.tri[Plus1Mod3(t.orient)]); }

    // rprev: sym, lprev, sym.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Rprev() { Otri t = Decode(tri[orient]); return Decode(t.tri[Minus1Mod3(t.orient)]); }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void RprevSelf() { Otri t = Decode(tri[orient]); this = Decode(t.tri[Minus1Mod3(t.orient)]); }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly double* Org() => (double*)tri[Plus1Mod3(orient) + 3];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly double* Dest() => (double*)tri[Minus1Mod3(orient) + 3];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly double* Apex() => (double*)tri[orient + 3];

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetOrg(double* v) => tri[Plus1Mod3(orient) + 3] = (nint)v;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetDest(double* v) => tri[Minus1Mod3(orient) + 3] = (nint)v;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetApex(double* v) => tri[orient + 3] = (nint)v;

    /// <summary>bond(): glue two triangles together at the given edges.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void Bond(in Otri a, in Otri b)
    {
        a.tri[a.orient] = b.Encode();
        b.tri[b.orient] = a.Encode();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool Equal(in Otri a, in Otri b) => a.tri == b.tri && a.orient == b.orient;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void Infect() => tri[6] = tri[6] | 2;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void Uninfect() => tri[6] = tri[6] & ~(nint)2;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly bool Infected() => (tri[6] & 2) != 0;

    /// <summary>tspivot(): the subsegment abutting this edge.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Osub Tspivot() => Osub.Sdecode(tri[6 + orient]);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool DeadTri(nint* t) => t[1] == 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void KillTri(nint* t) { t[1] = 0; t[3] = 0; }
}

/// <summary>An oriented subsegment: one side of a constraining edge.</summary>
internal unsafe struct Osub
{
    public nint* ss;
    public int ssorient;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Osub(nint* ss, int ssorient) { this.ss = ss; this.ssorient = ssorient; }

    /// <summary>sdecode(): bit 0 is the orientation, bit 1 the virus flag.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Osub Sdecode(nint sptr) => new Osub((nint*)(sptr & ~(nint)3), (int)(sptr & 1));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly nint Sencode() => (nint)ss | ssorient;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Osub Ssym() => new Osub(ss, 1 - ssorient);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SsymSelf() => ssorient = 1 - ssorient;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Osub Spivot() => Sdecode(ss[ssorient]);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SpivotSelf() => this = Sdecode(ss[ssorient]);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Osub Snext() => Sdecode(ss[1 - ssorient]);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SnextSelf() => this = Sdecode(ss[1 - ssorient]);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly double* Sorg() => (double*)ss[2 + ssorient];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly double* Sdest() => (double*)ss[3 - ssorient];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetSorg(double* v) => ss[2 + ssorient] = (nint)v;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetSdest(double* v) => ss[3 - ssorient] = (nint)v;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly double* Segorg() => (double*)ss[4 + ssorient];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly double* Segdest() => (double*)ss[5 - ssorient];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetSegorg(double* v) => ss[4 + ssorient] = (nint)v;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetSegdest(double* v) => ss[5 - ssorient] = (nint)v;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly int Mark() => *(int*)(ss + 8);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly void SetMark(int value) => *(int*)(ss + 8) = value;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void Sbond(in Osub a, in Osub b)
    {
        a.ss[a.ssorient] = b.Sencode();
        b.ss[b.ssorient] = a.Sencode();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool Equal(in Osub a, in Osub b) => a.ss == b.ss && a.ssorient == b.ssorient;

    /// <summary>stpivot(): the triangle abutting this side.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Otri Stpivot() => Otri.Decode(ss[6 + ssorient]);

    /// <summary>tsbond(): bond a triangle to a subsegment.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void Tsbond(in Otri t, in Osub s)
    {
        t.tri[6 + t.orient] = s.Sencode();
        s.ss[6 + s.ssorient] = t.Encode();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool DeadSubseg(nint* s) => s[1] == 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void KillSubseg(nint* s) { s[1] = 0; s[2] = 0; }
}

/// <summary>An encroached subsegment and its vertices, as allocated in a pool.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct BadSubseg
{
    public nint encsubseg;
    public double* subsegorg, subsegdest;
}

/// <summary>A skinny or too-large triangle, as stored in a bad triangle queue.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct BadTriang
{
    public nint* poortri;
    public double key;
    public double* triangorg, triangdest, triangapex;
}

/// <summary>
/// One priority level's FIFO of bad triangles, held by value in a chain of
/// chunks.  triangle.c links one pool record per triangle instead, and a
/// record is long out of cache by the time it is dequeued; here the queue is
/// read sequentially.  The order of dequeues is the same.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct BadTriQueue
{
    /// <summary>The chunks, linked first to last; null if the queue is empty.</summary>
    public BadTriChunk* first, last;
    /// <summary>The next entry to dequeue, in first; the next free slot, in last.</summary>
    public int head, tail;
}

/// <summary>A chunk header, followed by BADTRICHUNK entries.</summary>
[StructLayout(LayoutKind.Sequential, Size = 16)]
internal unsafe struct BadTriChunk
{
    public BadTriChunk* next;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static BadTriang* Items(BadTriChunk* chunk) => (BadTriang*)(chunk + 1);
}

[StructLayout(LayoutKind.Sequential)]
internal unsafe struct FlipStacker
{
    public nint* flippedtri;
    public FlipStacker* prevflip;
}

/// <summary>A block of the triangle pool: its address range and list position.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct TriBlock
{
    public nuint start, end;
    public int order;
}

/// <summary>
/// Triangle's memorypool: items allocated in bulk from unmanaged blocks,
/// with a stack of dead items for reuse and a traversal cursor.
/// </summary>
internal unsafe struct MemoryPool
{
    public void** firstblock, nowblock;
    public void* nextitem;
    public void* deaditemstack;
    public void** pathblock;
    public void* pathitem;
    public int alignbytes;
    public int itembytes;
    public int itemsperblock;
    public int itemsfirstblock;
    public int items, maxitems;      // C `long', 32-bit on Windows x64.
    public int unallocateditems;
    public int pathitemsleft;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private readonly void* FirstItem(void** block)
    {
        nuint alignptr = (nuint)(block + 1);
        return (void*)(alignptr + (nuint)alignbytes - (alignptr % (nuint)alignbytes));
    }

    public readonly void* FirstItemOf(void** block) => FirstItem(block);

    public void Restart()
    {
        items = 0;
        maxitems = 0;
        nowblock = firstblock;
        nextitem = FirstItem(nowblock);
        unallocateditems = itemsfirstblock;
        deaditemstack = null;
    }

    public void Init(int bytecount, int itemcount, int firstitemcount, int alignment)
    {
        alignbytes = alignment > sizeof(void*) ? alignment : sizeof(void*);
        itembytes = ((bytecount - 1) / alignbytes + 1) * alignbytes;
        itemsperblock = itemcount;
        itemsfirstblock = firstitemcount == 0 ? itemcount : firstitemcount;
        firstblock = (void**)Mem.Alloc((nuint)itemsfirstblock * (nuint)itembytes +
                                       (nuint)sizeof(void*) + (nuint)alignbytes);
        *firstblock = null;
        Restart();
    }

    public void Deinit()
    {
        while (firstblock != null)
        {
            nowblock = (void**)*firstblock;
            Mem.Free(firstblock);
            firstblock = nowblock;
        }
    }

    public void* Alloc()
    {
        void* newitem;
        if (deaditemstack != null)
        {
            newitem = deaditemstack;
            deaditemstack = *(void**)deaditemstack;
        }
        else
        {
            if (unallocateditems == 0)
            {
                if (*nowblock == null)
                {
                    void** newblock = (void**)Mem.Alloc((nuint)itemsperblock * (nuint)itembytes +
                                                        (nuint)sizeof(void*) + (nuint)alignbytes);
                    *nowblock = newblock;
                    *newblock = null;
                }
                nowblock = (void**)*nowblock;
                nextitem = FirstItem(nowblock);
                unallocateditems = itemsperblock;
            }
            newitem = nextitem;
            nextitem = (byte*)nextitem + itembytes;
            unallocateditems--;
            maxitems++;
        }
        items++;
        return newitem;
    }

    /// <summary>
    /// Takes the next <paramref name="count"/> items at once: the same items, in
    /// the same order, that as many Alloc() calls would return.  Returns null,
    /// changing nothing, unless the pool has no dead items and the current block
    /// has room for all of them.
    /// </summary>
    public void* ReserveRun(int count)
    {
        if ((deaditemstack != null) || (count > unallocateditems))
        {
            return null;
        }
        void* first = nextitem;
        nextitem = (byte*)nextitem + (nint)count * itembytes;
        unallocateditems -= count;
        maxitems += count;
        items += count;
        return first;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Dealloc(void* dyingitem)
    {
        *(void**)dyingitem = deaditemstack;
        deaditemstack = dyingitem;
        items--;
    }

    /// <summary>
    /// Takes over all of <paramref name="other"/>'s items, live and dead, so
    /// that traversal and allocation continue into its blocks after this
    /// pool's.  The items this pool's current block never handed out are
    /// marked dead by <paramref name="kill"/> and join the dead stack, as do
    /// the other pool's dead items.  Both pools must have the same item size,
    /// and the other's first block must be a full-size block.  The other pool
    /// is left empty.
    /// </summary>
    public void Absorb(ref MemoryPool other, Action<nint> kill)
    {
        if ((other.itembytes != itembytes) || (other.itemsfirstblock != other.itemsperblock) ||
            (other.itemsperblock != itemsperblock) || (other.alignbytes != alignbytes))
        {
            throw new InvalidOperationException("pools differ");
        }
        // The other pool's dead items, wherever they are, go on this pool's stack.
        for (void* d = other.deaditemstack; d != null;)
        {
            void* next = *(void**)d;
            *(void**)d = deaditemstack;
            deaditemstack = d;
            d = next;
        }
        items += other.items;
        if (other.nextitem == other.FirstItem(other.firstblock))
        {
            // Nothing allocated: Traverse() would not stop at an empty block's first item.
            for (void** b = other.firstblock; b != null;)
            {
                void** next = (void**)*b;
                Mem.Free(b);
                b = next;
            }
            other = default;
            return;
        }
        // Blocks kept beyond the current one (none unless the pool was restarted).
        void** spare = (void**)*nowblock;
        while (spare != null)
        {
            void** next = (void**)*spare;
            Mem.Free(spare);
            spare = next;
        }
        for (int i = 0; i < unallocateditems; i++)
        {
            void* gap = (byte*)nextitem + (nint)i * itembytes;
            kill((nint)gap);
            *(void**)gap = deaditemstack;
            deaditemstack = gap;
        }
        maxitems += unallocateditems;
        *nowblock = other.firstblock;
        nowblock = other.nowblock;
        nextitem = other.nextitem;
        unallocateditems = other.unallocateditems;
        maxitems += other.maxitems;
        other = default;
    }

    public void TraversalInit()
    {
        pathblock = firstblock;
        pathitem = FirstItem(pathblock);
        pathitemsleft = itemsfirstblock;
    }

    public void* Traverse()
    {
        if (pathitem == nextitem)
        {
            return null;
        }
        if (pathitemsleft == 0)
        {
            pathblock = (void**)*pathblock;
            pathitem = FirstItem(pathblock);
            pathitemsleft = itemsperblock;
        }
        void* newitem = pathitem;
        pathitem = (byte*)pathitem + itembytes;
        pathitemsleft--;
        return newitem;
    }
}

/// <summary>trimalloc()/trifree() over the C runtime heap.</summary>
internal static unsafe class Mem
{
    public static void* Alloc(nuint size)
    {
        void* p = NativeMemory.Alloc(size == 0 ? 1 : size);
        if (p == null)
        {
            throw new TriangleExitException(TriangleStatus.NoMemory);
        }
        return p;
    }

    public static void Free(void* p)
    {
        if (p != null)
        {
            NativeMemory.Free(p);
        }
    }
}
