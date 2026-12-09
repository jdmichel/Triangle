// struct mesh and struct behavior of triangle.c, merged into one class so the
// ported routines can read `m->' and `b->' fields as plain fields.  Memory
// management, constructors, the quality queue and quality tests.

using System;
using System.Runtime.CompilerServices;
using static TriangleCs.Consts;

namespace TriangleCs;

internal sealed unsafe partial class Mesh
{
    // ---- struct mesh -----------------------------------------------------

    public MemoryPool triangles;
    public MemoryPool subsegs;
    public MemoryPool vertices;
    public MemoryPool viri;
    public MemoryPool badsubsegs;
    public MemoryPool badtrichunks;
    public MemoryPool flipstackers;

    // Bad triangle queues, 4095 (highest priority) to 0.  Unmanaged, like the
    // rest of the mesh, so the hot paths need no bounds checks.
    public BadTriQueue* badqueues;
    public long badtricount;
    public int* nextnonemptyq;
    public int firstnonemptyq;

    public FlipStacker* lastflip;

    public double xmin, xmax, ymin, ymax;
    public int invertices;
    public int inelements;
    public int insegments;
    public int holes;
    public int regions;
    public int undeads;
    public int edges;                 // C `long' (32-bit on Windows).
    public int mesh_dim;
    public int nextras;
    public int eextras;
    public int hullsize;              // C `long'.
    public int steinerleft;
    public int vertexmarkindex;
    public int vertex2triindex;
    public int elemattribindex;
    public int areaboundindex;
    public bool checksegments;
    public bool checkquality;
    public bool readnodefile;
    public int samples;               // C `long'.
    public uint randomseed;           // C `unsigned long'.
    public TriangleStatus fault;

    public double** sortarray;
    public Otri* regiontris;
    public TriBlock* triblocks;
    public int triblockcount;

    public nint* dummytri;
    public nint* dummytribase;
    public nint* dummysub;
    public nint* dummysubbase;

    public Otri recenttri;

    // ---- struct behavior -------------------------------------------------

    public bool poly, quality, vararea, fixedarea;
    public bool regionattrib, convex, jettison;
    public int firstnumber;
    public bool edgesout, neighbors, geomview;
    public bool nobound, nopolywritten, nonodewritten, noelewritten, noiterationnum;
    public bool noholes, noexact;
    public bool dwyer;
    public bool quiet;
    public int verbose;
    public bool usesegments;
    public int nobisect;
    public int steiner;
    public double minangle, goodangle, offconstant;
    public double maxarea;

    /// <summary>A/B test hook for the benchmark: disables the change under test.</summary>
    internal static bool Experiment;

    // ---- Messages --------------------------------------------------------

    /// <summary>printf() of the C code; Triangle prints errors and warnings to stdout.</summary>
    public static void Print(string s) => Console.Out.Write(s);

    public static void InternalError()
    {
        Print("  Please report this bug to jrs@cs.berkeley.edu\n");
        Print("  Include the message above, your input data set, and the exact\n");
        Print("    command line you used to run Triangle.\n");
        throw new TriangleExitException(TriangleStatus.Internal);
    }

    // ---- Vertex fields ---------------------------------------------------

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int VertexMark(double* vx) => ((int*)vx)[vertexmarkindex];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetVertexMark(double* vx, int value) => ((int*)vx)[vertexmarkindex] = value;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public int VertexType(double* vx) => ((int*)vx)[vertexmarkindex + 1];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetVertexType(double* vx, int value) => ((int*)vx)[vertexmarkindex + 1] = value;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public nint Vertex2Tri(double* vx) => ((nint*)vx)[vertex2triindex];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetVertex2Tri(double* vx, nint value) => ((nint*)vx)[vertex2triindex] = value;

    // ---- Triangle fields that need mesh state ------------------------------

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Dissolve(in Otri t) => t.tri[t.orient] = (nint)dummytri;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public double ElemAttribute(in Otri t, int attnum) => ((double*)t.tri)[elemattribindex + attnum];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetElemAttribute(in Otri t, int attnum, double value) => ((double*)t.tri)[elemattribindex + attnum] = value;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public double AreaBound(in Otri t) => ((double*)t.tri)[areaboundindex];
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetAreaBound(in Otri t, double value) => ((double*)t.tri)[areaboundindex] = value;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Sdissolve(in Osub s) => s.ss[s.ssorient] = (nint)dummysub;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Tsdissolve(in Otri t) => t.tri[6 + t.orient] = (nint)dummysub;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Stdissolve(in Osub s) => s.ss[6 + s.ssorient] = (nint)dummytri;

    // ---- Predicates bound to the -X switch -----------------------------------

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public double CounterClockwise(double* pa, double* pb, double* pc) =>
        Predicates.CounterClockwise(pa, pb, pc, noexact);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public double InCircle(double* pa, double* pb, double* pc, double* pd) =>
        Predicates.InCircle(pa, pb, pc, pd, noexact);

    // ---- Command line ----------------------------------------------------

    public void ParseCommandLine(string sw)
    {
        poly = quality = false;
        vararea = fixedarea = false;
        regionattrib = convex = jettison = false;
        firstnumber = 1;
        edgesout = neighbors = geomview = false;
        nobound = nopolywritten = nonodewritten = noelewritten = false;
        noiterationnum = false;
        noholes = noexact = false;
        dwyer = true;
        nobisect = 0;
        steiner = -1;
        minangle = 0.0;
        maxarea = -1.0;
        quiet = false;
        verbose = 0;

        int n = sw.Length;
        char At(int k) => k < n ? sw[k] : '\0';
        static bool IsNum(char ch) => (ch >= '0' && ch <= '9') || ch == '.';

        for (int j = 0; j < n && sw[j] != '\0'; j++)
        {
            char ch = sw[j];
            if (ch == 'p')
            {
                poly = true;
            }
            if (ch == 'q')
            {
                quality = true;
                if (IsNum(At(j + 1)))
                {
                    int start = j + 1;
                    while (IsNum(At(j + 1)))
                    {
                        j++;
                    }
                    minangle = StrToD(sw.AsSpan(start, j + 1 - start));
                }
                else
                {
                    minangle = 20.0;
                }
            }
            if (ch == 'a')
            {
                quality = true;
                if (IsNum(At(j + 1)))
                {
                    fixedarea = true;
                    int start = j + 1;
                    while (IsNum(At(j + 1)))
                    {
                        j++;
                    }
                    maxarea = StrToD(sw.AsSpan(start, j + 1 - start));
                    if (maxarea <= 0.0)
                    {
                        Print("Error:  Maximum area must be greater than zero.\n");
                        throw new TriangleExitException(TriangleStatus.MaxArea);
                    }
                }
                else
                {
                    vararea = true;
                }
            }
            if (ch == 'A') regionattrib = true;
            if (ch == 'c') convex = true;
            if (ch == 'j') jettison = true;
            if (ch == 'z') firstnumber = 0;
            if (ch == 'e') edgesout = true;
            if (ch == 'n') neighbors = true;
            if (ch == 'g') geomview = true;
            if (ch == 'B') nobound = true;
            if (ch == 'P') nopolywritten = true;
            if (ch == 'N') nonodewritten = true;
            if (ch == 'E') noelewritten = true;
            if (ch == 'O') noholes = true;
            if (ch == 'X') noexact = true;
            if (ch == 'Y') nobisect++;
            if (ch == 'S')
            {
                steiner = 0;
                while (At(j + 1) >= '0' && At(j + 1) <= '9')
                {
                    j++;
                    steiner = (int)((uint)steiner * 10u + (uint)(sw[j] - '0'));
                }
            }
            if (ch == 'l') dwyer = false;
            if (ch == 'Q') quiet = true;
            if (ch == 'V') verbose++;
        }
        usesegments = poly || quality || convex;
        goodangle = Math.Cos(minangle * PI / 180.0);
        if (goodangle == 1.0)
        {
            offconstant = 0.0;
        }
        else
        {
            offconstant = 0.475 * Math.Sqrt((1.0 + goodangle) / (1.0 - goodangle));
        }
        goodangle *= goodangle;
        if (!poly)
        {
            vararea = false;
        }
        if (!poly)
        {
            regionattrib = false;
        }
        if (jettison && nonodewritten && !quiet)
        {
            Print("Warning:  -j and -N switches are somewhat incompatible.\n");
            Print("  If any vertices are jettisoned, you will need the output\n");
            Print("  .node file to reconstruct the new node indices.");
        }
    }

    /// <summary>strtod() of a run of digits and dots: the longest valid prefix.</summary>
    private static double StrToD(ReadOnlySpan<char> s)
    {
        // strtod stops at the second '.', as C does.
        int end = 0;
        bool dot = false;
        while (end < s.Length && (char.IsAsciiDigit(s[end]) || (s[end] == '.' && !dot)))
        {
            if (s[end] == '.') dot = true;
            end++;
        }
        s = s.Slice(0, end);
        if (s.Length == 0 || (s.Length == 1 && s[0] == '.'))
        {
            return 0.0;
        }
        return double.Parse(s, System.Globalization.NumberStyles.AllowDecimalPoint,
                            System.Globalization.CultureInfo.InvariantCulture);
    }

    // ---- Memory management -------------------------------------------------

    private static nint* AlignUp(void* p, int alignbytes)
    {
        nuint alignptr = (nuint)p;
        return (nint*)(alignptr + (nuint)alignbytes - (alignptr % (nuint)alignbytes));
    }

    public void DummyInit(int trianglebytes, int subsegbytes)
    {
        dummytribase = (nint*)Mem.Alloc((nuint)trianglebytes + (nuint)triangles.alignbytes);
        dummytri = AlignUp(dummytribase, triangles.alignbytes);
        dummytri[0] = (nint)dummytri;
        dummytri[1] = (nint)dummytri;
        dummytri[2] = (nint)dummytri;
        dummytri[3] = 0;
        dummytri[4] = 0;
        dummytri[5] = 0;

        if (usesegments)
        {
            dummysubbase = (nint*)Mem.Alloc((nuint)subsegbytes + (nuint)subsegs.alignbytes);
            dummysub = AlignUp(dummysubbase, subsegs.alignbytes);
            dummysub[0] = (nint)dummysub;
            dummysub[1] = (nint)dummysub;
            dummysub[2] = 0;
            dummysub[3] = 0;
            dummysub[4] = 0;
            dummysub[5] = 0;
            dummysub[6] = (nint)dummytri;
            dummysub[7] = (nint)dummytri;
            *(int*)(dummysub + 8) = 0;

            dummytri[6] = (nint)dummysub;
            dummytri[7] = (nint)dummysub;
            dummytri[8] = (nint)dummysub;
        }
    }

    public void InitializeVertexPool()
    {
        vertexmarkindex = ((mesh_dim + nextras) * sizeof(double) + sizeof(int) - 1) / sizeof(int);
        int vertexsize = (vertexmarkindex + 2) * sizeof(int);
        if (poly)
        {
            vertex2triindex = (vertexsize + sizeof(nint) - 1) / sizeof(nint);
            vertexsize = (vertex2triindex + 1) * sizeof(nint);
        }
        vertices.Init(vertexsize, VERTEXPERBLOCK,
                      invertices > VERTEXPERBLOCK ? invertices : VERTEXPERBLOCK, sizeof(double));
    }

    public void InitializeTriSubPools()
    {
        int trisize = (6 + (usesegments ? 3 : 0)) * sizeof(nint);
        elemattribindex = (trisize + sizeof(double) - 1) / sizeof(double);
        areaboundindex = elemattribindex + eextras + (regionattrib ? 1 : 0);
        if (vararea)
        {
            trisize = (areaboundindex + 1) * sizeof(double);
        }
        else if (eextras + (regionattrib ? 1 : 0) > 0)
        {
            trisize = areaboundindex * sizeof(double);
        }
        if (neighbors && (trisize < 6 * sizeof(nint) + sizeof(int)))
        {
            trisize = 6 * sizeof(nint) + sizeof(int);
        }

        triangles.Init(trisize, TRIPERBLOCK,
                       (2 * invertices - 2) > TRIPERBLOCK ? (2 * invertices - 2) : TRIPERBLOCK, 4);

        if (usesegments)
        {
            subsegs.Init(8 * sizeof(nint) + sizeof(int), SUBSEGPERBLOCK, SUBSEGPERBLOCK, 4);
            DummyInit(triangles.itembytes, subsegs.itembytes);
        }
        else
        {
            DummyInit(triangles.itembytes, 0);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void TriangleDealloc(nint* dyingtriangle)
    {
        Otri.KillTri(dyingtriangle);
        triangles.Dealloc(dyingtriangle);
    }

    public nint* TriangleTraverse()
    {
        nint* newtriangle;
        do
        {
            newtriangle = (nint*)triangles.Traverse();
            if (newtriangle == null)
            {
                return null;
            }
        } while (Otri.DeadTri(newtriangle));
        return newtriangle;
    }

    public void SubsegDealloc(nint* dyingsubseg)
    {
        Osub.KillSubseg(dyingsubseg);
        subsegs.Dealloc(dyingsubseg);
    }

    public nint* SubsegTraverse()
    {
        nint* newsubseg;
        do
        {
            newsubseg = (nint*)subsegs.Traverse();
            if (newsubseg == null)
            {
                return null;
            }
        } while (Osub.DeadSubseg(newsubseg));
        return newsubseg;
    }

    public void VertexDealloc(double* dyingvertex)
    {
        SetVertexType(dyingvertex, DEADVERTEX);
        vertices.Dealloc(dyingvertex);
    }

    public double* VertexTraverse()
    {
        double* newvertex;
        do
        {
            newvertex = (double*)vertices.Traverse();
            if (newvertex == null)
            {
                return null;
            }
        } while (VertexType(newvertex) == DEADVERTEX);
        return newvertex;
    }

    public void BadSubsegDealloc(BadSubseg* dyingseg)
    {
        dyingseg->subsegorg = null;
        badsubsegs.Dealloc(dyingseg);
    }

    public BadSubseg* BadSubsegTraverse()
    {
        BadSubseg* newseg;
        do
        {
            newseg = (BadSubseg*)badsubsegs.Traverse();
            if (newseg == null)
            {
                return null;
            }
        } while (newseg->subsegorg == null);
        return newseg;
    }

    public double* GetVertex(int number)
    {
        // Input vertices were laid out in divide-and-conquer order.
        if ((uint)(number - firstnumber) < (uint)invertices)
        {
            return inputvertex[number - firstnumber];
        }
        void** getblock = vertices.firstblock;
        int current = firstnumber;

        if (current + vertices.itemsfirstblock <= number)
        {
            getblock = (void**)*getblock;
            current += vertices.itemsfirstblock;
            while (current + vertices.itemsperblock <= number)
            {
                getblock = (void**)*getblock;
                current += vertices.itemsperblock;
            }
        }

        byte* foundvertex = (byte*)AlignUp(getblock + 1, vertices.alignbytes);
        return (double*)(foundvertex + (nuint)vertices.itembytes * (nuint)(number - current));
    }

    public void TriangleDeinit()
    {
        CancelSeedReplay();
        if (meshthreads > 1)
        {
            // Releasing the big pools takes milliseconds; let a pool thread do it.
            MemoryPool t = triangles, v = vertices;
            triangles = default;
            vertices = default;
            System.Threading.ThreadPool.UnsafeQueueUserWorkItem(_ =>
            {
                t.Deinit();
                v.Deinit();
            }, null);
        }
        triangles.Deinit();
        Mem.Free(dummytribase);
        dummytribase = null;
        subsegs.Deinit();
        Mem.Free(dummysubbase);
        dummysubbase = null;
        vertices.Deinit();
        viri.Deinit();
        badsubsegs.Deinit();
        badtrichunks.Deinit();
        flipstackers.Deinit();
        Mem.Free(sortarray);
        sortarray = null;
        Mem.Free(regiontris);
        regiontris = null;
        Mem.Free(triblocks);
        triblocks = null;
        Mem.Free(badqueues);
        badqueues = null;
        Mem.Free(nextnonemptyq);
        nextnonemptyq = null;
        Mem.Free(inputvertex);
        inputvertex = null;
        Mem.Free(sortkeys);
        sortkeys = null;
        keyindex = null;
        Mem.Free(duplicates);
        duplicates = null;
    }

    // ---- Constructors ----------------------------------------------------

    public nint* MakeTriangle() => InitTriangle((nint*)triangles.Alloc());

    /// <summary>maketriangle()'s initialization of a freshly allocated record.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public nint* InitTriangle(nint* t)
    {
        t[0] = (nint)dummytri;
        t[1] = (nint)dummytri;
        t[2] = (nint)dummytri;
        t[3] = 0;
        t[4] = 0;
        t[5] = 0;
        if (usesegments)
        {
            t[6] = (nint)dummysub;
            t[7] = (nint)dummysub;
            t[8] = (nint)dummysub;
        }
        for (int i = 0; i < eextras; i++)
        {
            ((double*)t)[elemattribindex + i] = 0.0;
        }
        if (vararea)
        {
            ((double*)t)[areaboundindex] = -1.0;
        }
        return t;
    }

    public nint* MakeSubseg()
    {
        nint* s = (nint*)subsegs.Alloc();
        s[0] = (nint)dummysub;
        s[1] = (nint)dummysub;
        s[2] = 0;
        s[3] = 0;
        s[4] = 0;
        s[5] = 0;
        s[6] = (nint)dummytri;
        s[7] = (nint)dummytri;
        *(int*)(s + 8) = 0;
        return s;
    }

    // ---- Initialization --------------------------------------------------

    public void TriangleInit()
    {
        vertices = default;
        triangles = default;
        subsegs = default;
        viri = default;
        badsubsegs = default;
        badtrichunks = default;
        flipstackers = default;

        recenttri.tri = null;
        undeads = 0;
        samples = 1;
        checksegments = false;
        checkquality = false;
        randomseed = 1;
        fault = TriangleStatus.Ok;
        dummytri = dummytribase = null;
        dummysub = dummysubbase = null;
        sortarray = null;
        regiontris = null;
        triblocks = null;
        triblockcount = 0;
        badqueues = null;
        badtricount = 0;
        nextnonemptyq = null;
        inputvertex = null;
        sortkeys = null;
        keyindex = null;
        duplicates = null;
        sortedcount = 0;
    }

    /// <summary>randomnation(): Triangle's linear congruential generator, in 32-bit arithmetic.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public uint RandomNation(uint choices)
    {
        randomseed = (randomseed * 1366u + 150889u) % 714025u;
        return randomseed / (714025u / choices + 1);
    }

    // ---- Quality queue -----------------------------------------------------

    private static int QueueExponentSlow(double length)
    {
        int exponent = 0;
        while (length > 2.0)
        {
            int expincrement = 1;
            double multiplier = 0.5;
            while (length * multiplier * multiplier > 1.0)
            {
                expincrement *= 2;
                multiplier *= multiplier;
            }
            exponent += expincrement;
            length *= multiplier;
        }
        return 2 * exponent + (length > SQUAREROOTTWO ? 1 : 0);
    }

    private static int QueueExponent(double length)
    {
        if (length >= 1.0)
        {
            ulong bits = BitConverter.DoubleToUInt64Bits(length);
            int exponent = (int)(bits >> 52) - 1023;
            if (exponent < 1024)
            {
                ulong fraction = bits & ((1UL << 52) - 1);
                if (fraction == 0)
                {
                    return (exponent > 0) ? 2 * exponent - 1 : 0;
                }
                double reduced = BitConverter.UInt64BitsToDouble(fraction | (1023UL << 52));
                return 2 * exponent + (reduced > SQUAREROOTTWO ? 1 : 0);
            }
        }
        return QueueExponentSlow(length);
    }

    public void EnqueueBadTriang(BadTriang* badtri)
    {
        *EnqueueSlot(badtri->key) = *badtri;
    }

    /// <summary>
    /// enqueuebadtriang() up to the store: append a slot for a bad triangle of
    /// the given key to the right queue, for the caller to fill.  Filling it
    /// in place spares a copy that, read back wider than it was written,
    /// would stall store forwarding.
    /// </summary>
    private BadTriang* EnqueueSlot(double key)
    {
        double length;
        bool posexponent;
        if (key >= 1.0)
        {
            length = key;
            posexponent = true;
        }
        else
        {
            length = 1.0 / key;
            posexponent = false;
        }
        int exponent = QueueExponent(length);
        int queuenumber = posexponent ? 2047 - exponent : 2048 + exponent;
        if ((queuenumber < 0) || (queuenumber > 4095))
        {
            if (fault == TriangleStatus.Ok)
            {
                fault = TriangleStatus.DegenerateEdge;
            }
            queuenumber = (queuenumber < 0) ? 0 : 4095;
        }

        BadTriQueue* queue = badqueues + queuenumber;
        if (queue->first == null)
        {
            if (queuenumber > firstnonemptyq)
            {
                nextnonemptyq[queuenumber] = firstnonemptyq;
                firstnonemptyq = queuenumber;
            }
            else
            {
                int i = queuenumber + 1;
                while (badqueues[i].first == null)
                {
                    i++;
                }
                nextnonemptyq[queuenumber] = nextnonemptyq[i];
                nextnonemptyq[i] = queuenumber;
            }
            queue->first = queue->last = NewBadTriChunk();
            queue->head = queue->tail = 0;
        }
        else if (queue->tail == BADTRICHUNK)
        {
            BadTriChunk* chunk = NewBadTriChunk();
            queue->last->next = chunk;
            queue->last = chunk;
            queue->tail = 0;
        }
        badtricount++;
        return BadTriChunk.Items(queue->last) + queue->tail++;
    }

    private BadTriChunk* NewBadTriChunk()
    {
        BadTriChunk* chunk = (BadTriChunk*)badtrichunks.Alloc();
        chunk->next = null;
        return chunk;
    }

    public void EnqueueBadTri(Otri enqtri, double minedge, double* enqapex, double* enqorg, double* enqdest)
    {
        BadTriang* newbad = EnqueueSlot(minedge);
        newbad->poortri = (nint*)enqtri.Encode();
        newbad->key = minedge;
        newbad->triangapex = enqapex;
        newbad->triangorg = enqorg;
        newbad->triangdest = enqdest;
    }

    /// <summary>Copy the highest-priority bad triangle out of its queue; false if all are empty.</summary>
    public bool DequeueBadTriang(BadTriang* result)
    {
        if (firstnonemptyq < 0)
        {
            return false;
        }
        BadTriQueue* queue = badqueues + firstnonemptyq;
        BadTriChunk* chunk = queue->first;
        *result = BadTriChunk.Items(chunk)[queue->head++];
        badtricount--;
        if (chunk == queue->last)
        {
            if (queue->head == queue->tail)
            {
                badtrichunks.Dealloc(chunk);
                queue->first = queue->last = null;
                firstnonemptyq = nextnonemptyq[firstnonemptyq];
            }
        }
        else if (queue->head == BADTRICHUNK)
        {
            queue->first = chunk->next;
            queue->head = 0;
            badtrichunks.Dealloc(chunk);
        }
        return true;
    }

    public int CheckSeg4Encroach(Osub testsubseg)
    {
        if (locking && (testsubseg.Mark() == LockMark))
        {
            // A cut between regions refined on other threads: never split,
            // and the far side belongs to another worker.
            return 0;
        }
        int encroached = 0;
        int sides = 0;
        double* eorg = testsubseg.Sorg();
        double* edest = testsubseg.Sdest();
        double* eapex;
        double dotproduct;

        Otri neighbortri = testsubseg.Stpivot();
        if (neighbortri.tri != dummytri)
        {
            sides++;
            eapex = neighbortri.Apex();
            dotproduct = (eorg[0] - eapex[0]) * (edest[0] - eapex[0]) +
                         (eorg[1] - eapex[1]) * (edest[1] - eapex[1]);
            if (dotproduct < 0.0)
            {
                if (dotproduct * dotproduct >=
                    (2.0 * goodangle - 1.0) * (2.0 * goodangle - 1.0) *
                    ((eorg[0] - eapex[0]) * (eorg[0] - eapex[0]) +
                     (eorg[1] - eapex[1]) * (eorg[1] - eapex[1])) *
                    ((edest[0] - eapex[0]) * (edest[0] - eapex[0]) +
                     (edest[1] - eapex[1]) * (edest[1] - eapex[1])))
                {
                    encroached = 1;
                }
            }
        }
        Osub testsym = testsubseg.Ssym();
        neighbortri = testsym.Stpivot();
        if (neighbortri.tri != dummytri)
        {
            sides++;
            eapex = neighbortri.Apex();
            dotproduct = (eorg[0] - eapex[0]) * (edest[0] - eapex[0]) +
                         (eorg[1] - eapex[1]) * (edest[1] - eapex[1]);
            if (dotproduct < 0.0)
            {
                if (dotproduct * dotproduct >=
                    (2.0 * goodangle - 1.0) * (2.0 * goodangle - 1.0) *
                    ((eorg[0] - eapex[0]) * (eorg[0] - eapex[0]) +
                     (eorg[1] - eapex[1]) * (eorg[1] - eapex[1])) *
                    ((edest[0] - eapex[0]) * (edest[0] - eapex[0]) +
                     (edest[1] - eapex[1]) * (edest[1] - eapex[1])))
                {
                    encroached += 2;
                }
            }
        }

        if (encroached != 0 && (nobisect == 0 || ((nobisect == 1) && (sides == 2))))
        {
            BadSubseg* encroachedseg = (BadSubseg*)badsubsegs.Alloc();
            if (encroached == 1)
            {
                encroachedseg->encsubseg = testsubseg.Sencode();
                encroachedseg->subsegorg = eorg;
                encroachedseg->subsegdest = edest;
            }
            else
            {
                encroachedseg->encsubseg = testsym.Sencode();
                encroachedseg->subsegorg = edest;
                encroachedseg->subsegdest = eorg;
            }
        }
        return encroached;
    }

    public void TestTriangle(Otri testtri)
    {
        if (IsBadTriangle(testtri, out double minedge))
        {
            EnqueueBadTri(testtri, minedge, testtri.Apex(), testtri.Org(), testtri.Dest());
        }
    }

    /// <summary>
    /// testtriangle()'s test, without the queue: whether the triangle is too
    /// large or has too small an angle (and is not exempt because its shortest
    /// edge joins two segments at a small input angle), and its shortest edge.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool IsBadTriangle(Otri testtri, out double minedge)
    {
        Otri tri1, tri2;
        Osub testsub;
        double* base1;
        double* base2;
        double* org1;
        double* dest1;
        double* org2;
        double* dest2;
        double* joinvertex;
        double angle, area, dist1, dist2;

        double* torg = testtri.Org();
        double* tdest = testtri.Dest();
        double* tapex = testtri.Apex();
        double dxod = torg[0] - tdest[0];
        double dyod = torg[1] - tdest[1];
        double dxda = tdest[0] - tapex[0];
        double dyda = tdest[1] - tapex[1];
        double dxao = tapex[0] - torg[0];
        double dyao = tapex[1] - torg[1];
        double dxod2 = dxod * dxod;
        double dyod2 = dyod * dyod;
        double dxda2 = dxda * dxda;
        double dyda2 = dyda * dyda;
        double dxao2 = dxao * dxao;
        double dyao2 = dyao * dyao;
        double apexlen = dxod2 + dyod2;
        double orglen = dxda2 + dyda2;
        double destlen = dxao2 + dyao2;

        if ((apexlen < orglen) && (apexlen < destlen))
        {
            minedge = apexlen;
            angle = dxda * dxao + dyda * dyao;
            angle = angle * angle / (orglen * destlen);
            base1 = torg;
            base2 = tdest;
            tri1 = testtri;
        }
        else if (orglen < destlen)
        {
            minedge = orglen;
            angle = dxod * dxao + dyod * dyao;
            angle = angle * angle / (apexlen * destlen);
            base1 = tdest;
            base2 = tapex;
            tri1 = testtri.Lnext();
        }
        else
        {
            minedge = destlen;
            angle = dxod * dxda + dyod * dyda;
            angle = angle * angle / (apexlen * orglen);
            base1 = tapex;
            base2 = torg;
            tri1 = testtri.Lprev();
        }

        if (vararea || fixedarea)
        {
            area = 0.5 * (dxod * dyda - dyod * dxda);
            if (fixedarea && (area > maxarea))
            {
                return true;
            }
            if (vararea && (area > AreaBound(testtri)) && (AreaBound(testtri) > 0.0))
            {
                return true;
            }
        }

        if (angle > goodangle)
        {
            if ((VertexType(base1) == SEGMENTVERTEX) && (VertexType(base2) == SEGMENTVERTEX))
            {
                testsub = tri1.Tspivot();
                if (testsub.ss == dummysub)
                {
                    tri2 = tri1;
                    do
                    {
                        tri1.OprevSelf();
                        testsub = tri1.Tspivot();
                    } while (testsub.ss == dummysub);
                    org1 = testsub.Segorg();
                    dest1 = testsub.Segdest();
                    do
                    {
                        tri2.DnextSelf();
                        testsub = tri2.Tspivot();
                    } while (testsub.ss == dummysub);
                    org2 = testsub.Segorg();
                    dest2 = testsub.Segdest();
                    joinvertex = null;
                    if ((dest1[0] == org2[0]) && (dest1[1] == org2[1]))
                    {
                        joinvertex = dest1;
                    }
                    else if ((org1[0] == dest2[0]) && (org1[1] == dest2[1]))
                    {
                        joinvertex = org1;
                    }
                    if (joinvertex != null)
                    {
                        dist1 = ((base1[0] - joinvertex[0]) * (base1[0] - joinvertex[0]) +
                                 (base1[1] - joinvertex[1]) * (base1[1] - joinvertex[1]));
                        dist2 = ((base2[0] - joinvertex[0]) * (base2[0] - joinvertex[0]) +
                                 (base2[1] - joinvertex[1]) * (base2[1] - joinvertex[1]));
                        if ((dist1 < 1.001 * dist2) && (dist1 > 0.999 * dist2))
                        {
                            return false;
                        }
                    }
                }
            }
            return true;
        }
        return false;
    }

    public void FindCircumcenter(double* torg, double* tdest, double* tapex,
                                 double* circumcenter, out double xi, out double eta, bool offcenter)
    {
        double xdo = tdest[0] - torg[0];
        double ydo = tdest[1] - torg[1];
        double xao = tapex[0] - torg[0];
        double yao = tapex[1] - torg[1];
        double dodist = xdo * xdo + ydo * ydo;
        double aodist = xao * xao + yao * yao;
        double dadist = (tdest[0] - tapex[0]) * (tdest[0] - tapex[0]) +
                        (tdest[1] - tapex[1]) * (tdest[1] - tapex[1]);
        double denominator;
        if (noexact)
        {
            denominator = 0.5 / (xdo * yao - xao * ydo);
        }
        else
        {
            denominator = 0.5 / CounterClockwise(tdest, tapex, torg);
        }
        double dx = (yao * dodist - ydo * aodist) * denominator;
        double dy = (xdo * aodist - xao * dodist) * denominator;
        double dxoff, dyoff;

        if ((dodist < aodist) && (dodist < dadist))
        {
            if (offcenter && (offconstant > 0.0))
            {
                dxoff = 0.5 * xdo - offconstant * ydo;
                dyoff = 0.5 * ydo + offconstant * xdo;
                if (dxoff * dxoff + dyoff * dyoff < dx * dx + dy * dy)
                {
                    dx = dxoff;
                    dy = dyoff;
                }
            }
        }
        else if (aodist < dadist)
        {
            if (offcenter && (offconstant > 0.0))
            {
                dxoff = 0.5 * xao + offconstant * yao;
                dyoff = 0.5 * yao - offconstant * xao;
                if (dxoff * dxoff + dyoff * dyoff < dx * dx + dy * dy)
                {
                    dx = dxoff;
                    dy = dyoff;
                }
            }
        }
        else
        {
            if (offcenter && (offconstant > 0.0))
            {
                dxoff = 0.5 * (tapex[0] - tdest[0]) - offconstant * (tapex[1] - tdest[1]);
                dyoff = 0.5 * (tapex[1] - tdest[1]) + offconstant * (tapex[0] - tdest[0]);
                if (dxoff * dxoff + dyoff * dyoff <
                    (dx - xdo) * (dx - xdo) + (dy - ydo) * (dy - ydo))
                {
                    dx = xdo + dxoff;
                    dy = ydo + dyoff;
                }
            }
        }

        circumcenter[0] = torg[0] + dx;
        circumcenter[1] = torg[1] + dy;
        xi = (yao * dx - xao * dy) * (2.0 * denominator);
        eta = (xdo * dy - ydo * dx) * (2.0 * denominator);
    }
}
