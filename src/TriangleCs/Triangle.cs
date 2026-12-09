// Public API: struct triangulateio and triangulate().

namespace TriangleCs;

/// <summary>
/// The managed counterpart of struct triangulateio.  Arrays are flat, as in C:
/// PointList holds x0, y0, x1, y1, ...; TriangleList holds three corners per
/// triangle; and so on.  Output arrays that are already present and long enough
/// are written in place, as the C library writes to arrays the caller supplies.
/// </summary>
public sealed class TriangulateIO
{
    public double[] PointList;
    public double[] PointAttributeList;
    public int[] PointMarkerList;
    public int NumberOfPoints;
    public int NumberOfPointAttributes;

    public int[] TriangleList;
    public double[] TriangleAttributeList;
    public int[] NeighborList;
    public int NumberOfTriangles;
    public int NumberOfCorners;
    public int NumberOfTriangleAttributes;

    public int[] SegmentList;
    public int[] SegmentMarkerList;
    public int NumberOfSegments;

    public double[] HoleList;
    public int NumberOfHoles;

    public double[] RegionList;
    public int NumberOfRegions;

    public int[] EdgeList;
    public int[] EdgeMarkerList;
    public int NumberOfEdges;

    internal TriangulateIO Clone() => (TriangulateIO)MemberwiseClone();

    internal void CopyFrom(TriangulateIO o)
    {
        PointList = o.PointList;
        PointAttributeList = o.PointAttributeList;
        PointMarkerList = o.PointMarkerList;
        NumberOfPoints = o.NumberOfPoints;
        NumberOfPointAttributes = o.NumberOfPointAttributes;
        TriangleList = o.TriangleList;
        TriangleAttributeList = o.TriangleAttributeList;
        NeighborList = o.NeighborList;
        NumberOfTriangles = o.NumberOfTriangles;
        NumberOfCorners = o.NumberOfCorners;
        NumberOfTriangleAttributes = o.NumberOfTriangleAttributes;
        SegmentList = o.SegmentList;
        SegmentMarkerList = o.SegmentMarkerList;
        NumberOfSegments = o.NumberOfSegments;
        HoleList = o.HoleList;
        NumberOfHoles = o.NumberOfHoles;
        RegionList = o.RegionList;
        NumberOfRegions = o.NumberOfRegions;
        EdgeList = o.EdgeList;
        EdgeMarkerList = o.EdgeMarkerList;
        NumberOfEdges = o.NumberOfEdges;
    }
}

/// <summary>What kind of mesher <see cref="Triangle.Triangulate(string, TriangulateIO, TriangulateIO, TriangulateOptions)"/> is.</summary>
public enum MeshingMode
{
    /// <summary>
    /// The default: output identical to C Triangle's for the same switches and
    /// input (vertex numbers, triangle order, neighbors), with any number of
    /// threads.
    /// </summary>
    MatchTriangle,

    /// <summary>
    /// Skips the work done only to reproduce Triangle's internal random
    /// choices.  The mesh meets the same constraints and is the same for any
    /// number of threads, but which copy of a duplicate input vertex survives,
    /// and the order in which triangles are created (so their numbers, and in
    /// refinement the Steiner points), can differ from C Triangle's.  Faster
    /// with many threads and segments, holes or refinement.
    /// </summary>
    Fast,

    /// <summary>
    /// Fast, and quality refinement with an area limit (-a, fixed or regional) is split
    /// into regions refined at the same time.  The mesh meets the same angle
    /// and area constraints and is the same for any number of threads, but its
    /// Steiner points differ from the other modes'.  Refinement without an
    /// area limit, or of a mesh expected to stay under about 100,000
    /// triangles, runs as in Fast.
    /// </summary>
    ParallelRefinement,
}

/// <summary>How <see cref="Triangle.Triangulate(string, TriangulateIO, TriangulateIO, TriangulateOptions)"/> works, beyond the switches.</summary>
public sealed class TriangulateOptions
{
    internal static readonly TriangulateOptions Default = new();

    /// <summary>Threads one triangulation may use.  1, the default, runs everything on the caller's thread.</summary>
    public int Threads { get; init; } = 1;

    /// <summary>The kind of mesher; <see cref="MeshingMode.MatchTriangle"/> by default.</summary>
    public MeshingMode Mode { get; init; } = MeshingMode.MatchTriangle;
}

public static class Triangle
{
    /// <summary>
    /// triangulate(): returns TriangleStatus.Ok on success.  On failure,
    /// <paramref name="output"/> is left as it was.  Thread-safe: each call has
    /// its own state, so several threads may triangulate at once.
    /// </summary>
    public static TriangleStatus Triangulate(string switches, TriangulateIO input, TriangulateIO output) =>
        Triangulate(switches, input, output, TriangulateOptions.Default);

    /// <summary>
    /// triangulate() that may split the Delaunay triangulation of one large
    /// input across up to <paramref name="threads"/> threads.  The output is
    /// identical to the single-threaded call's.
    /// </summary>
    public static TriangleStatus Triangulate(string switches, TriangulateIO input, TriangulateIO output, int threads) =>
        Triangulate(switches, input, output, new TriangulateOptions { Threads = threads });

    /// <summary>triangulate() with the choices of <see cref="TriangulateOptions"/>.</summary>
    public static TriangleStatus Triangulate(string switches, TriangulateIO input, TriangulateIO output,
                                             TriangulateOptions options)
    {
        if ((switches == null) || (input == null) || (output == null) || (options == null))
        {
            return TriangleStatus.InvalidInput;
        }
        Mesh m = new Mesh();
        m.TriangleInit();
        m.meshthreads = options.Threads < 1 ? 1 : options.Threads;
        m.matchtriangle = options.Mode == MeshingMode.MatchTriangle;
        m.parallelrefine = options.Mode == MeshingMode.ParallelRefinement;
        TriangulateIO result = output.Clone();
        TriangleStatus status;
        try
        {
            m.TriangulateMesh(switches, input, result);
            status = TriangleStatus.Ok;
        }
        catch (TriangleExitException e)
        {
            status = e.Status;
        }
        catch (System.OutOfMemoryException)
        {
            status = TriangleStatus.NoMemory;
        }
        finally
        {
            m.TriangleDeinit();
        }
        if (status == TriangleStatus.Ok)
        {
            output.CopyFrom(result);
        }
        return status;
    }

    /// <summary>tristrerror(): describes a status returned by Triangulate().</summary>
    public static string StrError(TriangleStatus status) => status switch
    {
        TriangleStatus.Ok => "success",
        TriangleStatus.MaxArea => "maximum area must be greater than zero",
        TriangleStatus.TooFewVertices => "input must have at least three input vertices",
        TriangleStatus.InvalidInput => "invalid input: a required argument or array is NULL, " +
                                       "a count is negative, or there are too many points",
        TriangleStatus.NonFinite => "input contains a NaN or infinite coordinate",
        TriangleStatus.Precision => "ran out of precision: the mesh cannot be refined further with " +
                                    "double-precision arithmetic; try a larger minimum angle or " +
                                    "maximum area",
        TriangleStatus.Internal => "internal error",
        TriangleStatus.NoMemory => "out of memory",
        TriangleStatus.Identical => "all input vertices are at the same location",
        TriangleStatus.DegenerateEdge => "quality refinement met a triangle edge of zero or infinite " +
                                         "length: two mesh vertices coincide, as when several segments " +
                                         "cross at almost the same point",
        _ => "unknown status code",
    };
}
