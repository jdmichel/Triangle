// P/Invoke binding to the C reference library (a triangle.dll build), for
// profiling and differential tests.

using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using TriangleCs;

[StructLayout(LayoutKind.Sequential)]
internal unsafe struct NativeIO
{
    public double* pointlist;
    public double* pointattributelist;
    public int* pointmarkerlist;
    public int numberofpoints;
    public int numberofpointattributes;
    public int* trianglelist;
    public double* triangleattributelist;
    public double* trianglearealist;
    public int* neighborlist;
    public int numberoftriangles;
    public int numberofcorners;
    public int numberoftriangleattributes;
    public int* segmentlist;
    public int* segmentmarkerlist;
    public int numberofsegments;
    public double* holelist;
    public int numberofholes;
    public double* regionlist;
    public int numberofregions;
    public int* edgelist;
    public int* edgemarkerlist;
    public double* normlist;
    public int numberofedges;
}

internal static unsafe class NativeTriangle
{
    private static delegate* unmanaged<byte*, NativeIO*, NativeIO*, NativeIO*, int> triangulate;
    private static delegate* unmanaged<void*, void> trifree;
    public static nint Module;

    public static void Load(string dll)
    {
        Module = NativeLibrary.Load(dll);
        triangulate = (delegate* unmanaged<byte*, NativeIO*, NativeIO*, NativeIO*, int>)NativeLibrary.GetExport(Module, "triangulate");
        trifree = (delegate* unmanaged<void*, void>)NativeLibrary.GetExport(Module, "trifree");
    }

    /// <summary>Function start RVAs and names from an MSVC /MAP file.</summary>
    public static List<(ulong rva, string name)> ReadMap(string map)
    {
        var list = new List<(ulong, string)>();
        ulong preferred = 0x180000000;
        foreach (string line in File.ReadLines(map))
        {
            string[] t = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (line.Contains("Preferred load address is"))
            {
                preferred = Convert.ToUInt64(t[^1], 16);
            }
            else if (t.Length >= 4 && t[0].StartsWith("0001:") && t[3] == "f")
            {
                list.Add((Convert.ToUInt64(t[2], 16) - preferred, t[1]));
            }
        }
        list.Sort((a, b) => a.Item1.CompareTo(b.Item1));
        return list;
    }

    /// <summary>Run triangulate() on the C library and free its output.</summary>
    public static int Run(string switches, TriangulateIO src, out int ntri)
    {
        NativeIO input = default, output = default;
        byte* sw = stackalloc byte[64];
        int k = 0;
        foreach (char c in switches) sw[k++] = (byte)c;
        sw[k] = 0;
        fixed (double* pl = src.PointList)
        fixed (int* sl = src.SegmentList)
        fixed (int* sml = src.SegmentMarkerList)
        fixed (double* hl = src.HoleList)
        fixed (double* rl = src.RegionList)
        {
            input.pointlist = pl;
            input.numberofpoints = src.NumberOfPoints;
            input.segmentlist = sl;
            input.segmentmarkerlist = sml;
            input.numberofsegments = src.NumberOfSegments;
            input.holelist = hl;
            input.numberofholes = src.NumberOfHoles;
            input.regionlist = rl;
            input.numberofregions = src.NumberOfRegions;
            int status = triangulate(sw, &input, &output, null);
            ntri = output.numberoftriangles;
            trifree(output.pointlist); trifree(output.pointattributelist); trifree(output.pointmarkerlist);
            trifree(output.trianglelist); trifree(output.triangleattributelist); trifree(output.neighborlist);
            trifree(output.segmentlist); trifree(output.segmentmarkerlist); trifree(output.edgelist);
            trifree(output.edgemarkerlist);
            return status;
        }
    }
}
