# TriangleCs: a C# port of Triangle

A C# (.NET 10) translation of Jonathan Shewchuk's Triangle, made from the
reduced, library-only version at
[danlewis783/triangle](https://github.com/danlewis783/triangle) (branch
`light`, commit `12db9d1`), plus benchmarks that compare it with the C code.

**Findings:** [bench/RESULTS.md](bench/RESULTS.md).

In brief: in the default mode (`MeshingMode.MatchTriangle`) every output is
byte-identical to the C library's. It runs about 1.2–2.0x faster on a single
thread and keeps that lead when many meshes run in parallel. A single mesh
can also be split across threads, with the output still byte-identical. Two
other modes, `Fast` and `ParallelRefinement`, give up the exact match for
more speed; the second refines quality meshes on many threads.

## Layout

```
src/TriangleCs/           the C# mesher (triangulate() and triangulateio)
bench/cs/TriangleBench/   C# benchmark and correctness checks
bench/c/                  C benchmark, built against the reference
bench/RESULTS.md          results and how to reproduce them
```

## Building

The benchmarks expect the C reference checked out beside this repository:

```
parent/
  reference/   git clone -b light https://github.com/danlewis783/triangle reference
  triangle/    this repository
```

The C# mesher builds on its own with `dotnet build src/TriangleCs`. See the
end of [bench/RESULTS.md](bench/RESULTS.md) for the full benchmark steps.

## License

The C# code is derived from Triangle and is under Triangle's terms: it
remains under Jonathan Shewchuk's copyright, it is free, and commercial
distribution needs his permission. See [NOTICE](NOTICE).
