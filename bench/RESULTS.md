# C# port of Triangle: benchmark results

Baseline: `reference/` at branch `light` (12db9d1), built by `bench/c/build.ps1`
(MSVC `/O2 /fp:strict`). C#: `src/TriangleCs` on .NET 10, run by
`bench/cs/TriangleBench`. Machine: Intel Core Ultra 7 265K (8 P-cores + 12
E-cores, AVX2), Windows 11.

With `TriangulateOptions.Mode = MeshingMode.MatchTriangle` (the default),
every C# output is byte-identical to the C output. The checks:

- FNV-1a checksums of every output array, the same in both benches.
- `TriangleBench golden`, against `reference/test/golden`.
- `predicates`: 298 cases.
- `partition`: 300k randomized cases against the scalar Hoare loop.
- In threaded runs, every thread's output is checked.
- `equiv`: 24 inputs (duplicates, with attributes, markers and `-j`;
  collinear; ties; clusters; CDT; quality) give the same output with 1 and
  with 2, 3, 8 and 20 threads per mesh. This holds at the default thresholds
  and with parallelism forced down to tiny subproblems. It checks that the
  parallel ordering gives the sequential arrangement, kept duplicates and
  random seed on 8 inputs. In `MeshingMode.Fast`, it checks that every
  input gives the same output with 1, 2, 3, 8 and 20 threads. In
  `MeshingMode.ParallelRefinement`, it checks that every quality input gives
  a valid mesh (see below), the same with 1, 2, 3, 8 and 20 threads. With
  the thresholds forced down, the small inputs are split into 15–44 regions.

## Single thread

Best of 5 runs, with C and C# runs interleaved, in ms.

| workload | switches | C | C# | speedup |
|---|---|---:|---:|---:|
| delaunay_uniform_100k | `zQ` | 37.7 | 25.4 | 1.49x |
| delaunay_uniform_1m | `zQ` | 524.8 | 269.3 | 1.95x |
| delaunay_grid_500 | `zQ` | 100.9 | 68.7 | 1.47x |
| cdt_polygon_200k | `pzQ` | 96.6 | 65.4 | 1.48x |
| quality_square_1m | `pq30a0.000001zQ` | 976.5 | 647.5 | 1.51x |
| quality_annulus | `pq33a0.00001zQ` | 114.1 | 95.8 | 1.19x |
| full_output_uniform | `zenQ` | 87.0 | 59.2 | 1.47x |

## Parallel throughput (his approach: independent triangulations per thread)

Wall time divided by the total number of runs, in ms per run. The scaling
column compares each implementation with its own best single-thread time.

| workload | C, 8 thr | C#, 8 thr | C, 20 thr | C#, 20 thr | scaling C / C#, 8 thr |
|---|---:|---:|---:|---:|---|
| delaunay_uniform_100k | 5.26 | 3.73 | 2.59 | 2.04 | 7.1x / 6.9x |
| delaunay_uniform_1m | 86.0 | 45.5 | 50.0 | 25.1 | 6.0x / 5.9x |
| delaunay_grid_500 | 15.6 | 11.1 | 6.97 | 5.65 | 6.4x / 6.1x |
| cdt_polygon_200k | 17.2 | 11.3 | 9.01 | 6.32 | 5.7x / 5.7x |
| quality_square_1m | 220.0 | 149.8 | 232.0 | 124.7 | 4.4x / 4.3x |
| quality_annulus | 23.0 | 17.5 | 29.8 | 20.3 | 4.4x / 4.7x |
| full_output_uniform | 16.5 | 10.7 | 8.08 | 6.28 | 5.3x / 5.5x |

- The port keeps no global state, like the C code, so it parallelizes the
  same way and with the same scaling. Its per-run lead holds under load:
  1.3–2.0x.
- Delaunay and CDT are compute-bound. They scale about 6x on the 8 P-cores
  and 10–12x on all 20 threads.
- Quality refinement is memory-bound: random walks over a 50–150 MB mesh
  per thread. It saturates at about 4.5x on 8 threads. Going to 20 threads
  adds little on the 1M mesh and makes the annulus slower, in C as well. For
  quality-heavy batches, use about one thread per P-core.
- Workstation GC is faster than server GC here: server GC lost 5–25% at 20
  threads.

## Threads within one mesh

`Triangle.Triangulate(switches, input, output, threads)`, or the overload
taking `TriangulateOptions { Threads = n }`, splits one triangulation across
up to `threads` threads (inputs of 16384+ vertices). The output stays
byte-identical.

Single mesh, ms, best of 3 interleaved rounds of 7 runs. In this session the
machine ran about 5% slower than in the single-thread table above.

| workload | C | C# 1 thr | C# 8 thr | C# 20 thr | C# 20 thr vs C# 1 / C |
|---|---:|---:|---:|---:|---|
| delaunay_uniform_100k | 38.8 | 26.6 | 13.0 | 10.9 | 2.4x / 3.6x |
| delaunay_uniform_1m | 558.9 | 289.5 | 49.2 | 40.8 | 7.1x / 13.7x |
| delaunay_grid_500 | 107.7 | 75.0 | 13.7 | 11.8 | 6.4x / 9.1x |
| cdt_polygon_200k | 105.8 | 73.9 | 25.0 | 21.5 | 3.4x / 4.9x |
| quality_square_1m | 1119.7 | 703.3 | 681.7 | 702.6 | 1.0x / 1.6x |
| quality_annulus | 133.0 | 101.2 | 100.5 | 98.8 | 1.0x / 1.3x |
| full_output_uniform | 95.5 | 62.2 | 22.6 | 21.0 | 3.0x / 4.5x |

Medians at 20 threads are noisier than bests (E-cores, OS scheduling, and the
first runs while the JIT and thread pool warm up).

How each stage keeps the sequential result:

1. **Divide and conquer.** A subproblem of n vertices makes exactly 2n - 2
   triangles (2 for two vertices, 4 for three, 2 per merge) and frees none.
   So each subproblem's triangles fill a run of pool slots known in advance,
   which are the slots the sequential allocation fills. The top levels form a
   binary tree. Its leaves are triangulated in parallel, then each level's
   merges run in parallel. The halves share no vertices and no slots, so they
   need no locks.
2. **Ordering.** For distinct vertices, the arrangement that `vertexsort` and
   `alternateaxes` produce does not depend on the random pivots:
   - the sort is by (x, y);
   - each median split puts the smaller half first;
   - the leaves of two or three vertices are sorted.

   So the arrangement is computed with any method: a sample sort, then
   level-by-level median splits.

   The random seed afterward matters only if `locate()` runs (segments, holes,
   refinement). For those switches, the exact sequential ordering is replayed
   in the background on a copy of the keys, and `Locate()` waits for its
   seed. Pure Delaunay never needs it.

   Duplicates are removed in parallel too, keeping each one's lowest input
   index for now. Which copy `triangle.c` keeps depends on the exact swaps of
   its sort. So the replay also runs for duplicates and records the copies C
   keeps. After the divide and conquer, wherever the two choices differ, the
   two vertices trade attributes, marker and input index. The coordinates
   are equal, so the triangulation is unaffected. The replay's sort alone
   takes 41 ms at 1M points, about as long as the parallel triangulation.
3. **Transfer and output.** Vertex k goes to pool slot k. Triangle output
   numbers come from per-chunk live counts, taken from the pool's dead-item
   stack instead of a second pass over the pool.

1M uniform Delaunay at 20 threads, median ms per phase:

| sample sort | median splits | transfer | divide & conquer | output | other |
|---:|---:|---:|---:|---:|---:|
| 7.2 | 9.3 | 4.0 | 13.7 | 4.7 | 1.9 |

- The divide-and-conquer leaves take 12 ms on 20 threads. That is about half
  of linear scaling, because the E-cores are slower on MergeHulls' branchy
  code. On 8 threads they are 88% efficient. The merges take 1.4 ms.
- The median splits do about 70 ms of work in total. The top levels have only
  2, 4 or 8 subarrays, so they leave threads idle for about 4 ms.

Not parallel: segment insertion, hole carving, quality refinement, and the
edge and neighbor output. So CDT gets 3.4x, full output 3x, and quality
nothing. The seed replay (about 115 ms of work at 1M) runs alongside the
other stages. It adds time only when `locate()` needs the seed before the
replay ends: with 1M points and segments, segment insertion waits about
75 ms for it (see `cdt_breaklines_1m` below).

Lessons from the prototype:

- **Lambdas in a recursive method.** A lambda that captures a method's
  parameters makes C# allocate a closure on every call, including calls that
  never fork. It also moves the captured pointers out of registers. Putting
  the forks in separate methods made the parallel sort about 2x faster.
- **Nested fork-join on the thread pool.** Recursive fork-join with blocking
  waits starved the pool, and timings swung with fork depth. Level-by-level
  `Parallel.For` passes have no nested waits and gave steady times.
- **Branches the JIT keeps.** RyuJIT compiled `x += cond ? step : 0` to a
  branch. `x += step * (int)cond` made the splitter search branch-free, and
  sample-sort classification used 3.3x less CPU.
- Freeing the 130 MB of pools takes about 4 ms. A pool thread now does it
  after the result is returned.

## Harder and more realistic inputs

The first seven workloads are mostly easy cases. Five of the seven below
are built to look like real inputs. The other two are the worst cases from
Shewchuk's paper (`reference/doc/triangle.pdf`). All are in both benches with
the same generators, and every C# checksum matches C.

| workload | switches | kind | what it is |
|---|---|---|---|
| delaunay_dups_1m | `zQ` | realistic | 1M uniform points plus 10,000 repeated ones, as repeated returns in scan data |
| delaunay_clustered_1m | `zQ` | realistic | 64 clusters whose spread varies 20x, plus 10% background: uneven density |
| delaunay_circle_1m | `zQ` | worst case | 1M points on a circle: all on the hull, nearly cocircular |
| delaunay_tilted_1000 | `zQ` | worst case | 1000 x 1000 grid rotated 0.1 rad: nearly cocircular, non-integer |
| cdt_breaklines_1m | `pczQ` | realistic | terrain: 1M points and 100 polylines of 40 segments (breaklines), each crossing dozens of triangles |
| quality_coastline | `pq30zQ` | realistic | fractal coastline of 65,536 vertices around 8 fractal islands (holes); narrow inlets give input angles down to 8 degrees; no area limit, so the mesh grades from the coast outward |
| quality_part | `pq30azQ` | realistic | FEM part: plate with fillets, a 5-degree notch, a 5-degree knife-edge tab, 4 bolt holes, a bore and a slot; a ring around the bore bounds a region with a 10x smaller area limit |

Best ms. C# at 1, 8 and 20 threads per mesh in `MeshingMode.MatchTriangle`,
and at 20 threads in `MeshingMode.Fast` ("fast"):

| workload | C | C# 1 | C# 8 | C# 20 | C# 20 fast | C# 20 vs C |
|---|---:|---:|---:|---:|---:|---|
| delaunay_dups_1m | 568.1 | 296.7 | 70.2 | 63.7 | 42.5 | 8.9x (fast 13.4x) |
| delaunay_clustered_1m | 569.4 | 300.2 | 53.4 | 40.7 | 42.3 | 14.0x |
| delaunay_circle_1m | 551.2 | 345.3 | 100.9 | 78.1 | 79.8 | 7.1x |
| delaunay_tilted_1000 | 444.8 | 302.9 | 56.1 | 41.6 | 41.3 | 10.7x |
| cdt_breaklines_1m | 661.0 | 347.9 | 163.9 | 155.7 | 81.0 | 4.2x (fast 8.2x) |
| quality_coastline | 727.9 | 398.1 | 373.1 | 338.0 | 335.7 | 2.2x |
| quality_part | 166.1 | 129.4 | 121.1 | 108.3 | 113.1 | 1.5x |

- **Uneven density costs nothing.** Clustered points run as fast as uniform
  ones. The sample sort and the median splits balance by count, not by area.
- **Duplicates.** Before this change, one duplicate sent the whole ordering
  down the sequential path: 140 ms. Duplicates are now removed in parallel,
  which takes 64 ms with exact output. The rest of the time is spent waiting
  for the replay's sort, which runs on one thread and starts only once
  duplicates are found. Fast mode skips the replay: 42.5 ms.
- **The circle is the worst case left.** Every point is on the hull, so each
  merge walks the whole boundary of both halves. The top merges dominate,
  and they cannot be split.
- **Constraint-heavy input waits for the replay.** For exact output,
  segment insertion needs the random seed from the replayed sort and median
  splits, about 115 ms of work on one thread at 1M points. Fast mode skips it
  and halves the time, with identical output here.
- **Quality meshing is the bottleneck in real FEM work.** Here the input is
  a few thousand vertices and refinement creates almost all of the mesh.
  Triangle's refinement runs on one thread, so threads add only 10–15%. The
  C# lead over C comes from the single-thread work (2.2x and 1.5x).
  `MeshingMode.ParallelRefinement` (below) takes `quality_part` to 31 ms.

## Meshing modes

`TriangulateOptions.Mode` chooses what the output must match:

- **`MatchTriangle`** (default): byte-identical to C Triangle, with any
  number of threads.
- **`Fast`**: the same output for any number of threads, but not
  necessarily C Triangle's. It skips the work done only to reproduce
  Triangle's internal random choices:
  - a duplicate vertex keeps its lowest input index;
  - the random seed used by point location restarts after ordering instead
    of coming from the replayed sort.
- **`ParallelRefinement`**: `Fast`, plus quality refinement on many threads
  when there is an area limit (below). The mesh is a different, equally
  valid one, the same for any number of threads.

`TriangleBench fastcheck [filter] [threads]` runs every mode on every
workload and checks each mesh:

- every triangle is counterclockwise;
- every edge is in one or two triangles, in opposite directions;
- every edge that is not a segment is locally Delaunay (robust predicates);
- the smallest angle, and the triangles under the `q` angle;
- the largest area / area limit, by region where the limits are regional;
- the total area;
- the output with 1 thread equals the output with n threads.

`Fast` gives the same figures as `MatchTriangle` on all 14 workloads. The
output bytes are identical too, except for:

- `delaunay_dups_1m`, where a different copy of each duplicate is kept;
- `quality_coastline`, whose figures match exactly (8.026 degrees smallest
  angle, 14,757 triangles under 30 degrees, near the narrow inlets) but
  whose triangle order differs.

`Fast` gains time only where the replay was on the critical path:

| workload | C# 20 exact | C# 20 fast |
|---|---:|---:|
| delaunay_dups_1m | 63.7 | 42.5 |
| cdt_breaklines_1m | 155.7 | 81.0 |
| cdt_polygon_200k | 22.8 | 19.2 |

Elsewhere the two are within noise.

### Parallel quality refinement

Ruppert refinement inserts one vertex at a time into one mesh, and each
insertion changes the mesh around it. `ParallelRefinement` splits the domain
into regions that are refined at the same time, in the same mesh
(`src/TriangleCs/ParallelRefine.cs`):

1. **Coarse pass.** Ordinary refinement with every area limit multiplied by
   a power of two (256 here). This gives about 75 triangles per region and
   takes 2–4 ms.
2. **Cuts.** Recursive coordinate bisection splits the coarse triangles into
   regions of equal expected size (area / area limit), about 30,000 final
   triangles each. The edges between regions become locked subsegments. They
   are split in advance into pieces 1.2 x sqrt(area limit) long, about the
   side of a triangle at the limit, so the triangles along a cut can meet
   the limit without splitting it.
3. **Workers.** Each region is refined by its own worker, with its own pools
   and queues. Nothing a worker does crosses a locked subsegment:
   - point location stops at subsegments;
   - flips stop at subsegments;
   - `testtriangle`'s walks around a vertex stop at subsegments;
   - encroachment ignores locked subsegments.

   While the workers run, the triangles on either side of a cut are detached
   (their neighbor across it is the dummy triangle). Otherwise `bond()` would
   write into the other region's triangles while that worker reuses or flips
   them. Each side of a locked subsegment keeps its own slot current, and the
   regions are rejoined from those slots afterward.
4. **Cleanup.** The workers' pools are spliced into the mesh's. The locks
   are removed (input segments on a cut get their markers back). Lawson
   flips restore the Delaunay property across the old cuts (0–31 flips
   here). Ordinary refinement then fixes the few triangles near the cuts
   that stayed bad because their circumcenters lay across a lock (10–70
   triangles), with the bad-triangle scan on all threads.

The region count follows the expected mesh size, not the thread count, so
the output is the same on any machine. Best ms, all in one session (this
machine ran about 5% slower than for the tables above):

| workload | C | exact 1 | exact 20 | parallel 1 | parallel 8 | parallel 20 | vs C | vs exact 20 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| quality_square_1m | 1114.0 | 746.9 | 745.1 | 332.6 | 86.0 | 67.7 | 16.4x | 11.0x |
| quality_annulus | 145.9 | 127.8 | 122.3 | 117.9 | 38.8 | 33.5 | 4.4x | 3.7x |
| quality_part | 175.9 | 147.3 | 141.9 | 142.2 | 40.4 | 30.9 | 5.7x | 4.6x |

The meshes are as good as Triangle's:

| workload | triangles (exact) | triangles (parallel) | smallest angle (exact / parallel) | largest area / limit |
|---|---:|---:|---|---:|
| quality_square_1m | 1,584,879 | 1,584,237 | 30.000 / 30.001 | 1.0000 |
| quality_annulus | 488,314 | 486,686 | 33.001 / 33.000 | 1.0000 |
| quality_part | 576,799 | 576,005 | 4.962 / 4.962 (input angle) | 1.0000 |

Both modes produce no inverted triangles, no bad edges and no non-Delaunay
edges. `quality_part` has the same 6 triangles under 30 degrees in both, at
the 5-degree input corners.

- **One thread is faster too** on the square (333 vs 747 ms). Each worker
  refines a compact region whose triangles and pools stay in cache. On the
  others, where most of the time is spent near the boundary, it breaks even.
- **Where the 68 ms go** (square, 20 threads):

  | stage | ms |
  |---|---:|
  | Coarse pass | 3 |
  | Cuts | 6 |
  | Workers | 26 |
  | Merge and unlock | 5 |
  | Cleanup | 5 |
  | Triangulating the input, transfer and output | the rest |

- **Tuning** (`REFINE_REGION`, `REFINE_COARSE` and `REFINE_CUT` override
  the defaults):
  - Regions of 15,000–80,000 triangles are within 20% of each other.
  - A denser coarse pass costs more than it saves.
  - Cut pieces shorter than 1.0 or longer than 1.5 x sqrt(limit) add
    triangles along the cuts.
- **When it falls back to sequential refinement:**
  - no area limit (`quality_coastline`), because the final size, and so the
    region count and cut spacing, is unknown until refinement ends;
  - fewer than 100,000 expected triangles;
  - a Steiner point limit (`-S`).

## .NET 11

The same code retargeted to `net11.0` (SDK 11.0.100, runtime 11.0.0) passes
every check with identical checksums. Its speed is within ±5% of .NET 10 on
every workload at 1, 8 and 20 threads, which is inside run-to-run noise:
there is no consistent gain or loss.

## What made the difference

1. **A faithful unsafe port.** The mesh lives in unmanaged pools, triangle
   handles are pointer-tagged, and small helpers are forced inline. Structs
   pass by value instead of `ref`, which keeps them in registers. `Math.Abs`
   replaces branches. RyuJIT does not contract FMA, so results are
   bit-identical to `/fp:strict` C.
2. **Sorting (vertexsort, vertexmedian, alternateaxes).**
   - Keys are stored as separate x, y and index arrays.
   - The partition is a branch-free AVX2 block partition that reproduces
     every swap of Hoare's loop exactly. The random pivot sequence, and so the
     whole mesh, stays identical.
   - Sorting plus the alternate-axes step is about 3x faster at 1M points.
3. **TransferNodes** reads coordinates sequentially from the sorted keys
   instead of gathering them from the input. This saves about 3% on 1M
   Delaunay.
4. **Bad-triangle queues.**
   - triangle.c links one pool record per bad triangle. By the time a record
     is dequeued it is long out of cache, and the loop stalled on it about
     28% of the time.
   - The port keeps each priority level's FIFO by value in recycled 256-entry
     chunks, with the same dequeue order.
   - Prefetching the triangle 24 entries ahead hides the cache miss on the
     many stale entries.
   - Together these cut quality_square_1m from about 1000 to 650 ms.

Tried and dropped:

- A scalar partition for small arrays: SIMD wins at every size.
- Prefetching 2 entries ahead, or a stale entry's second cache line: no gain.
- Prefetching the neighbours of queued triangles: 5% slower.
- Server GC and `GCRetainVM`: no gain.

## Where the time goes now

- **1M Delaunay:**
  - MergeHulls takes about 37%. It is bound by unpredictable branches on the
    in-circle decisions.
  - The sort partition takes about 28%. Byte-identical output requires
    simulating Hoare's loop exactly.
- **Quality:** InsertVertex, TestTriangle and SplitTriangle dominate. They
  are bound by cache misses as they walk the mesh, and C has the same misses.

## Reproduce

```powershell
cd F:\Triangle\triangle\bench
.\c\build.ps1
dotnet build -c Release cs\TriangleBench
.\c\bench.exe all 5 8
.\cs\TriangleBench\bin\Release\net10.0\TriangleBench.exe bench all 5 8
```

Arguments are `<filter> <reps> <threads>`. Set `MESH_THREADS=8` to split
each triangulation across 8 threads, and `MESH_MODE=fast` or
`MESH_MODE=parallel` to choose `MeshingMode.Fast` or
`MeshingMode.ParallelRefinement`. `TriangleBench equiv` checks that threaded
meshes match the single-threaded ones. `TriangleBench fastcheck [filter]
[threads]` checks every mode's mesh (validity, smallest angle, area limits,
thread independence) and times it. `TriangleBench ab <filter>`
compares `Mesh.Experiment` off and on in the same process. `prof <workload>`
and `cprof <workload>` sample the C# and the C library.
