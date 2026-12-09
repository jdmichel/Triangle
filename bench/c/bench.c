/*****************************************************************************/
/*                                                                           */
/*  bench.c                                                                  */
/*                                                                           */
/*  Benchmark for the C reference triangulate().  Each workload builds its  */
/*  input from a deterministic generator (splitmix64), so the C# port can   */
/*  rebuild exactly the same input.  For each workload it prints the best   */
/*  and median wall time over the repetitions and a 64-bit FNV-1a checksum  */
/*  of the output mesh, which the C# benchmark must reproduce.              */
/*                                                                           */
/*  Usage:  bench [filter] [reps] [threads]                                 */
/*    filter   run only workloads whose name contains this text ("all")     */
/*    reps     repetitions per workload (default 5)                         */
/*    threads  if > 1, also run `threads' triangulations at once and report */
/*             the throughput, as several threads may call triangulate()    */
/*                                                                           */
/*****************************************************************************/

#define REAL double
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <windows.h>
#include <process.h>
#include "triangle.h"

/* ------------------------------------------------------------------------ */
/* Deterministic input generation (mirrored in the C# benchmark).           */

static uint64_t rngstate;

static uint64_t splitmix64(void)
{
  uint64_t z = (rngstate += 0x9E3779B97F4A7C15ull);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}

static double rnd(void)       /* uniform in [0, 1) with 53 random bits */
{
  return (double) (splitmix64() >> 11) * (1.0 / 9007199254740992.0);
}

typedef struct {
  double *points;  int npoints;
  int *segments;   int *segmarkers;  int nsegments;
  double *holes;   int nholes;
  double *regions; int nregions;
} input;

static void input_free(input *in)
{
  free(in->points); free(in->segments); free(in->segmarkers); free(in->holes);
  free(in->regions);
  memset(in, 0, sizeof(*in));
}

#define PI 3.14159265358979323846

/* N uniform random points in the unit square. */
static void build_uniform(input *in, int n)
{
  int i;
  rngstate = 12345;
  memset(in, 0, sizeof(*in));
  in->npoints = n;
  in->points = (double *) malloc(sizeof(double) * 2 * n);
  for (i = 0; i < 2 * n; i++) in->points[i] = rnd();
}

/* A k x k integer grid: many cocircular points, which exercises the exact  */
/* (slow) paths of the predicates.                                           */
static void build_grid(input *in, int k)
{
  int i, j, p = 0;
  memset(in, 0, sizeof(*in));
  in->npoints = k * k;
  in->points = (double *) malloc(sizeof(double) * 2 * k * k);
  for (i = 0; i < k; i++) {
    for (j = 0; j < k; j++) {
      in->points[p++] = (double) j;
      in->points[p++] = (double) i;
    }
  }
}

/* A closed wavy polygon of m vertices, r = 1 + 0.25 sin(7t), as segments,   */
/* with n random points scattered inside r < 0.7.                            */
static void build_polygon(input *in, int m, int n)
{
  int i, p = 0;
  rngstate = 777;
  memset(in, 0, sizeof(*in));
  in->npoints = m + n;
  in->points = (double *) malloc(sizeof(double) * 2 * (m + n));
  for (i = 0; i < m; i++) {
    double t = 2.0 * PI * i / m;
    double r = 1.0 + 0.25 * sin(7.0 * t);
    in->points[p++] = r * cos(t);
    in->points[p++] = r * sin(t);
  }
  for (i = 0; i < n; i++) {
    double t = 2.0 * PI * rnd();
    double r = 0.7 * sqrt(rnd());
    in->points[p++] = r * cos(t);
    in->points[p++] = r * sin(t);
  }
  in->nsegments = m;
  in->segments = (int *) malloc(sizeof(int) * 2 * m);
  in->segmarkers = (int *) malloc(sizeof(int) * m);
  for (i = 0; i < m; i++) {
    in->segments[2 * i] = i;
    in->segments[2 * i + 1] = (i + 1) % m;
    in->segmarkers[i] = 1;
  }
}

/* The unit square as a PSLG. */
static void build_square(input *in)
{
  static const double pts[8] = { 0,0, 1,0, 1,1, 0,1 };
  int i;
  memset(in, 0, sizeof(*in));
  in->npoints = 4;
  in->points = (double *) malloc(sizeof(pts));
  memcpy(in->points, pts, sizeof(pts));
  in->nsegments = 4;
  in->segments = (int *) malloc(sizeof(int) * 8);
  in->segmarkers = (int *) malloc(sizeof(int) * 4);
  for (i = 0; i < 4; i++) {
    in->segments[2 * i] = i;
    in->segments[2 * i + 1] = (i + 1) % 4;
    in->segmarkers[i] = 1;
  }
}

/* An annulus: outer circle of `mo' vertices (r = 1), inner circle of `mi'   */
/* vertices (r = 0.3), with a hole in the middle.                            */
static void build_annulus(input *in, int mo, int mi)
{
  int i, p = 0, s = 0;
  memset(in, 0, sizeof(*in));
  in->npoints = mo + mi;
  in->points = (double *) malloc(sizeof(double) * 2 * (mo + mi));
  for (i = 0; i < mo; i++) {
    double t = 2.0 * PI * i / mo;
    in->points[p++] = cos(t);
    in->points[p++] = sin(t);
  }
  for (i = 0; i < mi; i++) {
    double t = 2.0 * PI * i / mi;
    in->points[p++] = 0.3 * cos(t);
    in->points[p++] = 0.3 * sin(t);
  }
  in->nsegments = mo + mi;
  in->segments = (int *) malloc(sizeof(int) * 2 * (mo + mi));
  in->segmarkers = (int *) malloc(sizeof(int) * (mo + mi));
  for (i = 0; i < mo; i++) {
    in->segments[s++] = i;
    in->segments[s++] = (i + 1) % mo;
    in->segmarkers[i] = 1;
  }
  for (i = 0; i < mi; i++) {
    in->segments[s++] = mo + i;
    in->segments[s++] = mo + (i + 1) % mi;
    in->segmarkers[mo + i] = 2;
  }
  in->nholes = 1;
  in->holes = (double *) malloc(sizeof(double) * 2);
  in->holes[0] = 0.0;
  in->holes[1] = 0.0;
}

/* ------------------------------------------------------------------------ */
/* Harder and more realistic inputs.                                        */

/* N uniform random points (the same as build_uniform), then `d' copies of  */
/* randomly chosen ones, as repeated returns in scan data give.              */
static void build_dups(input *in, int n, int d)
{
  int i;
  rngstate = 12345;
  memset(in, 0, sizeof(*in));
  in->npoints = n + d;
  in->points = (double *) malloc(sizeof(double) * 2 * (n + d));
  for (i = 0; i < 2 * n; i++) in->points[i] = rnd();
  for (i = 0; i < d; i++) {
    int s = (int) (rnd() * n);
    in->points[2 * (n + i)] = in->points[2 * s];
    in->points[2 * (n + i) + 1] = in->points[2 * s + 1];
  }
}

/* Approximately normal: the sum of four uniforms, scaled to unit variance.  */
static double gauss(void)
{
  double s = rnd();
  s += rnd();
  s += rnd();
  s += rnd();
  return (s - 2.0) * 1.7320508075688772;
}

/* N points in `nc' clusters of very different spread (sigma 0.001-0.021),  */
/* plus 10% uniform background: scattered data of uneven density.            */
static void build_clustered(input *in, int n, int nc)
{
  double *c = (double *) malloc(sizeof(double) * 3 * nc);
  int i;
  rngstate = 4243;
  memset(in, 0, sizeof(*in));
  for (i = 0; i < nc; i++) {
    c[3 * i] = rnd();
    c[3 * i + 1] = rnd();
    c[3 * i + 2] = 0.001 + 0.02 * rnd();
  }
  in->npoints = n;
  in->points = (double *) malloc(sizeof(double) * 2 * n);
  for (i = 0; i < n; i++) {
    if (rnd() < 0.1) {
      in->points[2 * i] = rnd();
      in->points[2 * i + 1] = rnd();
    } else {
      int k = (int) (rnd() * nc);
      in->points[2 * i] = c[3 * k] + c[3 * k + 2] * gauss();
      in->points[2 * i + 1] = c[3 * k + 1] + c[3 * k + 2] * gauss();
    }
  }
  free(c);
}

/* N points on the unit circle (the paper's "boundary of circle"): all on   */
/* the convex hull and nearly cocircular.                                    */
static void build_circle(input *in, int n)
{
  int i;
  rngstate = 777;
  memset(in, 0, sizeof(*in));
  in->npoints = n;
  in->points = (double *) malloc(sizeof(double) * 2 * n);
  for (i = 0; i < n; i++) {
    double t = 2.0 * PI * rnd();
    in->points[2 * i] = cos(t);
    in->points[2 * i + 1] = sin(t);
  }
}

/* A k x k grid rotated by 0.1 radians (the paper's "tilted grid"): nearly  */
/* cocircular quadruples whose coordinates are no longer integers.           */
static void build_tilted(input *in, int k)
{
  double c = cos(0.1), s = sin(0.1);
  int i, j, p = 0;
  memset(in, 0, sizeof(*in));
  in->npoints = k * k;
  in->points = (double *) malloc(sizeof(double) * 2 * k * k);
  for (i = 0; i < k; i++) {
    for (j = 0; j < k; j++) {
      in->points[p++] = c * j - s * i;
      in->points[p++] = s * j + c * i;
    }
  }
}

/* Terrain-style constrained triangulation: N scattered points and `lines'  */
/* wavy polylines of 40 segments across the unit square (breaklines), each  */
/* segment crossing dozens of triangles.                                     */
static void build_breaklines(input *in, int n, int lines)
{
  const int v = 41;
  int i, l, j, p, s = 0;
  rngstate = 2024;
  memset(in, 0, sizeof(*in));
  in->npoints = n + lines * v;
  in->points = (double *) malloc(sizeof(double) * 2 * in->npoints);
  for (i = 0; i < 2 * n; i++) in->points[i] = rnd();
  p = 2 * n;
  for (l = 0; l < lines; l++) {
    double y0 = (l + 0.5) / lines;
    double phase = rnd();
    for (j = 0; j < v; j++) {
      double x = (double) j / (v - 1);
      in->points[p++] = x;
      in->points[p++] = y0 + 0.3 / lines * sin(2.0 * PI * (3.0 * x + phase));
    }
  }
  in->nsegments = lines * (v - 1);
  in->segments = (int *) malloc(sizeof(int) * 2 * in->nsegments);
  in->segmarkers = (int *) malloc(sizeof(int) * in->nsegments);
  for (l = 0; l < lines; l++) {
    for (j = 0; j < v - 1; j++) {
      in->segments[2 * s] = n + l * v + j;
      in->segments[2 * s + 1] = n + l * v + j + 1;
      in->segmarkers[s++] = 1;
    }
  }
}

/* Periodic midpoint displacement of r[0..m) (m a power of two) from r[0]:   */
/* a rough curve, the displacement shrinking by `rough' per level.           */
static void displace(double *r, int m, double amp, double rough)
{
  int step, i;
  for (step = m; step > 1; step >>= 1) {
    int half = step >> 1;
    for (i = half; i < m; i += step) {
      r[i] = 0.5 * (r[i - half] + r[(i + half) & (m - 1)]) +
             amp * (2.0 * rnd() - 1.0);
    }
    amp *= rough;
  }
}

/* A fractal coastline of 2^lg vertices (radius 0.5-1.5, star-shaped so it  */
/* cannot cross itself) around `islands' fractal islands of 2^(lg-5)        */
/* vertices, which are holes.  Rough enough for narrow spikes and inlets    */
/* (small input angles).  Meshed with only a minimum angle, so the          */
/* triangles grade from the rough boundary out to the open water.           */
static void build_coastline(input *in, int lg, int islands)
{
  int m = 1 << lg, mi = 1 << (lg - 5), i, k, p = 0, s = 0;
  double *r = (double *) malloc(sizeof(double) * (m > mi ? m : mi));
  rngstate = 31337;
  memset(in, 0, sizeof(*in));
  in->npoints = m + islands * mi;
  in->points = (double *) malloc(sizeof(double) * 2 * in->npoints);
  in->nsegments = in->npoints;
  in->segments = (int *) malloc(sizeof(int) * 2 * in->nsegments);
  in->segmarkers = (int *) malloc(sizeof(int) * in->nsegments);
  in->nholes = islands;
  in->holes = (double *) malloc(sizeof(double) * 2 * islands);
  r[0] = 1.0;
  displace(r, m, 0.15, 0.7);
  for (i = 0; i < m; i++) {
    double t = 2.0 * PI * i / m;
    in->points[p++] = r[i] * cos(t);
    in->points[p++] = r[i] * sin(t);
    in->segments[2 * s] = i;
    in->segments[2 * s + 1] = (i + 1) % m;
    in->segmarkers[s++] = 1;
  }
  for (k = 0; k < islands; k++) {
    double a = 2.0 * PI * k / islands;
    double cx = 0.2 * cos(a), cy = 0.2 * sin(a);
    int base = m + k * mi;
    r[0] = 0.04;
    displace(r, mi, 0.008, 0.7);
    for (i = 0; i < mi; i++) {
      double t = 2.0 * PI * i / mi;
      in->points[p++] = cx + r[i] * cos(t);
      in->points[p++] = cy + r[i] * sin(t);
      in->segments[2 * s] = base + i;
      in->segments[2 * s + 1] = base + (i + 1) % mi;
      in->segmarkers[s++] = 2;
    }
    in->holes[2 * k] = cx;
    in->holes[2 * k + 1] = cy;
  }
  free(r);
}

static void addpoint(input *in, double x, double y)
{
  in->points[2 * in->npoints] = x;
  in->points[2 * in->npoints + 1] = y;
  in->npoints++;
}

/* Segments around the points added since `first', closing the loop. */
static void closeloop(input *in, int first, int mark)
{
  int i;
  for (i = first; i < in->npoints; i++) {
    in->segments[2 * in->nsegments] = i;
    in->segments[2 * in->nsegments + 1] = i + 1 < in->npoints ? i + 1 : first;
    in->segmarkers[in->nsegments++] = mark;
  }
}

/* k + 1 points on an arc from angle a0 to a1. */
static void addarc(input *in, double cx, double cy, double rad,
                   double a0, double a1, int k)
{
  int i;
  for (i = 0; i <= k; i++) {
    double t = a0 + (a1 - a0) * i / k;
    addpoint(in, cx + rad * cos(t), cy + rad * sin(t));
  }
}

static void addcircle(input *in, double cx, double cy, double rad, int k,
                      int mark)
{
  int i, first = in->npoints;
  for (i = 0; i < k; i++) {
    double t = 2.0 * PI * i / k;
    addpoint(in, cx + rad * cos(t), cy + rad * sin(t));
  }
  closeloop(in, first, mark);
}

static void addhole(input *in, double x, double y)
{
  in->holes[2 * in->nholes] = x;
  in->holes[2 * in->nholes + 1] = y;
  in->nholes++;
}

/* A machined plate, 4 x 2 with filleted corners, a 5-degree notch in the   */
/* top edge and a 5-degree knife-edge tab below (a small input angle that   */
/* no refinement can remove), four bolt holes, a large bore and a slot.  A  */
/* ring of segments around the bore bounds a region meshed ten times finer  */
/* (as for a stress concentration); the rest gets a coarser area limit.     */
static void build_part(input *in, double finearea, double coarsearea)
{
  const double r = 0.2, h = 0.5 * PI;
  double w = 0.8 * sin(2.5 * PI / 180.0) / cos(2.5 * PI / 180.0);
  int first;
  memset(in, 0, sizeof(*in));
  in->points = (double *) malloc(sizeof(double) * 2 * 1024);
  in->segments = (int *) malloc(sizeof(int) * 2 * 1024);
  in->segmarkers = (int *) malloc(sizeof(int) * 1024);
  in->holes = (double *) malloc(sizeof(double) * 2 * 8);
  in->regions = (double *) malloc(sizeof(double) * 4 * 2);
  addarc(in, 4.0 - r, r, r, -h, 0.0, 16);
  addarc(in, 4.0 - r, 2.0 - r, r, 0.0, h, 16);
  addpoint(in, 2.0 + w, 2.0);
  addpoint(in, 2.0, 1.2);
  addpoint(in, 2.0 - w, 2.0);
  addarc(in, r, 2.0 - r, r, h, 2.0 * h, 16);
  addarc(in, r, r, r, 2.0 * h, 3.0 * h, 16);
  addpoint(in, 2.0 - w, 0.0);
  addpoint(in, 2.0, -0.8);
  addpoint(in, 2.0 + w, 0.0);
  closeloop(in, 0, 1);
  addcircle(in, 0.5, 0.5, 0.15, 64, 2);   addhole(in, 0.5, 0.5);
  addcircle(in, 0.5, 1.5, 0.15, 64, 2);   addhole(in, 0.5, 1.5);
  addcircle(in, 3.5, 0.5, 0.15, 64, 2);   addhole(in, 3.5, 0.5);
  addcircle(in, 3.5, 1.5, 0.15, 64, 2);   addhole(in, 3.5, 1.5);
  addcircle(in, 1.2, 1.0, 0.4, 128, 3);   addhole(in, 1.2, 1.0);
  first = in->npoints;
  addarc(in, 3.3, 1.0, 0.1, -h, h, 32);
  addarc(in, 2.7, 1.0, 0.1, h, 3.0 * h, 32);
  closeloop(in, first, 4);
  addhole(in, 3.0, 1.0);
  addcircle(in, 1.2, 1.0, 0.65, 128, 5);
  in->nregions = 2;
  in->regions[0] = 1.72;  in->regions[1] = 1.0;
  in->regions[2] = 1.0;   in->regions[3] = finearea;
  in->regions[4] = 2.5;   in->regions[5] = 0.3;
  in->regions[6] = 2.0;   in->regions[7] = coarsearea;
}

/* ------------------------------------------------------------------------ */
/* Workloads.                                                               */

typedef struct {
  const char *name;
  const char *switches;
  int kind, a, b;
} workload;

enum { UNIFORM, GRID, POLYGON, SQUARE, ANNULUS, DUPS, CLUSTERED, CIRCLE,
       TILTED, BREAKLINES, COASTLINE, PART };

static const workload workloads[] = {
  { "delaunay_uniform_100k", "zQ",                UNIFORM, 100000, 0 },
  { "delaunay_uniform_1m",   "zQ",                UNIFORM, 1000000, 0 },
  { "delaunay_grid_500",     "zQ",                GRID,    500, 0 },
  { "cdt_polygon_200k",      "pzQ",               POLYGON, 20000, 200000 },
  { "quality_square_1m",     "pq30a0.000001zQ",   SQUARE,  0, 0 },
  { "quality_annulus",       "pq33a0.00001zQ",    ANNULUS, 2000, 600 },
  { "full_output_uniform",   "zenQ",              UNIFORM, 200000, 0 },
  { "delaunay_dups_1m",      "zQ",                DUPS,    1000000, 10000 },
  { "delaunay_clustered_1m", "zQ",                CLUSTERED, 1000000, 64 },
  { "delaunay_circle_1m",    "zQ",                CIRCLE,  1000000, 0 },
  { "delaunay_tilted_1000",  "zQ",                TILTED,  1000, 0 },
  { "cdt_breaklines_1m",     "pczQ",              BREAKLINES, 1000000, 100 },
  { "quality_coastline",     "pq30zQ",            COASTLINE, 16, 8 },
  { "quality_part",          "pq30azQ",           PART,    0, 0 },
};
static const int nworkloads = (int) (sizeof(workloads) / sizeof(workloads[0]));

static void build(const workload *w, input *in)
{
  switch (w->kind) {
  case UNIFORM: build_uniform(in, w->a); break;
  case GRID:    build_grid(in, w->a); break;
  case POLYGON: build_polygon(in, w->a, w->b); break;
  case SQUARE:  build_square(in); break;
  case ANNULUS: build_annulus(in, w->a, w->b); break;
  case DUPS:      build_dups(in, w->a, w->b); break;
  case CLUSTERED: build_clustered(in, w->a, w->b); break;
  case CIRCLE:    build_circle(in, w->a); break;
  case TILTED:    build_tilted(in, w->a); break;
  case BREAKLINES: build_breaklines(in, w->a, w->b); break;
  case COASTLINE: build_coastline(in, w->a, w->b); break;
  case PART:      build_part(in, 4e-6, 4e-5); break;
  }
}

/* ------------------------------------------------------------------------ */
/* Running and checking.                                                    */

static uint64_t fnv(uint64_t h, const void *data, size_t len)
{
  const unsigned char *p = (const unsigned char *) data;
  size_t i;
  for (i = 0; i < len; i++) {
    h ^= p[i];
    h *= 0x100000001B3ull;
  }
  return h;
}

static uint64_t checksum(struct triangulateio *o)
{
  uint64_t h = 0xCBF29CE484222325ull;
  h = fnv(h, &o->numberofpoints, sizeof(int));
  h = fnv(h, &o->numberoftriangles, sizeof(int));
  h = fnv(h, &o->numberofsegments, sizeof(int));
  h = fnv(h, &o->numberofedges, sizeof(int));
  if (o->pointlist)
    h = fnv(h, o->pointlist, sizeof(double) * 2 * o->numberofpoints);
  if (o->pointmarkerlist)
    h = fnv(h, o->pointmarkerlist, sizeof(int) * o->numberofpoints);
  if (o->trianglelist)
    h = fnv(h, o->trianglelist,
            sizeof(int) * o->numberofcorners * o->numberoftriangles);
  if (o->triangleattributelist)
    h = fnv(h, o->triangleattributelist,
            sizeof(double) * o->numberoftriangleattributes *
            o->numberoftriangles);
  if (o->neighborlist)
    h = fnv(h, o->neighborlist, sizeof(int) * 3 * o->numberoftriangles);
  if (o->segmentlist)
    h = fnv(h, o->segmentlist, sizeof(int) * 2 * o->numberofsegments);
  if (o->segmentmarkerlist)
    h = fnv(h, o->segmentmarkerlist, sizeof(int) * o->numberofsegments);
  if (o->edgelist)
    h = fnv(h, o->edgelist, sizeof(int) * 2 * o->numberofedges);
  if (o->edgemarkerlist)
    h = fnv(h, o->edgemarkerlist, sizeof(int) * o->numberofedges);
  return h;
}

static void free_output(struct triangulateio *o)
{
  trifree(o->pointlist);         trifree(o->pointattributelist);
  trifree(o->pointmarkerlist);   trifree(o->trianglelist);
  trifree(o->triangleattributelist);
  trifree(o->neighborlist);      trifree(o->segmentlist);
  trifree(o->segmentmarkerlist); trifree(o->edgelist);
  trifree(o->edgemarkerlist);
}

/* Run one triangulation; returns seconds, and the checksum and triangle    */
/* count through the pointers.                                               */
static double run_once(const workload *w, const input *src,
                       uint64_t *sum, int *ntri)
{
  struct triangulateio in, out;
  char sw[64];
  LARGE_INTEGER t0, t1, f;
  int status;

  memset(&in, 0, sizeof(in));
  memset(&out, 0, sizeof(out));
  in.pointlist = src->points;
  in.numberofpoints = src->npoints;
  in.segmentlist = src->segments;
  in.segmentmarkerlist = src->segmarkers;
  in.numberofsegments = src->nsegments;
  in.holelist = src->holes;
  in.numberofholes = src->nholes;
  in.regionlist = src->regions;
  in.numberofregions = src->nregions;
  strncpy(sw, getenv("BENCH_SWITCHES") ? getenv("BENCH_SWITCHES") : w->switches,
          sizeof(sw) - 1);
  sw[sizeof(sw) - 1] = '\0';

  QueryPerformanceFrequency(&f);
  QueryPerformanceCounter(&t0);
  status = triangulate(sw, &in, &out, NULL);
  QueryPerformanceCounter(&t1);
  if (status != TRIANGLE_OK) {
    fprintf(stderr, "%s: triangulate failed: %s\n", w->name,
            tristrerror(status));
    exit(1);
  }
  if (sum) *sum = checksum(&out);
  if (ntri) *ntri = out.numberoftriangles;
  free_output(&out);
  return (double) (t1.QuadPart - t0.QuadPart) / (double) f.QuadPart;
}

static int cmpdouble(const void *a, const void *b)
{
  double x = *(const double *) a, y = *(const double *) b;
  return (x > y) - (x < y);
}

typedef struct {
  const workload *w;
  const input *in;
  int runs;
} threadjob;

static unsigned __stdcall thread_main(void *arg)
{
  threadjob *job = (threadjob *) arg;
  int i;
  for (i = 0; i < job->runs; i++) {
    run_once(job->w, job->in, NULL, NULL);
  }
  return 0;
}

int main(int argc, char **argv)
{
  const char *filter = argc > 1 ? argv[1] : "all";
  int reps = argc > 2 ? atoi(argv[2]) : 5;
  int threads = argc > 3 ? atoi(argv[3]) : 1;
  int i, r;

  if (reps < 1) reps = 1;
  printf("%-24s %10s %10s %10s  %s\n", "workload", "tris", "best ms",
         "median ms", "checksum");
  for (i = 0; i < nworkloads; i++) {
    const workload *w = &workloads[i];
    input in;
    double *times;
    uint64_t sum = 0, sum2;
    int ntri = 0;

    if (strcmp(filter, "all") != 0 && strstr(w->name, filter) == NULL)
      continue;
    build(w, &in);
    run_once(w, &in, &sum, &ntri);                         /* warm-up */
    times = (double *) malloc(sizeof(double) * reps);
    for (r = 0; r < reps; r++) {
      times[r] = run_once(w, &in, &sum2, NULL);
      if (sum2 != sum) {
        fprintf(stderr, "%s: output changed between runs\n", w->name);
        return 1;
      }
    }
    qsort(times, reps, sizeof(double), cmpdouble);
    printf("%-24s %10d %10.2f %10.2f  %016llx\n", w->name, ntri,
           times[0] * 1000.0, times[reps / 2] * 1000.0,
           (unsigned long long) sum);
    fflush(stdout);

    if (threads > 1) {
      HANDLE *h = (HANDLE *) malloc(sizeof(HANDLE) * threads);
      threadjob job;
      LARGE_INTEGER t0, t1, f;
      double wall;
      int t;
      job.w = w; job.in = &in; job.runs = reps;
      QueryPerformanceFrequency(&f);
      QueryPerformanceCounter(&t0);
      for (t = 0; t < threads; t++)
        h[t] = (HANDLE) _beginthreadex(NULL, 0, thread_main, &job, 0, NULL);
      WaitForMultipleObjects(threads, h, TRUE, INFINITE);
      QueryPerformanceCounter(&t1);
      for (t = 0; t < threads; t++) CloseHandle(h[t]);
      free(h);
      wall = (double) (t1.QuadPart - t0.QuadPart) / (double) f.QuadPart;
      printf("  %d threads x %d runs: %.2f ms wall, %.2f ms per run, "
             "%.2fx throughput vs best single\n", threads, reps,
             wall * 1000.0, wall * 1000.0 / (threads * reps),
             times[0] * threads * reps / wall);
    }
    free(times);
    input_free(&in);
  }
  return 0;
}
