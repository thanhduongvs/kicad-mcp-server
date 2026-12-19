/*
 * grid_router - a multi-layer maze router with negotiated congestion (PathFinder).
 *
 * Every net is routed on a fine grid as if the others could be pushed aside.
 * Places wanted by several nets get dearer from pass to pass until each net
 * has found its own way. A refinement then reroutes net by net with conflicts
 * forbidden, and straightens the result.
 *
 * Usage: grid_router problem.txt result.txt seed seconds passes refine
 *
 * The problem (written by commands/grid_route.py), all lengths in mm:
 *
 *   x0 y0 grid W H layers classes nets shapes softs outlines viaDrill holeToHole
 *   per layer:    1 when tracks may use it, 0 for a plane
 *   per class:    half-width clearance
 *   per net:      id main-class neck-class via-class groups plane-layers-mask weight
 *                 weight below 1: the net minds the others less, so they make way
 *   per shape:    net(-1 none) group(-1 none) layer-mask radius clearance kind drill cx cy points x y ...
 *                 cx cy: its centre, where tracks end on a pad
 *                 kind: 0 pad, 1 pad that takes a via, 2 track or via, 3 keep-out,
 *                 4 board edge, 5 hole, 6 no vias here, 7 no tracks here
 *   per soft:     layer x0 y0 x1 y1 cost (10 is normal)
 *   per outline:  points x y ...
 *
 * The result has one block per net: "N id paths conflicts open", then per path
 * "T layer half-width points x y ..." and "V x y" lines.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef int16_t i16;
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;

#define MAXC 12
#define MAXL 32
#define BUCKETS (1 << 17)

typedef struct { int l, v, m; } Node;              /* layer, cell, class */
typedef struct { Node *p; int n; } Path;
typedef struct {
    int id, k, neck, via, ng;                      /* classes; number of pad groups */
    u32 plane;                                     /* layers where its zone is a plane */
    int **group, *size;
    Path *path;
    int np, cap, open;
    double w;
    u8 *dead;                                      /* groups walled in on every side */
} Net;
typedef struct {
    int net, group, kind, n;
    u32 layers;
    double r, cl, drill, cx, cy, *x, *y;
} Shape;

static int W, H, A, NL, NC, NN;
static double X0, Y0, G, VDRILL, H2H;
static double hw[MAXC], cl[MAXC];
static int open_layer[MAXL];
static Net *net;
static Shape *shape;
static int nshape;

static i16 *own[MAXC][MAXL];                       /* 0 free, id of one net, -1 blocked */
static i16 *vown[MAXC];
static u16 *occ[MAXC][MAXL];                       /* how many nets claim the cell */
static float *hist[MAXL];
static u8 *pen[MAXL];
static int *disc[MAXC][MAXC], ndisc[MAXC][MAXC];
static int is_via[MAXC];

static u32 *mark, mark_now;
typedef struct { u32 d, seen; int prev, m; } Reach; /* how the search got to a place */
static Reach *at;
static u32 now_seen;
static int *head, *next_, *item;
static u32 *key;
static int cap_, used_;
static u32 *lab_at, lab_now;
static int *lab;
static int *uf;
static u32 *near_at, near_now;                     /* too close to a via of this net */
static u32 *anchor, anchor_now;

static double P = 0.5, NECK = 2.5;
static int VIA = 260;
static int strict;                                 /* copper of other nets is a wall */

static void die(const char *why) { fprintf(stderr, "error: %s\n", why); exit(2); }
static void *get(size_t n, size_t s) { void *p = calloc(n ? n : 1, s); if (!p) die("out of memory"); return p; }

/* -- geometry ------------------------------------------------------------ */

static double seg_dist(double px, double py, double ax, double ay, double bx, double by)
{
    double dx = bx - ax, dy = by - ay, q = dx * dx + dy * dy;
    double t = q > 0 ? ((px - ax) * dx + (py - ay) * dy) / q : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    return hypot(px - ax - t * dx, py - ay - t * dy);
}

static int inside(double px, double py, const double *x, const double *y, int n)
{
    int in = 0;
    for (int i = 0, j = n - 1; i < n; j = i++)
        if ((y[i] > py) != (y[j] > py) && px < (x[j] - x[i]) * (py - y[i]) / (y[j] - y[i]) + x[i]) in = !in;
    return in;
}

/* distance from the copper of a shape; negative inside it */
static double shape_dist(const Shape *s, double px, double py)
{
    if (s->n == 1) return hypot(px - s->x[0], py - s->y[0]) - s->r;
    double d = 1e9;
    for (int i = s->n == 2 ? 1 : 0; i < s->n; i++) {
        int j = i ? i - 1 : s->n - 1;
        double e = seg_dist(px, py, s->x[j], s->y[j], s->x[i], s->y[i]);
        if (e < d) d = e;
    }
    if (s->n > 2 && inside(px, py, s->x, s->y, s->n)) d = -d;
    return d - s->r;
}

/* distance to the nearest corner of a shape (its centre when it is a disc) */
static double corner_dist(const Shape *s, double px, double py)
{
    double d = 1e9;
    for (int i = 0; i < s->n; i++) { double e = hypot(px - s->x[i], py - s->y[i]); if (e < d) d = e; }
    return d - s->r;
}

/*
 * A track is checked at the grid points on it. Between two of them it comes
 * closer to a point beside it than either one, by this much at worst.
 */
static double between(double r) { return sqrt(r * r + G * G / 2); }

static void box(const Shape *s, double m, int *i0, int *j0, int *i1, int *j1)
{
    double a = 1e9, b = 1e9, c = -1e9, d = -1e9;
    for (int i = 0; i < s->n; i++) {
        if (s->x[i] < a) a = s->x[i];
        if (s->y[i] < b) b = s->y[i];
        if (s->x[i] > c) c = s->x[i];
        if (s->y[i] > d) d = s->y[i];
    }
    m += s->r;
    *i0 = (int)floor((a - m - X0) / G); *j0 = (int)floor((b - m - Y0) / G);
    *i1 = (int)ceil((c + m - X0) / G);  *j1 = (int)ceil((d + m - Y0) / G);
    if (*i0 < 0) *i0 = 0;
    if (*j0 < 0) *j0 = 0;
    if (*i1 >= W) *i1 = W - 1;
    if (*j1 >= H) *j1 = H - 1;
}

static void claim(i16 *m, int u, int id) { m[u] = m[u] == 0 ? id : m[u] == id ? id : -1; }

static void stamp_shape(const Shape *s)
{
    for (int c = 0; c < NC; c++) {
        if (s->kind == 6 ? !is_via[c] : s->kind == 7 ? is_via[c] : 0) continue;
        double need = hw[c] + (s->kind >= 3 ? s->cl : s->cl > cl[c] ? s->cl : cl[c]) - 1e-6;
        double no_via = is_via[c] && s->drill > 0 ? s->drill / 2 + VDRILL / 2 + H2H - 1e-6 : -1;
        double corner = is_via[c] ? need : between(need + s->r) - s->r;
        int i0, j0, i1, j1;
        box(s, corner > no_via ? corner : no_via, &i0, &j0, &i1, &j1);
        for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++) {
                double px = X0 + i * G, py = Y0 + j * G, d = shape_dist(s, px, py);
                int u = j * W + i, id = s->net;
                if (d < need || (d < corner && corner_dist(s, px, py) < corner)) {
                    if (is_via[c]) claim(vown[c], u, id);
                    else for (int l = 0; l < NL; l++) if (s->layers >> l & 1) claim(own[c][l], u, id);
                }
                if (is_via[c]) {
                    /* no via half on a pad, and none on top of another drill */
                    if (s->kind == 0 && d < hw[c] + 0.02) vown[c][u] = -1;
                    if (s->kind == 1 && d < hw[c] + 0.02 && d > -hw[c]) vown[c][u] = -1;
                    if (no_via > 0 && hypot(px - s->x[0], py - s->y[0]) < no_via && s->kind != 0 && s->kind != 1)
                        vown[c][u] = -1;
                }
            }
    }
}

/* -- occupancy ------------------------------------------------------------ */

static void make_discs(void)
{
    for (int a = 0; a < NC; a++)
        for (int b = 0; b < NC; b++) {
            double r = hw[a] + hw[b] + (cl[a] > cl[b] ? cl[a] : cl[b]);
            if (is_via[a] && is_via[b] && VDRILL + H2H > r) r = VDRILL + H2H;
            if (!is_via[a] || !is_via[b]) r = between(r);
            r -= 1e-6;
            int R = (int)(r / G) + 1, n = 0;
            disc[a][b] = get(2L * (2 * R + 1) * (2 * R + 1), sizeof(int));
            for (int y = -R; y <= R; y++)
                for (int x = -R; x <= R; x++)
                    if (sqrt(x * x + y * y) * G < r) { disc[a][b][2 * n] = x; disc[a][b][2 * n + 1] = y; n++; }
            ndisc[a][b] = n;
        }
}

static int via_at(const Path *p, int j)
{
    return (j + 1 < p->n && p->p[j + 1].l != p->p[j].l) || (j > 0 && p->p[j - 1].l != p->p[j].l);
}

static void stamp_net(Net *n, int s)
{
    for (int c = 0; c < NC; c++)
        for (int l = 0; l < NL; l++) {
            mark_now++;
            u16 *o = occ[c][l];
            for (int i = 0; i < n->np; i++)
                for (int j = 0; j < n->path[i].n; j++) {
                    Node *q = &n->path[i].p[j];
                    int via = via_at(&n->path[i], j);
                    if (q->l != l && !via) continue;
                    int w = via ? n->via : q->m, x0 = q->v % W, y0 = q->v / W;
                    const int *d = disc[w][c];
                    for (int e = ndisc[w][c]; e--; d += 2) {
                        int x = x0 + d[0], y = y0 + d[1];
                        if (x < 0 || y < 0 || x >= W || y >= H) continue;
                        int u = y * W + x;
                        if (mark[u] != mark_now) { mark[u] = mark_now; o[u] += s; }
                    }
                }
        }
}

static void free_paths(Net *n) { for (int i = 0; i < n->np; i++) free(n->path[i].p); n->np = 0; }

static Path *new_path(Net *n)
{
    if (n->np == n->cap) {
        n->cap = n->cap ? 2 * n->cap : 16;
        n->path = realloc(n->path, n->cap * sizeof(Path));
        if (!n->path) die("out of memory");
    }
    return &n->path[n->np++];
}

static void copy_paths(Net *n, const Path *from, int count)
{
    for (int j = 0; j < count; j++) {
        Path *p = new_path(n);
        p->n = from[j].n; p->p = get(p->n, sizeof(Node));
        memcpy(p->p, from[j].p, sizeof(Node) * p->n);
    }
}

/* -- search ---------------------------------------------------------------- */

static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
static const int STEP[8] = {10, 10, 10, 10, 14, 14, 14, 14};

static void push(int node, u32 d)
{
    if (used_ == cap_) {
        cap_ = cap_ ? 2 * cap_ : 1 << 22;
        next_ = realloc(next_, 4L * cap_); item = realloc(item, 4L * cap_); key = realloc(key, 4L * cap_);
        if (!next_ || !item || !key) die("out of memory");
    }
    int b = d & (BUCKETS - 1);
    item[used_] = node; key[used_] = d; next_[used_] = head[b]; head[b] = used_++;
}

static int uf_(int i) { while (uf[i] != i) { uf[i] = uf[uf[i]]; i = uf[i]; } return i; }
static int free_for(i16 o, int id) { return o == 0 || o == id; }

/* the goal: a box around everything the search may end on */
static int bx0, by0, bx1, by1;

/* least cost from a cell to that box (A*) */
static u32 ahead(int x, int y)
{
    int dx = x < bx0 ? bx0 - x : x > bx1 ? x - bx1 : 0, dy = y < by0 ? by0 - y : y > by1 ? y - by1 : 0;
    return (dx > dy ? 10 * dx + 4 * dy : 10 * dy + 4 * dx);
}

static void goal(int u)
{
    int x = u % A % W, y = u % A / W;
    if (x < bx0) bx0 = x;
    if (x > bx1) bx1 = x;
    if (y < by0) by0 = y;
    if (y > by1) by1 = y;
}

static void source(int u, long *left)
{
    if (at[u].seen == now_seen) return;
    int v = u % A;
    at[u] = (Reach){0, now_seen, -1, 0}; push(u, ahead(v % W, v / W)); (*left)++;
}

static void route(Net *n)
{
    int id = n->id, k = n->k, nk = n->neck, z = n->via;
    double cw = n->w;
    memset(n->dead, 0, n->ng);
    n->open = 0;
    for (;;) {
        /* which groups and paths hang together? index T is the plane */
        int T = n->ng + n->np;
        lab_now++;
        for (int i = 0; i <= T; i++) uf[i] = i;
        for (int g = 0; g < n->ng; g++)
            for (int i = 0; i < n->size[g]; i++) {
                int u = n->group[g][i];
                if (lab_at[u] == lab_now) uf[uf_(lab[u])] = uf_(g);
                lab_at[u] = lab_now; lab[u] = g;
                if (n->plane >> (u / A) & 1) uf[uf_(T)] = uf_(g);
            }
        for (int i = 0; i < n->np; i++)
            for (int j = 0; j < n->path[i].n; j++) {
                Node *q = &n->path[i].p[j];
                int u = q->l * A + q->v;
                if (lab_at[u] == lab_now) uf[uf_(lab[u])] = uf_(n->ng + i);
                else { lab_at[u] = lab_now; lab[u] = n->ng + i; }
                if (n->plane >> q->l & 1) uf[uf_(T)] = uf_(n->ng + i);
            }
        long *size = get(T + 1, sizeof(long));
        for (int g = 0; g < n->ng; g++) size[uf_(g)] += n->size[g];
        for (int i = 0; i < n->np; i++) size[uf_(n->ng + i)] += n->path[i].n;
        int parts = 0, small = -1, plane = n->plane ? uf_(T) : -1;
        for (int g = 0; g < n->ng; g++) if (n->dead[g]) size[uf_(g)] = -1;
        for (int i = 0; i < T; i++)
            if (uf_(i) == i && size[i] >= 0) {
                parts++;
                if (i != plane && (small < 0 || size[i] < size[small])) small = i;
            }
        if (n->plane && plane == T) parts++;       /* nothing on the plane yet */
        free(size);
        if (parts <= 1 || small < 0) break;
        int has_pad = 0;
        for (int g = 0; g < n->ng; g++) if (uf_(g) == small) has_pad = 1;
        if (!has_pad) {                            /* a left-over piece of track */
            int w = 0;
            for (int i = 0; i < n->np; i++) {
                if (uf_(n->ng + i) == small) free(n->path[i].p);
                else n->path[w++] = n->path[i];
            }
            n->np = w;
            continue;
        }

        near_now++;
        int R = (int)((VDRILL + H2H) / G) + 1;
        for (int i = 0; i < n->np; i++)
            for (int j = 0; j < n->path[i].n; j++)
                if (via_at(&n->path[i], j)) {
                    int x0 = n->path[i].p[j].v % W, y0 = n->path[i].p[j].v / W;
                    for (int y = -R; y <= R; y++)
                        for (int x = -R; x <= R; x++) {
                            if ((!x && !y) || x0 + x < 0 || y0 + y < 0 || x0 + x >= W || y0 + y >= H) continue;
                            if (hypot(x, y) * G < VDRILL + H2H - 1e-6) near_at[(y0 + y) * W + x0 + x] = near_now;
                        }
                }

        now_seen++; used_ = 0;
        memset(head, -1, sizeof(int) * BUCKETS);
        long left = 0;
        if (n->plane) { bx0 = by0 = 0; bx1 = W; by1 = H; }
        else {
            bx0 = W; by0 = H; bx1 = by1 = 0;
            for (int g = 0; g < n->ng; g++)
                if (uf_(g) != small && !n->dead[g]) for (int i = 0; i < n->size[g]; i++) goal(n->group[g][i]);
            for (int i = 0; i < n->np; i++)
                if (uf_(n->ng + i) != small)
                    for (int j = 0; j < n->path[i].n; j++) goal(n->path[i].p[j].l * A + n->path[i].p[j].v);
        }
        for (int g = 0; g < n->ng; g++)
            if (uf_(g) == small) for (int i = 0; i < n->size[g]; i++) source(n->group[g][i], &left);
        for (int i = 0; i < n->np; i++)
            if (uf_(n->ng + i) == small)
                for (int j = 0; j < n->path[i].n; j++) source(n->path[i].p[j].l * A + n->path[i].p[j].v, &left);

        u32 d = (u32)-1;                           /* start at the first bucket in use */
        for (int e = 0; e < used_; e++) if (key[e] < d) d = key[e];
        int found = -1;
        while (left > 0) {
            int b = d & (BUCKETS - 1), e = head[b];
            if (e < 0) { d++; continue; }
            head[b] = next_[e]; left--;
            int u = item[e];
            int l = u / A, v = u % A;
            u32 du = at[u].d;
            if (key[e] != du + ahead(v % W, v / W)) continue;
            if (lab_at[u] == lab_now && uf_(lab[u]) != small) { found = u; break; }
            if (n->plane >> l & 1) { found = u; break; }
            int x = v % W, y = v / W;
            if (open_layer[l])
                for (int q = 0; q < 8; q++) {
                    int nx = x + DX[q], ny = y + DY[q];
                    if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
                    int w = ny * W + nx, t = l * A + w;
                    if (at[t].seen == now_seen && at[t].d <= du + STEP[q]) continue;
                    if (!free_for(own[nk][l][w], id) || (strict && occ[nk][l][w])) continue;
                    double base = STEP[q] * pen[l][w] * 0.1 * (1 + cw * hist[l][w]);
                    int m = nk;
                    double c = base * (k != nk ? NECK : 1) + cw * STEP[q] * P * occ[nk][l][w];
                    if (k != nk && free_for(own[k][l][w], id) && !(strict && occ[k][l][w])) {
                        double c2 = base + cw * STEP[q] * P * occ[k][l][w];
                        if (c2 <= c) { c = c2; m = k; }
                    }
                    if (c > 100000) c = 100000;
                    u32 nd = du + (u32)(c + 0.5);
                    if (at[t].seen != now_seen || nd < at[t].d) {
                        at[t] = (Reach){nd, now_seen, u, m}; push(t, nd + ahead(nx, ny)); left++;
                    }
                }
            if (free_for(vown[z][v], id) && near_at[v] != near_now) {
                double h = 0, o = 0;
                for (int i = 0; i < NL; i++) { h += hist[i][v]; o += occ[z][i][v]; }
                if (strict && o > 0) continue;
                double c = VIA * (1 + 0.5 * cw * h) + cw * 60 * P * o;
                if (c > 100000) c = 100000;
                u32 nd = du + (u32)c;
                for (int i = 0; i < NL; i++) {
                    int t = i * A + v;
                    if (i == l || (!open_layer[i] && !(n->plane >> i & 1))) continue;
                    if (at[t].seen != now_seen || nd < at[t].d) {
                        int m = free_for(own[k][i][v], id) && !(strict && occ[k][i][v]) ? k : nk;
                        at[t] = (Reach){nd, now_seen, u, m};
                        push(t, nd + ahead(x, y)); left++;
                    }
                }
            }
        }
        if (found < 0) {                           /* walled in: go on with the rest */
            for (int g = 0; g < n->ng; g++) if (uf_(g) == small) n->dead[g] = 1;
            n->open++;
            continue;
        }
        int c = 0;
        for (int u = found; u >= 0; u = at[u].prev) c++;
        Path *pp = new_path(n);
        pp->p = get(c, sizeof(Node)); pp->n = c;
        for (int u = found, i = c - 1; u >= 0; u = at[u].prev, i--) {
            pp->p[i].l = u / A; pp->p[i].v = u % A; pp->p[i].m = at[u].prev < 0 ? nk : at[u].m;
        }
        if (c > 1 && pp->p[0].l == pp->p[1].l && pp->p[1].m == k && free_for(own[k][pp->p[0].l][pp->p[0].v], id))
            pp->p[0].m = k;
    }
}

/* -- conflicts --------------------------------------------------------------- */

static int crowd(const Net *n, const Path *p, int j)
{
    const Node *q = &p->p[j];
    if (!via_at(p, j)) return occ[q->m][q->l][q->v];
    int o = 0;
    for (int l = 0; l < NL; l++) if (occ[n->via][l][q->v] > o) o = occ[n->via][l][q->v];
    return o;
}

static int path_conflicts(const Net *n, const Path *p)
{
    int c = 0;
    for (int j = 0; j < p->n; j++) if (crowd(n, p, j) > 1) c++;
    return c;
}

#define HOT 20
static u8 *hot;
static int HW, HH;

static int conflicts(const Net *n, int learn, double rise)
{
    int c = 0;
    for (int i = 0; i < n->np; i++)
        for (int j = 0; j < n->path[i].n; j++) {
            const Node *q = &n->path[i].p[j];
            if (crowd(n, &n->path[i], j) <= 1) continue;
            c++;
            if (!learn) continue;
            int x0 = q->v % W, y0 = q->v / W, via = via_at(&n->path[i], j);
            for (int y = y0 / HOT - 1; y <= y0 / HOT + 1; y++)
                for (int x = x0 / HOT - 1; x <= x0 / HOT + 1; x++)
                    if (x >= 0 && y >= 0 && x < HW && y < HH) hot[y * HW + x] = 1;
            for (int l = 0; l < NL; l++)
                if (l == q->l || via)
                    for (int y = -2; y <= 2; y++)
                        for (int x = -2; x <= 2; x++)
                            if (x0 + x >= 0 && y0 + y >= 0 && x0 + x < W && y0 + y < H)
                                hist[l][(y0 + y) * W + x0 + x] += rise / 5;
        }
    return c;
}

/* -- straightening ------------------------------------------------------------- */

/* a straight and a diagonal run from a to b, when both are free */
static int dogleg(const Net *n, int l, int a, int b, int diagonal_first, Node *out)
{
    int x = a % W, y = a / W, dx = b % W - x, dy = b / W - y;
    int sx = (dx > 0) - (dx < 0), sy = (dy > 0) - (dy < 0), ax = abs(dx), ay = abs(dy);
    int dg = ax < ay ? ax : ay, st = (ax > ay ? ax : ay) - dg, c = 0;
    for (int s = 0; s < dg + st; s++) {
        int D = diagonal_first ? s < dg : s >= st;
        if (D) { x += sx; y += sy; } else if (ax > ay) x += sx; else y += sy;
        int v = y * W + x, m;
        if (free_for(own[n->k][l][v], n->id) && !occ[n->k][l][v]) m = n->k;
        else if (free_for(own[n->neck][l][v], n->id) && !occ[n->neck][l][v]) m = n->neck;
        else return -1;
        out[c].l = l; out[c].v = v; out[c].m = m; c++;
    }
    return c;
}

static double step_cost(const Net *n, const Node *p)
{
    int d = abs(p[1].v - p[0].v);
    return (d == 1 || d == W ? 1 : 1.41421356) * (n->k != p[1].m ? 2.0 : 1) * pen[p[1].l][p[1].v] * 0.1;
}

static double cost_of(const Net *n, const Node *p, int c)
{
    double s = 0;
    for (int i = 0; i < c; i++) {
        s += step_cost(n, p + i);
        if (i && p[i].v - p[i - 1].v != p[i + 1].v - p[i].v) s += 0.8;
    }
    return s;
}

/* sum[i]: cost of the path up to node i, with the bend at i */
static void running(const Net *n, const Path *p, double *sum, double *bend)
{
    sum[0] = bend[0] = 0;
    for (int i = 1; i < p->n; i++) {
        sum[i] = sum[i - 1] + (p->p[i].l == p->p[i - 1].l ? step_cost(n, p->p + i - 1) : 0);
        bend[i] = bend[i - 1];
        if (i + 1 < p->n && p->p[i].v - p->p[i - 1].v != p->p[i + 1].v - p->p[i].v) bend[i] += 0.8;
    }
}

static void straighten(Net *n)
{
    anchor_now++;                                  /* branches must stay on the track */
    for (int i = 0; i < n->np; i++) {
        Node *a = &n->path[i].p[0], *b = &n->path[i].p[n->path[i].n - 1];
        anchor[a->l * A + a->v] = anchor[b->l * A + b->v] = anchor_now;
    }
    Node *o[2] = {get(2L * (W + H), sizeof(Node)), get(2L * (W + H), sizeof(Node))};
    for (int i = 0; i < n->np; i++) {
        Path *p = &n->path[i];
        double *sum = get(2L * p->n, sizeof(double)), *bend = sum + p->n;
        running(n, p, sum, bend);
        for (int again = 1, turn = 0; again && turn < 6; turn++) {
            again = 0;
            for (int a = 0; a < p->n - 2; a++) {
                int lim = a;
                while (lim + 1 < p->n && p->p[lim + 1].l == p->p[a].l) {
                    lim++;
                    if (anchor[p->p[lim].l * A + p->p[lim].v] == anchor_now) break;
                }
                for (int b = lim; b > a + 1; b -= b - a > 60 ? 7 : b - a > 20 ? 3 : 1) {
                    double best = sum[b] - sum[a] + bend[b - 1] - bend[a] - 1e-6;
                    int which = -1, bc = 0;
                    int dx = abs(p->p[b].v % W - p->p[a].v % W), dy = abs(p->p[b].v / W - p->p[a].v / W);
                    int dg = dx < dy ? dx : dy, st = dx + dy - 2 * dg;
                    if (best <= 1.41421356 * dg + st + (dg && st ? 0.8 : 0)) continue;   /* cannot get shorter */
                    for (int f = 0; f < 2; f++) {
                        int c = dogleg(n, p->p[a].l, p->p[a].v, p->p[b].v, f, o[f] + 1);
                        if (c <= 0) continue;
                        o[f][0] = p->p[a];
                        double q = cost_of(n, o[f], c);
                        if (q < best) { best = q; which = f; bc = c; }
                    }
                    if (which < 0) continue;
                    int tail = p->n - b - 1;
                    Node *q = get(a + 1 + bc + tail, sizeof(Node));
                    memcpy(q, p->p, sizeof(Node) * (a + 1));
                    memcpy(q + a + 1, o[which] + 1, sizeof(Node) * bc);
                    memcpy(q + a + 1 + bc, p->p + b + 1, sizeof(Node) * tail);
                    free(p->p);
                    p->p = q; p->n = a + 1 + bc + tail; again = 1;
                    running(n, p, sum, bend);          /* never longer than before */
                    break;
                }
            }
        }
        free(sum);
    }
    free(o[0]); free(o[1]);
}

/* -- input and output -------------------------------------------------------- */

static double num(FILE *f) { double v; if (fscanf(f, "%lf", &v) != 1) die("problem file is cut short"); return v; }

static void read_problem(const char *name)
{
    FILE *f = fopen(name, "r");
    if (!f) die("cannot open the problem file");
    X0 = num(f); Y0 = num(f); G = num(f); W = num(f); H = num(f); NL = num(f); NC = num(f); NN = num(f);
    nshape = num(f);
    int nsoft = num(f), nout = num(f);
    VDRILL = num(f); H2H = num(f);
    if (NL > MAXL || NC > MAXC || NN > 32000) die("too many layers, classes, or nets");
    A = W * H;
    for (int l = 0; l < NL; l++) open_layer[l] = num(f);
    for (int c = 0; c < NC; c++) { hw[c] = num(f); cl[c] = num(f); }
    net = get(NN, sizeof(Net));
    int most = 1;
    for (int i = 0; i < NN; i++) {
        Net *n = &net[i];
        n->id = num(f); n->k = num(f); n->neck = num(f); n->via = num(f); n->ng = num(f); n->plane = num(f);
        n->w = num(f); n->dead = get(n->ng, 1);
        is_via[n->via] = 1;
        n->group = get(n->ng, sizeof(int *)); n->size = get(n->ng, sizeof(int));
        if (n->ng > most) most = n->ng;
    }
    uf = get(64L * most + 100000, sizeof(int));
    for (int c = 0; c < NC; c++) {
        if (is_via[c]) vown[c] = get(A, sizeof(i16));
        else for (int l = 0; l < NL; l++) own[c][l] = get(A, sizeof(i16));
        for (int l = 0; l < NL; l++) occ[c][l] = get(A, sizeof(u16));
    }
    for (int l = 0; l < NL; l++) {
        hist[l] = get(A, sizeof(float)); pen[l] = get(A, 1); memset(pen[l], 10, A);
    }
    shape = get(nshape, sizeof(Shape));
    for (int i = 0; i < nshape; i++) {
        Shape *s = &shape[i];
        s->net = num(f); s->group = num(f); s->layers = num(f); s->r = num(f); s->cl = num(f); s->kind = num(f);
        s->drill = num(f); s->cx = num(f); s->cy = num(f); s->n = num(f);
        s->x = get(s->n, sizeof(double)); s->y = get(s->n, sizeof(double));
        for (int j = 0; j < s->n; j++) { s->x[j] = num(f); s->y[j] = num(f); }
        stamp_shape(s);
    }
    for (int i = 0; i < nsoft; i++) {
        int l = num(f);
        double a = num(f), b = num(f), c = num(f), d = num(f), v = num(f);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                if (X0 + x * G >= a && X0 + x * G <= c && Y0 + y * G >= b && Y0 + y * G <= d) pen[l][y * W + x] = v;
    }
    if (nout) {
        u8 *in = get(A, 1);
        for (int i = 0; i < nout; i++) {
            int n = num(f);
            double *x = get(n, sizeof(double)), *y = get(n, sizeof(double));
            for (int j = 0; j < n; j++) { x[j] = num(f); y[j] = num(f); }
            for (int u = 0; u < A; u++) if (inside(X0 + u % W * G, Y0 + u / W * G, x, y, n)) in[u] = 1;
            free(x); free(y);
        }
        for (int u = 0; u < A; u++)
            if (!in[u])
                for (int c = 0; c < NC; c++) {
                    if (is_via[c]) vown[c][u] = -1;
                    else for (int l = 0; l < NL; l++) own[c][l][u] = -1;
                }
        free(in);
    }
    fclose(f);
}

/* the cells where a track may end on the copper of a group */
static void make_groups(void)
{
    int *which = get(32001, sizeof(int)), *cells = get(A, sizeof(int));
    for (int i = 0; i < NN; i++) which[net[i].id] = i + 1;
    for (int i = 0; i < nshape; i++) {
        Shape *s = &shape[i];
        if (s->net <= 0 || s->group < 0 || !which[s->net]) continue;
        Net *n = &net[which[s->net] - 1];
        int i0, j0, i1, j1, c = 0;
        box(s, G, &i0, &j0, &i1, &j1);
        double deep[3] = {-hw[n->neck] + 1e-6, -0.03, 0};
        for (int t = 0; t < 3 && !c; t++)
            for (int y = j0; y <= j1; y++)
                for (int x = i0; x <= i1; x++)
                    if (shape_dist(s, X0 + x * G, Y0 + y * G) <= deep[t]) cells[c++] = y * W + x;
        if (!c) {                                  /* smaller than the grid: the nearest cell */
            double px = 0, py = 0;
            for (int j = 0; j < s->n; j++) { px += s->x[j] / s->n; py += s->y[j] / s->n; }
            int x = lround((px - X0) / G), y = lround((py - Y0) / G);
            if (x >= 0 && y >= 0 && x < W && y < H) cells[c++] = y * W + x;
        }
        for (int l = 0; l < NL; l++)
            if (s->layers >> l & 1) {
                n->group[s->group] = realloc(n->group[s->group], sizeof(int) * (n->size[s->group] + c));
                if (!n->group[s->group]) die("out of memory");
                /* only where a track keeps its distance to the neighbours, if there is such a cell */
                int good = 0;
                for (int t = 0; t < 2 && !good; t++)
                    for (int j = 0; j < c; j++)
                        if (t || !open_layer[l] || free_for(own[n->neck][l][cells[j]], n->id)) {
                            n->group[s->group][n->size[s->group]++] = l * A + cells[j];
                            good++;
                        }
                if (good > 1 && (s->kind <= 1 || s->n == 1)) {
                    /* a pad or a via: only the cell nearest to its centre */
                    int *g = n->group[s->group] + n->size[s->group] - good, near = 0;
                    double least = 1e18;
                    for (int j = 0; j < good; j++) {
                        int v = g[j] % A;
                        double e = hypot(X0 + v % W * G - s->cx, Y0 + v / W * G - s->cy);
                        if (e < least - 1e-9) { least = e; near = j; }
                    }
                    g[0] = g[near];
                    n->size[s->group] -= good - 1;
                }
            }
    }
    free(which); free(cells);
}

static int step_class(const Net *n, const Path *p, int j)
{
    return p->p[j].m == n->k && p->p[j + 1].m == n->k ? n->k : n->neck;
}

static void write_result(const char *name)
{
    FILE *o = fopen(name, "w");
    if (!o) die("cannot write the result");
    for (int i = 0; i < NN; i++) {
        Net *n = &net[i];
        fprintf(o, "N %d %d %d %d\n", n->id, n->np, conflicts(n, 0, 0), n->open);
        for (int j = 0; j < n->np; j++) {
            Path *p = &n->path[j];
            int a = 0;
            while (a + 1 < p->n) {
                if (p->p[a].l != p->p[a + 1].l) {
                    fprintf(o, "V %.4f %.4f\n", X0 + p->p[a].v % W * G, Y0 + p->p[a].v / W * G);
                    a++;
                    continue;
                }
                /* a step is as wide as the narrower of its two ends allows */
                int l = p->p[a].l, m = step_class(n, p, a), b = a, count = 1;
                while (b + 1 < p->n && p->p[b + 1].l == l && step_class(n, p, b) == m) {
                    if (b > a && p->p[b + 1].v - p->p[b].v != p->p[b].v - p->p[b - 1].v) count++;
                    b++;
                }
                fprintf(o, "T %d %.6f %d", l, hw[m], count + 1);
                for (int e = a; e <= b; e++)
                    if (e == a || e == b || p->p[e + 1].v - p->p[e].v != p->p[e].v - p->p[e - 1].v)
                        fprintf(o, " %.4f %.4f", X0 + p->p[e].v % W * G, Y0 + p->p[e].v / W * G);
                fprintf(o, "\n");
                a = b;
            }
        }
    }
    fclose(o);
}

/* -- the passes ----------------------------------------------------------------- */

static int total(void) { int t = 0; for (int i = 0; i < NN; i++) t += conflicts(&net[i], 0, 0); return t; }

static void shuffle(int *o)
{
    for (int i = NN - 1; i > 0; i--) { int j = rand() % (i + 1), t = o[i]; o[i] = o[j]; o[j] = t; }
}

int main(int argc, char **argv)
{
    if (argc < 7) die("usage: grid_router problem result seed seconds passes refine");
    srand(atoi(argv[3]));
    double seconds = atof(argv[4]);
    int passes = atoi(argv[5]), refine = atoi(argv[6]);
    time_t start = time(0);
    read_problem(argv[1]);
    make_discs();
    long N = (long)NL * A;
    mark = get(A, 4); at = get(N, sizeof(Reach));
    lab_at = get(N, 4); lab = get(N, 4); near_at = get(A, 4); anchor = get(N, 4); head = get(BUCKETS, 4);
    HW = W / HOT + 1; HH = H / HOT + 1; hot = get((size_t)HW * HH, 1);
    make_groups();

    int *order = get(NN, 4), best = 1 << 30, best_open = 1 << 30, idle = 0;
    u8 *again = get(NN, 1);
    Path **kept = get(NN, sizeof(Path *));
    int *nkept = get(NN, 4), *kept_open = get(NN, 4);
    for (int i = 0; i < NN; i++) order[i] = i;

    int done = 0;
    for (int it = 0; it < passes && difftime(time(0), start) < seconds; it++, done++) {
        if (it) shuffle(order);
        for (int z = 0; z < NN; z++) {
            Net *n = &net[order[z]];
            if (it) {
                int force = again[order[z]];
                again[order[z]] = 0;
                if (!conflicts(n, 0, 0) && !force) continue;
                u8 *bad = get(n->np, 1);
                for (int i = 0; i < n->np; i++) bad[i] = it % 8 == 0 || path_conflicts(n, &n->path[i]) > 0;
                stamp_net(n, -1);
                int w = 0;
                for (int i = 0; i < n->np; i++) { if (bad[i]) free(n->path[i].p); else n->path[w++] = n->path[i]; }
                n->np = w;
                free(bad);
            }
            route(n);
            stamp_net(n, 1);
            if (difftime(time(0), start) > seconds * 1.2 && best < 1 << 30) break;
        }
        int bad = 0, cells = 0, open = 0;
        for (int i = 0; i < NN; i++) {
            int q = conflicts(&net[i], 1, 0.6);
            if (q) bad++;
            cells += q; open += net[i].open;
        }
        if (it % 10 == 0 || !bad) fprintf(stderr, "pass %d: %d nets in conflict, %d cells, %d open %.0f s\n", it, bad, cells, open, difftime(time(0), start));
        /* a few knots left: loosen everything around them */
        if (bad && bad < 14 && it % 3 == 0 && cells >= best)
            for (int i = 0; i < NN; i++) {
                Net *n = &net[i];
                u8 *rip = get(n->np, 1);
                int any = 0;
                for (int j = 0; j < n->np; j++)
                    if (rand() % 100 < 15)
                        for (int e = 0; e < n->path[j].n; e += 4) {
                            int v = n->path[j].p[e].v;
                            if (hot[v / W / HOT * HW + v % W / HOT]) { rip[j] = 1; any = 1; break; }
                        }
                if (any) {
                    stamp_net(n, -1);
                    int w = 0;
                    for (int j = 0; j < n->np; j++) { if (rip[j]) free(n->path[j].p); else n->path[w++] = n->path[j]; }
                    n->np = w;
                    stamp_net(n, 1);
                    again[i] = 1;
                }
                free(rip);
            }
        memset(hot, 0, (size_t)HW * HH);
        if (open < best_open || (open == best_open && cells < best)) {
            best = cells; best_open = open; idle = 0;
            for (int i = 0; i < NN; i++) {
                for (int j = 0; j < nkept[i]; j++) free(kept[i][j].p);
                kept[i] = realloc(kept[i], sizeof(Path) * (net[i].np + 1));
                nkept[i] = net[i].np; kept_open[i] = net[i].open;
                for (int j = 0; j < net[i].np; j++) {
                    kept[i][j].n = net[i].path[j].n;
                    kept[i][j].p = get(kept[i][j].n, sizeof(Node));
                    memcpy(kept[i][j].p, net[i].path[j].p, sizeof(Node) * kept[i][j].n);
                }
            }
        }
        P *= 1.2;
        if (P > 40) P = 40;
        if (!bad) break;
        idle++;
        if (idle >= 60) {                          /* stuck: back to the best so far, and try differently */
            idle = 0;
            float f = rand() % 2 ? 0.1f : 0.5f;
            for (int l = 0; l < NL; l++) for (int v = 0; v < A; v++) hist[l][v] *= f;
            P = 1 + rand() % 8;
            if (rand() % 3) {
                for (int i = 0; i < NN; i++) {
                    stamp_net(&net[i], -1); free_paths(&net[i]); copy_paths(&net[i], kept[i], nkept[i]);
                    net[i].open = kept_open[i];
                    stamp_net(&net[i], 1);
                }
                for (int i = 0; i < NN; i++) again[i] = rand() % 6 == 0;
            }
        }
    }
    if (total() > best || best) {
        for (int i = 0; i < NN; i++) {
            Net *n = &net[i];
            stamp_net(n, -1); free_paths(n);
            for (int j = 0; j < nkept[i]; j++) { Path *p = new_path(n); *p = kept[i][j]; }
            nkept[i] = 0; n->open = kept_open[i];
            stamp_net(n, 1);
        }
    }

    /* what still collides is left open: better a gap than a short */
    if (total())
        for (int i = 0; i < NN; i++) {
            Net *n = &net[i];
            int w = 0, cut = 0;
            if (!conflicts(n, 0, 0)) continue;
            u8 *bad = get(n->np, 1);
            for (int j = 0; j < n->np; j++) bad[j] = path_conflicts(n, &n->path[j]) > 0;
            stamp_net(n, -1);
            for (int j = 0; j < n->np; j++) { if (bad[j]) { free(n->path[j].p); cut++; } else n->path[w++] = n->path[j]; }
            n->np = w; n->open += cut;
            stamp_net(n, 1);
            free(bad);
        }

    /* from here on conflicts are walls */
    for (int l = 0; l < NL; l++) memset(hist[l], 0, sizeof(float) * A);
    P = 0; VIA = 320; strict = 1;
    double polish = difftime(time(0), start) * 1.3 + 10;
    for (int r = 0; r < refine && difftime(time(0), start) < polish; r++) {
        shuffle(order);
        for (int z = 0; z < NN && difftime(time(0), start) < polish; z++) {
            Net *n = &net[order[z]];
            int whole = n->np <= 6 || r % 3 == 0, before = n->open, np = n->np;
            /* keep the old way in case the new one does not get through */
            Path *old = get(np, sizeof(Path));
            for (int j = 0; j < np; j++) {
                old[j].n = n->path[j].n; old[j].p = get(old[j].n, sizeof(Node));
                memcpy(old[j].p, n->path[j].p, sizeof(Node) * old[j].n);
            }
            stamp_net(n, -1);
            if (whole) { free_paths(n); route(n); }
            else
                for (int j = 0; j < np && n->np; j++) {
                    free(n->path[0].p);
                    memmove(n->path, n->path + 1, sizeof(Path) * (n->np - 1));
                    n->np--;
                    route(n);
                }
            stamp_net(n, 1);
            if (n->open > before || conflicts(n, 0, 0)) {
                stamp_net(n, -1); free_paths(n);
                for (int j = 0; j < np; j++) { Path *p = new_path(n); *p = old[j]; }
                n->open = before;
                stamp_net(n, 1);
                free(old);
            } else {
                for (int j = 0; j < np; j++) free(old[j].p);
                free(old);
            }
        }
    }
    for (int r = 0; r < 3; r++)
        for (int i = 0; i < NN; i++) {
            stamp_net(&net[i], -1); straighten(&net[i]); stamp_net(&net[i], 1);
        }
    int open = 0;
    long cells = 0, vias = 0;
    for (int i = 0; i < NN; i++) {
        open += net[i].open;
        for (int j = 0; j < net[i].np; j++) {
            cells += net[i].path[j].n;
            for (int e = 1; e < net[i].path[j].n; e++) vias += net[i].path[j].p[e].l != net[i].path[j].p[e - 1].l;
        }
    }
    write_result(argv[2]);
    printf("open %d walled %d conflicts %d cells %ld vias %ld passes %d seconds %.0f\n", open, best_open, total(), cells, vias, done,
           difftime(time(0), start));
    return 0;
}
