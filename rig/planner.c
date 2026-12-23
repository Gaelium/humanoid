/* Compiled clearance queries for rig/planner.py. The Python planner stays the reference and this file must give
   the same bits: fable/world.py (World.set, contacts, clearance, housing), fable/exact.py (boxes), fable/plan.py
   (Planner.apply, clearance), robot/package.py (Clearance.observe).

   numpy sends matrix products to OpenBLAS, whose last bit depends on the order and fusing of the three terms. On the
   processors with FMA that this project uses there are three cases, one function each below; rig/planner.py compares
   them with numpy on random numbers before it uses this file, and otherwise leaves the Python planner in place.
   Pairs that no rule reads, or whose lower bound is above the smallest distance found so far, are not measured: that
   cannot change a minimum or its witness. Structures are mirrored in rig/planner.py. Built by native/build.sh. */
#include <math.h>
#include <string.h>
#include <mujoco/mujoco.h>

#ifndef KERNEL_SOURCE
#define KERNEL_SOURCE "unknown"
#endif
#define FMA __builtin_fma

typedef unsigned char u8;

typedef struct {
    const mjModel *m;
    mjData *d;
    void (*kinematics)(const mjModel *, mjData *);
    void (*collision)(const mjModel *, mjData *);
    void (*quat)(mjtNum *, const mjtNum *);
    const int *boxes, *first, *second, *one, *two;      /* geom ids of boxes and box pairs, and their box numbers */
    const double *size;                                 /* (nbox, 3) half sizes */
    const int *hfirst, *hsecond;                        /* housing pairs and their half sizes */
    const double *ha, *hb;
    const u8 *robot, *article, *ground, *handle, *isbox, *finger, *hand, *tip, *builtin;    /* per geom; last (ngeom, ngeom) */
    const signed char *letter, *side;                   /* 1st letter of the name; 2nd: 1 for l, 2 for r, 0 none, -1 other */
    int ngeom, nbox, npair, nhouse;
    int base, object, opening, floor;                   /* qpos addresses, -1 when absent */
    int arm[2][6], pad[2][2], weight[2];
    double base_z, weight_len, margin, tips, graze, enter, home[7];
    double pos[256][3], rot[256][9], half[256][3];      /* boxes in the present configuration */
} World;

typedef struct {
    const u8 *touching, *graze;                         /* per geom, graze NULL when none is given */
    int held, ignore, carried, closed, housing, attached, placed;   /* held: bit 0 arm a, bit 1 arm b */
    double own, grasp, house, need;
    double gaps[2], opening, article[7], p_rel[3], r_rel[9];
} Rules;

enum {FINE, SELF, GRASP, HOUSING};

typedef struct {
    double room, own, grasp, worst;
    int pair[2], own_pair[2], grasp_pair[2], why, done;
} Answer;

/* x is a row and y a column, both given with their stride. */
static inline double mm(const double *x, int i, const double *y, int j) {     /* matrix times matrix */
    return FMA(x[2 * i], y[2 * j], FMA(x[i], y[j], x[0] * y[0]));
}
static inline double mv(const double *x, const double *y) {                    /* matrix, rows contiguous, times vector */
    return FMA(x[2], y[2], FMA(x[0], y[0], x[1] * y[1]));
}
static inline double tv(const double *x, int i, const double *y) {             /* transposed matrix times vector */
    return x[0] * y[0] + x[i] * y[1] + x[2 * i] * y[2];
}

void products(const double *a, const double *b, const double *v, double *out) { /* for the check against numpy */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            out[3 * i + j] = mm(a + i, 3, b + j, 3);            /* a' b */
            out[9 + 3 * i + j] = mm(a + 3 * i, 1, b + 3 * j, 1);    /* a b' */
            out[18 + 3 * i + j] = mm(a + 3 * i, 1, b + j, 3);   /* a b */
        }
        out[27 + i] = mv(a + 3 * i, v);
        out[30 + i] = tv(a + i, 3, v);
    }
}

static inline double max3(const double *x) {
    double y = x[0] > x[1] ? x[0] : x[1];
    return y > x[2] ? y : x[2];
}
static inline double clip1(double x) { return x < 0. ? 0. : x > 1. ? 1. : x; }

/* exact.boxes for one pair. *bound gets the largest separation along a face normal, a lower bound of the distance;
   above `stop` nothing more is computed. */
double box_distance(const double *pa, const double *ra, const double *sa, const double *pb, const double *rb, const double *sb,
                    double stop) {
    static const int N1[3] = {1, 2, 0}, N2[3] = {2, 0, 1};
    double d[3], rot[9], ab[9], t[3], s[6];
    for (int k = 0; k < 3; k++)
        d[k] = pb[k] - pa[k];
    for (int i = 0; i < 3; i++) {
        t[i] = tv(ra + i, 3, d);
        for (int j = 0; j < 3; j++) {
            rot[3 * i + j] = mm(ra + i, 3, rb + j, 3);
            ab[3 * i + j] = fabs(rot[3 * i + j]) + 1e-12;
        }
    }
    for (int i = 0; i < 3; i++) {
        s[i] = fabs(t[i]) - (sa[i] + mv(ab + 3 * i, sb));
        s[3 + i] = fabs(tv(rot + i, 3, t)) - (tv(ab + i, 3, sa) + sb[i]);
    }
    double u = max3(s), w = max3(s + 3), worst = u > w ? u : w;
    if (!(worst < stop))
        return worst;
    int apart = worst > 0.;
    for (int i = 0; i < 3 && !apart; i++)
        for (int j = 0; j < 3; j++) {
            int i1 = N1[i], i2 = N2[i], j1 = N1[j], j2 = N2[j];
            double reach = sa[i1] * ab[3 * i2 + j] + sa[i2] * ab[3 * i1 + j] + sb[j1] * ab[3 * i + j2] + sb[j2] * ab[3 * i + j1];
            if (fabs(t[i2] * rot[3 * i1 + j] - t[i1] * rot[3 * i2 + j]) - reach > 1e-12)
                apart = 1;
        }
    if (!apart)
        return worst;
    double ca[8][3], cb[8][3], d1 = INFINITY, d2 = INFINITY;
    for (int c = 0; c < 8; c++) {
        double sign[3] = {c & 4 ? 1. : -1., c & 2 ? 1. : -1., c & 1 ? 1. : -1.}, x[3], y[3], p = 0., q = 0.;
        for (int k = 0; k < 3; k++) {
            ca[c][k] = sign[k] * sa[k];
            x[k] = ca[c][k] - t[k];
            y[k] = sign[k] * sb[k];
        }
        for (int k = 0; k < 3; k++) {
            cb[c][k] = t[k] + mm(y, 1, rot + 3 * k, 1);
            double e = fabs(mm(x, 1, rot + k, 3)) - sb[k], f = fabs(cb[c][k]) - sa[k];
            e = e > 0. ? e : 0.;
            f = f > 0. ? f : 0.;
            p += e * e;
            q += f * f;
        }
        p = sqrt(p);
        q = sqrt(q);
        d1 = p < d1 ? p : d1;
        d2 = q < d2 ? q : d2;
    }
    double upper = d1 < d2 ? d1 : d2;
    if (!(upper - (worst > 0. ? worst : 0.) > 1e-9))
        return upper;
    /* Edge against edge. Edges run along axis g from the corners whose sign on that axis is negative. */
    double best = INFINITY;
    static const int START[3][4] = {{0, 1, 2, 3}, {0, 1, 4, 5}, {0, 2, 4, 6}};
    for (int g = 0; g < 3; g++) {
        double ua = 2. * sa[g], a = ua * ua;
        for (int h = 0; h < 3; h++) {
            double ub[3], two = 2. * sb[h];
            for (int k = 0; k < 3; k++)
                ub[k] = two * rot[3 * k + h];
            double e = ub[0] * ub[0] + ub[1] * ub[1] + ub[2] * ub[2], va[3] = {0., 0., 0.};
            va[g] = ua;
            double b = mm(va, 1, ub, 1), den = a * e - b * b;
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++) {
                    const double *p0 = ca[START[g][i]], *q0 = cb[START[h][j]];
                    double r[3] = {p0[0] - q0[0], p0[1] - q0[1], p0[2] - q0[2]};
                    double c = ua * r[g], f = ub[0] * r[0] + ub[1] * r[1] + ub[2] * r[2];
                    double x = den > 1e-14 ? clip1((b * f - c * e) / den) : 0., y = (b * x + f) / e;
                    if (y < 0.)
                        x = clip1(-c / a);
                    if (y > 1.)
                        x = clip1((b - c) / a);
                    y = clip1(y);
                    double z = 0.;
                    for (int k = 0; k < 3; k++) {
                        double w_ = r[k] + x * va[k] - y * ub[k];
                        z += w_ * w_;
                    }
                    best = z < best ? z : best;
                }
        }
    }
    best = sqrt(best);
    return best < upper ? best : upper;
}

/* Which minimum of World.clearance a pair feeds: 0 none, 1 room, 2 self, 3 grasp, 4 graze, 5 enter. Order as in Python. */
static int category(const World *w, const Rules *r, int g1, int g2) {
    int r1 = w->robot[g1], r2 = w->robot[g2];
    if (r1 && r2) {
        if (w->letter[g1] == w->letter[g2] && w->side[g1] >= 0 && w->side[g2] >= 0 && w->side[g1] != w->side[g2])
            return 0;
        return w->builtin[g1 * w->ngeom + g2] ? 0 : 2;
    }
    if (!(r1 || r2)) {
        if (!r->carried || r->ignore)
            return 0;
        int o = w->article[g1] ? g2 : g1;
        return o == w->floor || r->touching[o] ? 0 : 1;
    }
    int g = r1 ? g1 : g2, o = r1 ? g2 : g1;
    if (o == w->floor && w->ground[g])
        return 0;
    int tag = w->letter[g] == 'a' ? 0 : w->letter[g] == 'b' ? 1 : -1, holds = tag >= 0 && (r->held >> tag & 1);
    if (r->graze && r->graze[o] && holds && w->finger[tag * w->ngeom + g])
        return 4;
    if (w->article[o]) {
        if (r->ignore)
            return 0;
        if (holds && w->hand[tag * w->ngeom + g]) {
            if (w->tip[tag * w->ngeom + g] && w->handle[o])
                return r->closed ? 0 : 5;
            return 3;
        }
    }
    return 1;
}

static inline double scaled(const World *w, int kind, double dist) {
    return kind == 4 ? dist + w->tips - w->graze : kind == 5 ? dist + w->tips - w->enter : dist;
}
static inline double least(const Answer *a, int kind) { return kind == 1 ? a->room : kind == 2 ? a->own : a->grasp; }

static void take(const World *w, Answer *a, int kind, int g1, int g2, double dist) {
    double x = scaled(w, kind, dist);
    if (!(x < least(a, kind)))
        return;
    int *pair = kind == 1 ? a->pair : kind == 2 ? a->own_pair : a->grasp_pair;
    *(kind == 1 ? &a->room : kind == 2 ? &a->own : &a->grasp) = x;
    pair[0] = g1;                                       /* rig/planner.py puts the robot part of a grasp pair first */
    pair[1] = g2;
}

static void place_boxes(World *w) {
    const mjData *d = w->d;
    for (int n = 0; n < w->nbox; n++) {
        const double *x = d->geom_xmat + 9 * w->boxes[n], *s = w->size + 3 * n;
        memcpy(w->pos[n], d->geom_xpos + 3 * w->boxes[n], 3 * sizeof(double));
        memcpy(w->rot[n], x, 9 * sizeof(double));
        for (int k = 0; k < 3; k++) {
            double row[3] = {fabs(x[3 * k]), fabs(x[3 * k + 1]), fabs(x[3 * k + 2])};
            w->half[n][k] = mv(row, s);
        }
    }
}

static inline int near(const World *w, int i, int j) {
    for (int k = 0; k < 3; k++)
        if (!(fabs(w->pos[i][k] - w->pos[j][k]) - w->half[i][k] - w->half[j][k] < w->margin))
            return 0;
    return 1;
}

/* World.clearance of the present configuration. */
void query(World *w, const Rules *r, Answer *a) {
    mjData *d = w->d;
    a->room = a->own = a->grasp = w->margin;
    a->pair[0] = a->own_pair[0] = a->grasp_pair[0] = -1;
    w->collision(w->m, d);
    for (int n = 0; n < d->ncon; n++) {
        int g1 = d->contact[n].geom[0], g2 = d->contact[n].geom[1], kind;
        if (!(w->isbox[g1] && w->isbox[g2]) && (kind = category(w, r, g1, g2)))
            take(w, a, kind, g1, g2, d->contact[n].dist);
    }
    place_boxes(w);
    for (int n = 0; n < w->npair; n++) {
        int i = w->one[n], j = w->two[n], kind;
        if (!near(w, i, j) || !(kind = category(w, r, w->first[n], w->second[n])))
            continue;
        /* A lower bound this far above the present minimum cannot win, whatever the rounding. */
        double stop = least(a, kind) - (kind == 4 ? w->tips - w->graze : kind == 5 ? w->tips - w->enter : 0.) + 1e-9;
        stop = stop < w->margin ? stop : w->margin;
        double dist = box_distance(w->pos[i], w->rot[i], w->size + 3 * i, w->pos[j], w->rot[j], w->size + 3 * j, stop);
        if (dist < stop && dist < w->margin)
            take(w, a, kind, w->first[n], w->second[n], dist);
    }
}

/* World.contacts: every pair inside the band, in the order of the reference. */
int contacts(World *w, int room, int *pairs, double *dist) {
    mjData *d = w->d;
    int c = 0;
    w->collision(w->m, d);
    for (int n = 0; n < d->ncon; n++) {
        const mjContact *k = d->contact + n;
        if (w->isbox[k->geom[0]] && w->isbox[k->geom[1]])
            continue;
        if (c == room)
            return -1;
        pairs[2 * c] = k->geom[0];
        pairs[2 * c + 1] = k->geom[1];
        dist[c++] = k->dist;
    }
    place_boxes(w);
    for (int n = 0; n < w->npair; n++) {
        int i = w->one[n], j = w->two[n];
        if (!near(w, i, j))
            continue;
        double x = box_distance(w->pos[i], w->rot[i], w->size + 3 * i, w->pos[j], w->rot[j], w->size + 3 * j, w->margin);
        if (!(x < w->margin))
            continue;
        if (c == room)
            return -1;
        pairs[2 * c] = w->first[n];
        pairs[2 * c + 1] = w->second[n];
        dist[c++] = x;
    }
    return c;
}

/* package.Clearance.observe, without its running records, which planning never reads. */
double housing(const World *w) {
    double low = INFINITY;
    for (int n = 0; n < w->nhouse; n++) {
        const double *a = w->d->geom_xmat + 9 * w->hfirst[n], *b = w->d->geom_xmat + 9 * w->hsecond[n];
        const double *pa = w->d->geom_xpos + 3 * w->hfirst[n], *pb = w->d->geom_xpos + 3 * w->hsecond[n];
        double d[3] = {pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]}, r[9], g[6];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                r[3 * i + j] = fabs(mm(a + i, 3, b + j, 3));
        for (int i = 0; i < 3; i++) {
            g[i] = fabs(tv(a + i, 3, d)) - w->ha[3 * n + i] - mv(r + 3 * i, w->hb + 3 * n);
            g[3 + i] = fabs(tv(b + i, 3, d)) - w->hb[3 * n + i] - tv(r + i, 3, w->ha + 3 * n);
        }
        double u = max3(g), v = max3(g + 3), x = u > v ? u : v;
        if (!isfinite(x))
            return NAN;
        low = x < low ? x : low;
    }
    return low;
}

/* World.set for a robot without a shared carriage; frame is the hand pose (position, rotation) that carries the article. */
static void set(World *w, const Rules *r, const double *q, double base, const double *frame) {
    double *x = w->d->qpos, *b = x + w->base;
    b[0] = base;
    b[1] = 0.;
    b[2] = w->base_z;
    b[3] = 1.;
    b[4] = b[5] = b[6] = 0.;
    for (int t = 0; t < 2; t++) {
        for (int k = 0; k < 6; k++)
            x[w->arm[t][k]] = q[6 * t + k];
        x[w->weight[t]] = w->weight_len - q[6 * t];
        x[w->pad[t][0]] = x[w->pad[t][1]] = .5 * r->gaps[t];
    }
    if (w->object >= 0) {
        double *o = x + w->object, turned[9];
        if (r->attached) {
            for (int i = 0; i < 3; i++) {
                o[i] = frame[i] + mv(frame + 3 + 3 * i, r->p_rel);
                for (int j = 0; j < 3; j++)
                    turned[3 * i + j] = mm(frame + 3 + 3 * i, 1, r->r_rel + j, 3);
            }
            w->quat(o + 3, turned);
        } else
            memcpy(o, r->placed ? r->article : w->home, 7 * sizeof(double));
    } else
        x[w->opening] = r->opening;
    w->kinematics(w->m, w->d);
}

/* Planner.clearance on rows of joints until one fails: done is the number of rows looked at. Returns 1 when all are
   clear, 0 when the last row looked at is not, -1 on an invalid transform. */
int run(World *w, const Rules *r, int n, const double *q, const double *base, const double *frames, Answer *a) {
    a->worst = w->margin;
    for (int i = 0; i < n; i++) {
        set(w, r, q + 12 * i, base[i], frames ? frames + 12 * i : 0);
        query(w, r, a);
        a->done = i + 1;
        a->why = a->own >= r->own && a->grasp >= r->grasp ? FINE : a->own < r->own ? SELF : GRASP;
        if (a->why == FINE && r->housing && w->nhouse) {
            double gap = housing(w);
            if (isnan(gap))
                return -1;
            if (gap < r->house)
                a->why = HOUSING;
        }
        if (a->why != FINE || a->room < r->need)
            return 0;
        a->worst = a->room < a->worst ? a->room : a->worst;
    }
    return 1;
}

const char *source(void) { return KERNEL_SOURCE; }
int layout(int n) { return n == 0 ? mjVERSION_HEADER : n == 1 ? (int)sizeof(World) : n == 2 ? (int)sizeof(Rules) : (int)sizeof(Answer); }
