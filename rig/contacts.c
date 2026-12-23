/* Forbidden contacts at every physics step of the compiled stepper, for score/grazes.py. Read only.

   rig/kernel.c reaches mj_step through a pointer. The ``step`` below takes its place there, calls the mj_step that stood there
   before and then looks at the contacts. So the kernel is not changed by a byte, and nothing is written into the simulation.
   Between two looks of Python a row for each pair of geoms adds up what it did: at most 5 ms, so no pause that matters is lost.
   Which pairs are forbidden comes from Python, and score.grazes.Grazes.watch does the same as ``look`` in numpy.
   Structures are mirrored in score/grazes.py. Built by native/build.sh. */
#include <mujoco/mujoco.h>

#include "fatal.h"

#ifndef KERNEL_SOURCE
#define KERNEL_SOURCE "unknown"
#endif

typedef struct {
    int a, b;                                           /* the pair: the robot's part first, of two robot parts the lower number */
    long long first, last, pressed;                     /* steps; pressed: how many of them with a force */
    double now, peak, sum;                              /* N, over all contact points of the pair */
} Row;

typedef struct Eye {
    const mjModel *m;
    const mjData *d;
    void (*step)(const mjModel *, mjData *);
    void (*force)(const mjModel *, const mjData *, int, mjtNum *);
    const unsigned char *bad, *own;                     /* (geoms, geoms) and (geoms) */
    const int *alias;
    Row *rows;
    long long at, tick, looked;                         /* the next step, the one that Python looks at itself, steps looked at */
    int n, room, lost, blank;                           /* lost: contacts for which there was no row */
    struct Eye *next;
} Eye;

static Eye *eyes;                                       /* one for each robot that is watched */

void look(Eye *e, long long s) {
    const mjData *d = e->d;
    e->looked++;
    for (int c = 0; c < d->ncon; c++) {
        int a = d->contact[c].geom[0], b = d->contact[c].geom[1], k = 0;
        if (a < 0 || b < 0 || !e->bad[(size_t)a * e->m->ngeom + b])
            continue;
        a = e->alias[a];
        b = e->alias[b];
        if (e->own[b] && (!e->own[a] || b < a)) {       /* two fingers come in either order: one row for both */
            int x = a;
            a = b;
            b = x;
        }
        while (k < e->n && (e->rows[k].a != a || e->rows[k].b != b))
            k++;
        if (k == e->room) {
            e->lost++;
            continue;
        }
        Row *r = e->rows + k;
        if (k == e->n) {
            *r = (Row){.a = a, .b = b, .first = s, .last = s};
            e->n++;
        } else if (r->last != s) {
            r->last = s;
            r->now = 0.;
        }
        double wrench[6];
        e->force(e->m, d, c, wrench);
        double f = wrench[0] > 0. ? wrench[0] : 0.;
        r->pressed += r->now == 0. && f > 0.;
        r->now += f;
        r->sum += f;
        r->peak = r->now > r->peak ? r->now : r->peak;
    }
}

void step(const mjModel *m, mjData *d) {
    Eye *e = eyes;
    while (e->d != d)
        e = e->next;
    e->step(m, d);
    if (e->at != e->tick)
        look(e, e->at);
    e->at++;
}

void add(Eye *e) {
    e->next = eyes;
    eyes = e;
}

void drop(Eye *e) {
    for (Eye **p = &eyes; *p; p = &(*p)->next)
        if (*p == e) {
            *p = e->next;
            return;
        }
}

Fatal unused(void) { return fatal_caught; }              /* nothing here can fail inside MuJoCo; rig/native.py wants the names of fatal.h */
const char *source(void) { return KERNEL_SOURCE; }
int layout(int n) { return n == 0 ? mjVERSION_HEADER : n == 1 ? (int)sizeof(Eye) : (int)sizeof(Row); }
