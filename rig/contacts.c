/* What touches what at every physics step of the compiled stepper, for score/grazes.py (forbidden contacts) and score/press.py (how
   hard a hand presses the article on whatever supports it). Read only.

   rig/kernel.c reaches mj_step through a pointer. The ``step`` below takes its place there, calls the mj_step that stood there
   before and then looks at the contacts. So the kernel is not changed by a byte, and nothing is written into the simulation.
   Between two looks of Python a row for each pair of geoms adds up what it did: at most 5 ms, so no pause that matters is lost.
   Which pairs are forbidden comes from Python. score.grazes.Grazes.watch does the same as ``look`` in numpy, and
   score.press.Press.watch the same as ``press``, to the bit.
   Where a run asks for it, ``press`` also keeps the scales of score/press.py, a second figure beside the press that changes none of the others.
   Structures are mirrored in score/grazes.py and score/press.py. Built by native/build.sh. */
#include <math.h>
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

enum {THINGS = 32};                                     /* supports of the article that are told apart within one step */
enum {MEAN = 40};                                       /* steps over which the scales take their mean at most */

typedef struct {
    const unsigned char *kind;                          /* per geom: 1 of the article, 2 of the robot, 0 of anything else */
    double weight, limit;                               /* N */
    double deep;                                        /* m of overlap with what is no hand from which on a step is left out, if it is the first */
    double peak, hand, push;                            /* N: the hardest press, all that the hands did to the article in that step, and the most that was their doing */
    long long at, over, held;                           /* that step; steps with a press above the limit; steps with a hand on the article while it touches something */
    long long faulty;                                   /* steps that were left out */
    int thing, sunk;                                    /* what it was pressed on most in that step; whether the last step overlapped like that */
    int span, slot;                                     /* the scales: steps of their mean, 0 where nobody asked for them; the place in ``last`` of the next step */
    long long when;                                     /* the step with which the highest mean ended */
    double mean, last[MEAN];                            /* N: the highest mean, and what the scales had to carry beyond the weight in the last ``span`` steps */
} Hold;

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
    Hold *hold;                                         /* or 0 */
} Eye;

static Eye *eyes;                                       /* one for each robot that is watched */

/* One more step on the scales. */
static void weigh(Hold *h, long long s, double load) {
    double sum = 0.;
    if (!h->span)
        return;
    h->last[h->slot] = load;
    h->slot = (h->slot + 1) % h->span;
    for (int i = 0; i < h->span; i++)
        sum += h->last[i];
    if (sum / h->span > h->mean) {
        h->mean = sum / h->span;
        h->when = s;
    }
}

/* The press of one step, see score/press.py: the normal forces of everything that touches the article and is no robot, without the part of its weight that
   they carry, while a hand is on it. The step in which one of these overlaps by more than ``deep``, and none did in the step before, is a fault of the contact model and
   tells nothing: a real overlap grows, and when it stays it counts from its second step on. */
static void press(const Eye *e, Hold *h, long long s) {
    const mjData *d = e->d;
    int hands = 0, others = 0, sunk = 0, was = h->sunk, n = 0, thing[THINGS];
    double sum = 0., up = 0., push[3] = {0., 0., 0.}, on[THINGS], load = 0., pan[THINGS][3];
    for (int c = 0; c < d->ncon; c++) {
        int a = d->contact[c].geom[0], b = d->contact[c].geom[1];
        if (a < 0 || b < 0 || (h->kind[a] == 1) == (h->kind[b] == 1))
            continue;
        if (h->kind[a] + h->kind[b] == 3) {
            hands++;
        } else {
            others++;
            sunk |= d->contact[c].dist < -h->deep;
        }
    }
    h->sunk = sunk;
    if (!hands || !others) {
        weigh(h, s, 0.);
        return;
    }
    if (sunk && !was) {
        h->faulty++;
        return;
    }
    for (int c = 0; c < d->ncon; c++) {
        const mjContact *x = d->contact + c;
        int a = x->geom[0], b = x->geom[1], k = 0;
        if (a < 0 || b < 0 || (h->kind[a] == 1) == (h->kind[b] == 1))
            continue;
        double wrench[6], sign = h->kind[b] == 1 ? 1. : -1.;        /* MuJoCo gives the force on the second geom */
        e->force(e->m, d, c, wrench);
        if (!(wrench[0] > 0.))
            continue;
        if (h->kind[a] + h->kind[b] == 3) {
            for (int i = 0; i < 3; i++)
                push[i] += sign * (x->frame[i] * wrench[0] + x->frame[3 + i] * wrench[1] + x->frame[6 + i] * wrench[2]);
            continue;
        }
        int other = h->kind[b] == 1 ? a : b;
        sum += wrench[0];
        up += sign * x->frame[2] * wrench[0];
        while (k < n && thing[k] != other)
            k++;
        if (k == n && n < THINGS) {
            thing[n] = other;
            pan[n][0] = pan[n][1] = pan[n][2] = 0.;
            on[n++] = 0.;
        }
        if (k < THINGS) {
            on[k] += wrench[0];
            for (int i = 0; i < 3; i++)
                pan[k][i] += sign * x->frame[i] * wrench[0];
        } else {
            load += wrench[0];
        }
    }
    double hand = sqrt(push[0] * push[0] + push[1] * push[1] + push[2] * push[2]);
    if (!(hand > 0.) || !n) {
        weigh(h, s, 0.);
        return;
    }
    double borne = up > h->weight ? h->weight : up > 0. ? up : 0., f = sum - borne;
    for (int i = 0; i < n; i++)
        load += sqrt(pan[i][0] * pan[i][0] + pan[i][1] * pan[i][1] + pan[i][2] * pan[i][2]);
    weigh(h, s, load - borne);
    h->held++;
    h->over += f > h->limit;
    if ((f < hand ? f : hand) > h->push)
        h->push = f < hand ? f : hand;
    if (f > h->peak) {
        int k = 0;
        for (int i = 1; i < n; i++)
            k = on[i] > on[k] ? i : k;
        h->peak = f;
        h->hand = hand;
        h->at = s;
        h->thing = thing[k];
    }
}

void look(Eye *e, long long s) {
    const mjData *d = e->d;
    e->looked++;
    if (e->hold)
        press(e, e->hold, s);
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
int layout(int n) { return n == 0 ? mjVERSION_HEADER : n == 1 ? (int)sizeof(Eye) : n == 2 ? (int)sizeof(Row) : (int)sizeof(Hold); }
