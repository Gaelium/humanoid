/* Compiled inner loop of rig/g7.py. The Python objects stay the reference and this file must give the
   same bits: robot/series.py (Regulator, Reading), robot/bus_time.py (Poll, JawPoll), robot/wrist_drive.py
   (Drive.apply, record), robot/wrist_load.py (Observer.sample), robot/center_stats.py (Recorder.observe),
   robot/monitor.py (sample), robot/machine.py (Servo.sense, chassis_metrics), robot/package.py (Clearance),
   fable/servo.py (JointServo.drive), robot/instruments.py (Instrumented.drive, Sensors).

   Rules for equal bits. Expressions keep the order of the Python source. No contraction and no fast math.
   Python x**2 is libm pow, and numpy array squares are products. Python round and numpy rint are both
   half to even, but round gives an integer, which has no negative zero. Python max and min keep the first
   argument on a tie; numpy maximum and minimum pass NaN on. Values that numpy computes through BLAS or its
   own cosine cannot be repeated here, so those are only screened, and rig/kernel.py calls the Python
   reference whenever the screen cannot decide. Every physical constant comes from Python.
   Structures are mirrored in rig/kernel.py, which compares their sizes. Built by native/build.sh. */
#include <math.h>
#include <string.h>
#include <mujoco/mujoco.h>

#include "fatal.h"

#ifndef KERNEL_SOURCE
#define KERNEL_SOURCE "unknown"
#endif

enum {SPEED, SPEED_AT, SLIDER, SLIDER_AT, PEAK_NM, PEAK_W, RMS, WORK, CURVE, LIMITED, LEAST, MOST, ASYMMETRY,
      DEFLECTION, PEAK_N, FORCE_AT, OVER, PROBE, MEAN_PROBE, SAMPLES, PROBES, OPENING, CLOSING, FIRST_CURVE,
      READS, WRITES, PEAK_NORM, JAW_OUT};
enum {G_PEAK, G_SPEED, G_SPRING, G_STOP_MS, G_STOP_N, G_STOP_S, G_IMPULSE, G_MIN, G_MAX, G_ELASTIC, G_ENERGY,
      G_COMBINED, G_HELPER_MS, G_MAX_TIME, GUIDE_OUT};
enum {OK, LOST_CLOCK, PENDING_WRITE, NO_READ, MISSING_READS, NOT_FINITE, FULL, FATAL};

enum {CHANGED = -1};

typedef struct {
    const char *const *dicts;
    long long n;
    unsigned long long mark;
} Watch;

typedef struct {
    int theta, omega, act, q, p, u, w, a, c, loss;      /* addresses, named as in series.Reading */
    int read, apply, every, pending;
    long long tick;
    double k, high, dead, play, drag;                   /* series.Coupling */
    double kp, speed, touch, force, opening, scale_um;  /* series.Spec, opening 0 when unset */
    double friction, gain;
    double demand, goal, command, duty, previous, sq, v, f;
    double out[JAW_OUT];
} Jaw;

typedef struct {
    int every, delay, slot, count, seq[6][2], angle[6], speed[6], ids[6];
    long long used, total, n, room;
    const double *r, *home, *offset, *kp, *kd, *drag, *gain, *target;   /* the live numpy arrays, as in Tick and Drive */
    double *q, *v, *goal, *raw, *skew, *frame;          /* q and v: (2, 6) */
    double *audit, *drive;                              /* (4, room, 6) and (3, room, 6) */
} Wrist;

typedef struct {
    int joint, q, v, helped;
    double spring, stroke, dead, helper, previous, out[GUIDE_OUT];
} Guide;

typedef struct {
    const Watch *watch;
    mjModel *m;
    mjData *d;
    void (*step)(const mjModel *, mjData *);
    int jaws, guides, depth, quiet;                     /* quiet: sensors only on the last step of a block */
    double dt;
    double R, RR, ENC, CTRL, LIMIT, STALL, NO_LOAD, EFFICIENCY, COUNT, RATE, PWM, ALLOW;
    double mm, deep_t;                                  /* deepest contact */
    int geom[2], error, blank;
    long long deep_event, guide_event;                  /* step of the first event in this block, or -1 */
    Jaw jaw[2];
    Wrist wrist;
    Guide guide[2];
} Kernel;

/* CPython gives a dictionary a version number, never used before, at every change (PEP 509, ma_version_tag, the fourth word of
   the object). So their sum stays the same only while none of the dictionaries changes. rig/kernel.py tries it out first. Every
   entry below begins with this check and does nothing when it fails; Python takes a new note after its own changes. */
static unsigned long long total(const Watch *w) {
    unsigned long long sum = 0;
    for (long long i = 0; i < w->n; i++)
        sum += *(const unsigned long long *)(w->dicts[i] + 24);
    return sum;
}

int changed(const Watch *w) { return total(w) != w->mark; }
void note(Watch *w) { w->mark = total(w); }

static double pmax(double a, double b) { return b > a ? b : a; }        /* Python */
static double pmin(double a, double b) { return b < a ? b : a; }
static double nmax(double a, double b) { return a >= b || a != a ? a : b; }     /* numpy */
static double nmin(double a, double b) { return a <= b || a != a ? a : b; }

double square(double x) { return pow(x, 2.); }           /* Python x**2 on a scalar */

static double whole(Kernel *k, double x) {              /* Python round to an integer */
    if (!isfinite(x))
        k->error = NOT_FINITE;
    return rint(x) + 0.;
}

static double levels(double x, double step) { return rint(x / step) * step; }

static double duty(Kernel *k, const Jaw *j, double theta) {
    double error = j->goal - whole(k, theta / k->ENC);
    return pmin(k->CTRL, pmax(-k->CTRL, .001 * k->STALL * whole(k, j->kp * error * k->ENC * 1000 / k->STALL)));
}

static double travel(const Jaw *j, double force) {
    if (force == 0.)
        return 0.;
    double threshold = j->k * j->dead;
    double q = pmin(threshold, fabs(force)) / j->k + pmax(0., fabs(force) - threshold) / j->high;
    return copysign(q + j->play, force);
}

static void request(Kernel *k, Jaw *j, double force, double left, double right) {
    double scale = 1.e6 / j->scale_um;
    double q = (whole(k, scale * left) + whole(k, scale * right)) * (.5 / scale);
    double u = pmax(-j->force, pmin(j->force, force));
    double target = q + travel(j, u) + 2 * u * k->RR / (k->EFFICIENCY * j->kp);
    double rate = j->opening != 0. && u > 0. ? j->opening : j->speed;
    double delta = .005 * (fabs(u) < 1.2 ? j->touch : rate);
    j->goal = whole(k, j->demand / (k->R * k->ENC));
    j->demand += pmin(delta, pmax(-delta, target - j->demand));
}

static void jaw_before(Kernel *k, Jaw *j) {
    mjData *d = k->d;
    double theta = d->qpos[j->theta], q = d->qpos[j->q], p = d->qpos[j->p];
    int phase = (int)(j->tick % j->every);
    if (j->tick % (5 * j->every) == 0)
        request(k, j, .5 * (d->ctrl[j->a] + d->ctrl[j->c]), q, p);
    if (phase == j->read) {
        if (j->pending)
            k->error = PENDING_WRITE;
        j->duty = duty(k, j, theta);
        j->pending = 1;
        j->out[READS] += 1;
    }
    if (phase == j->apply) {
        if (!j->pending)
            k->error = NO_READ;
        j->command = j->duty;
        j->pending = 0;
        j->out[WRITES] += 1;
        j->out[PEAK_NORM] = pmax(j->out[PEAK_NORM], fabs(j->command / k->STALL));
        j->out[SAMPLES] += 1;
    }
    d->ctrl[j->act] = j->command;
    j->v = d->qvel[j->omega];
    double stretch = .5 * (q + p) - k->R * theta, rate = j->previous - k->R * j->v;
    double x = fabs(stretch) - j->play;
    double elastic = j->k * pmax(0., x) + (j->high - j->k) * pmax(0., x - j->dead);
    j->f = -copysign(elastic, stretch) - j->drag * rate;
    double load = -2 * k->R * j->f;
    k->m->dof_frictionloss[j->loss] = j->friction + fabs(load) * (1. / k->EFFICIENCY - 1.);
}

static void jaw_sample(const Kernel *k, Jaw *j, double t) {
    const mjData *d = k->d;
    double dt = k->dt, *o = j->out, theta = d->qpos[j->theta], q = d->qpos[j->q], p = d->qpos[j->p];
    double u = d->qvel[j->u], w = d->qvel[j->w], torque = d->actuator_force[j->act];
    double speed = k->R * d->qvel[j->omega], slider = pmax(fabs(u), fabs(w)), mean = .5 * (q + p), power = j->v * torque;
    j->tick += 1;
    j->previous = .5 * (u + w);
    if (power > 0.) {
        double curve = fabs(torque) / k->STALL + fabs(j->v) / k->NO_LOAD;
        o[CURVE] = pmax(o[CURVE], curve);
        if (curve > 1. && isnan(o[FIRST_CURVE]))
            o[FIRST_CURVE] = t;
    }
    j->sq += square(torque);
    o[RMS] = sqrt(j->sq / (double)j->tick);
    o[PEAK_NM] = pmax(o[PEAK_NM], fabs(torque));
    o[WORK] += dt * pmax(0., power);
    o[PEAK_W] = pmax(o[PEAK_W], power);
    if (fabs(torque) >= k->LIMIT * j->gain - 1.e-9 || fabs(j->command) >= k->CTRL)
        o[LIMITED] += 1000 * dt;
    if (fabs(speed) * 1000 > o[SPEED]) {
        o[SPEED] = 1000 * fabs(speed);
        o[SPEED_AT] = t + dt;
    }
    if (slider * 1000 > o[SLIDER]) {
        o[SLIDER] = 1000 * slider;
        o[SLIDER_AT] = t + dt;
    }
    o[DEFLECTION] = pmax(o[DEFLECTION], 1000 * fabs(mean - k->R * theta));
    o[MOST] = pmax(o[MOST], 1000 * pmax(pmax(q, p), k->R * theta));
    o[LEAST] = pmin(o[LEAST], 1000 * pmin(q, p));
    o[ASYMMETRY] = pmax(o[ASYMMETRY], 1000 * fabs(q - p));
    o[OPENING] = pmax(o[OPENING], speed * 1000);
    o[CLOSING] = pmax(o[CLOSING], -speed * 1000);
    if (fabs(j->f) > o[PEAK_N]) {
        o[PEAK_N] = fabs(j->f);
        o[FORCE_AT] = t;
    }
    if (fabs(j->f) > 36.)
        o[OVER] += dt * 1000;
    if (fabs(.5 * (d->ctrl[j->a] + d->ctrl[j->c]) + 1.07) < 1.e-8) {
        o[PROBE] = pmax(o[PROBE], fabs(j->f));
        o[PROBES] += 1;
        o[MEAN_PROBE] += (-j->f - o[MEAN_PROBE]) / o[PROBES];
    }
}

/* The reference puts a new array in the place of some of its states. So do we: ``at`` is memory that Python has just made. */
static double *move(double **x, double *at, int n) {
    memcpy(at, *x, n * sizeof(double));
    *x = at;
    return at + n;
}

static void wrist_update(Kernel *k, long long i) {
    Wrist *w = &k->wrist;
    mjData *d = k->d;
    int phase = (int)(i % w->every);
    if (!phase) {
        memcpy(w->frame, w->target, 6 * sizeof(double));
        w->count = 0;
    }
    if (phase < 6 * w->slot && phase % w->slot == 0) {
        int n = phase / w->slot;
        for (int s = 0; s < 2; s++) {
            int j = w->seq[n][s];
            double q = d->qpos[w->angle[j]] + w->offset[j], v = d->qvel[w->speed[j]], r = w->r[j], home = w->home[j];
            w->q[n % 2 * 6 + j] = home + levels((q - home) * r, k->COUNT) / r;
            w->v[n % 2 * 6 + j] = levels(v * r, k->RATE) / r;
        }
        w->count += 1;
        w->total += 2;
    }
    if (phase != w->delay)
        return;
    if (w->count != 6)
        k->error = MISSING_READS;
    for (int j = 0; j < 6; j++) {
        double r = w->r[j], home = w->home[j];
        w->skew[j] = nmax(w->skew[j], fabs(w->q[j] - w->q[6 + j]) * r);
        double q = (w->q[j] + w->q[6 + j]) * .5, rate = (w->v[j] + w->v[6 + j]) * .5;
        double goal = home + levels((w->frame[j] - home) * r, k->COUNT) / r;
        w->goal[j] = goal;
        w->raw[j] = (w->kp[j] * (goal - q) - w->kd[j] * rate - w->drag[j] * rate) / w->gain[j];
        d->ctrl[w->ids[j]] = nmin(nmax(levels(w->raw[j], k->PWM), -k->ALLOW), k->ALLOW);
    }
    w->used += 1;
}

static void wrist_sample(Kernel *k) {
    Wrist *w = &k->wrist;
    const mjData *d = k->d;
    long long n = w->n;
    if (n >= w->room) {
        k->error = FULL;
        return;
    }
    if (w->used != (n >= w->delay ? (n - w->delay) / w->every + 1 : 0))
        k->error = LOST_CLOCK;
    double *a = w->audit + 6 * n, *b = w->drive + 6 * n;
    long long next = 6 * w->room;
    for (int j = 0; j < 6; j++) {
        int id = w->ids[j];
        a[j] = d->actuator_force[id];
        a[next + j] = w->goal[j];
        a[2 * next + j] = d->actuator_length[id];
        a[3 * next + j] = d->actuator_velocity[id];
        b[j] = d->ctrl[id];
        b[next + j] = w->raw[j];
        b[2 * next + j] = w->target[j];
    }
    w->n += 1;
}

static void guide_sample(Kernel *k, Guide *g, long long i, double t) {
    const mjData *d = k->d;
    double *o = g->out, dt = k->dt, q = d->qpos[g->q], signed_mm = q * 1000., offset = fabs(q), hard = 0.;
    o[G_PEAK] = pmax(o[G_PEAK], fabs(signed_mm));
    o[G_MAX] = pmax(o[G_MAX], signed_mm);
    o[G_MIN] = pmin(o[G_MIN], signed_mm);
    o[G_SPEED] = pmax(o[G_SPEED], fabs(d->qvel[g->v]));
    o[G_SPRING] = pmax(o[G_SPRING], offset * g->spring);
    if (offset >= g->stroke) {
        o[G_STOP_MS] += 1000 * dt;
        if (offset >= g->stroke + .0005 && k->guide_event < 0)
            k->guide_event = i;
    }
    if (d->nJ)
        for (int e = 0; e < d->nefc; e++)
            if (d->efc_type[e] == mjCNSTR_LIMIT_JOINT && d->efc_id[e] == g->joint) {
                double normal = fabs(d->efc_force[e]);
                hard += normal;
                if (normal > o[G_STOP_N]) {
                    o[G_STOP_N] = normal;
                    o[G_STOP_S] = t;
                }
                o[G_IMPULSE] += normal * dt;
            }
    if (!g->helped)
        return;
    double old = g->previous, extra = pmax(0., old - g->dead), elastic = old * g->spring + extra * g->helper;
    g->previous = offset;
    if (extra > 0.)
        o[G_HELPER_MS] += 1000 * dt;
    o[G_ELASTIC] = pmax(o[G_ELASTIC], elastic);
    o[G_ENERGY] = pmax(o[G_ENERGY], 500 * (square(old) * g->spring + square(extra) * g->helper));
    if (elastic + hard > o[G_COMBINED]) {
        o[G_COMBINED] = elastic + hard;
        o[G_MAX_TIME] = t;
    }
}

static void observe(Kernel *k, long long i) {
    const mjData *d = k->d;
    double t = (double)i * k->dt;
    if (k->depth && d->ncon) {
        int best = 0;
        for (int c = 1; c < d->ncon; c++)
            if (!(d->contact[c].dist >= d->contact[best].dist) && !isnan(d->contact[best].dist))
                best = c;
        double depth = -d->contact[best].dist * 1000.;
        if (depth > k->mm) {
            k->mm = depth;
            k->deep_t = t;
            k->geom[0] = d->contact[best].geom[0];
            k->geom[1] = d->contact[best].geom[1];
            if (depth > 5. && k->deep_event < 0)
                k->deep_event = i;
        }
    }
    for (int j = 0; j < k->jaws; j++)
        jaw_sample(k, &k->jaw[j], t);
    for (int j = 0; j < k->guides; j++)
        guide_sample(k, &k->guide[j], i, t);
}

static void steps(Kernel *k, long long i, int n, int flags) {
    for (long long s = i; s < i + n && !k->error; s++) {
        for (int j = 0; j < k->jaws; j++)
            jaw_before(k, &k->jaw[j]);
        wrist_update(k, s);
        if (k->error)
            break;
        k->m->opt.disableflags = k->quiet && s < i + n - 1 ? flags | mjDSBL_SENSOR : flags;
        k->step(k->m, k->d);
        wrist_sample(k);
        observe(k, s);
    }
}

/* PythonStepper.block. Sensor values are read only after a block ends, and nothing in the dynamics uses
   them, so the steps before the last one may leave them out. */
int block(Kernel *k, long long i, int n, double *fresh) {
    int flags = k->m->opt.disableflags;
    size_t top = k->d->pstack, base = k->d->pbase;
    if (changed(k->watch))
        return CHANGED;
    move(&k->wrist.frame, move(&k->wrist.skew, move(&k->wrist.raw, move(&k->wrist.goal, fresh, 6), 6), 6), 6);
    k->error = OK;
    k->deep_event = k->guide_event = -1;
    FENCE(steps(k, i, n, flags), k->error = FATAL; k->d->pstack = top; k->d->pbase = base);
    k->m->opt.disableflags = flags;
    return k->error;
}

/* ---- robot.monitor.Monitor.sample, once per 5 ms tick ---- */
enum {SUPPORT = 1, CLEARANCE = 2, STATIC = 4, NORMS = 8};
#define JOINTS 12
#define MARGIN 1.e-12                                   /* far above the rounding error of any screened value */

typedef struct {
    const Watch *watch;
    const mjModel *m;
    const mjData *d;
    void (*contact)(const mjModel *, const mjData *, int, mjtNum *);
    const int *alias, *first, *second;                  /* per geom, and the clearance pairs */
    const unsigned char *robot, *ground;                /* per geom */
    const double *ha, *hb, *least;
    const double *moment[2], *force[2];
    int *pairs, *touch, *close;                         /* out: (room, 2), contacts of the robot, undecided clearance pairs */
    int room, npair, floor, base, ntouch, nclose;
    int ids[JOINTS], q[JOINTS], dof[JOINTS], wheel[3], wvel[2], supports;      /* supports: 3, or 4 with two casters */
    const double *nominal, *limit, *qmin, *qmax;
    double *peak, *speed, *rms, *loads;
    double track, radius, hub, hypot, maximum_moment, maximum_force, margin_static;
    double length, wide, front, back, reach, taper, corner, slant;     /* support polygon: length and wide for cop, the rest for the static margin */
    double support[4], actual_limit, slip, margin, low, cop;
    long long samples, saturated, nominal_saturated;
} Tick;

static void sense(Tick *k) {
    const mjData *d = k->d;
    int over = 0, near = 0;
    double most = -INFINITY;
    for (int j = 0; j < JOINTS; j++) {
        double t = fabs(d->actuator_force[k->ids[j]]), q = d->qpos[k->q[j]];
        k->peak[j] = nmax(k->peak[j], t);
        k->speed[j] = nmax(k->speed[j], fabs(d->qvel[k->dof[j]]));
        k->rms[j] += t * t;
        near |= t >= k->nominal[j] * .999;
        over |= t >= k->limit[j] * .999;
        most = nmax(most, nmax(k->qmin[j] - q, q - k->qmax[j]));
    }
    k->nominal_saturated += near;
    k->saturated += over;
    k->actual_limit = pmax(k->actual_limit, most);
    k->samples += 1;
}

static int supports(Tick *k) {
    double wrench[6];
    memset(k->support, 0, sizeof k->support);
    for (int c = 0; c < k->d->ncon; c++) {
        const mjContact *x = &k->d->contact[c];
        int g = x->geom[0] == k->floor ? x->geom[1] : x->geom[1] == k->floor ? x->geom[0] : -1;
        for (int n = 0; n < 3; n++)
            if (g >= 0 && g == k->wheel[n]) {
                if (x->frame[5] != 0. || x->frame[8] != 0.)
                    return 1;                           /* a sum of products: leave it to numpy */
                k->contact(k->m, k->d, c, wrench);
                int at = n;
                if (n == 2 && k->supports == 4) {       /* one geom rests on both casters */
                    const double *r = k->d->xmat + 9 * k->base, *p = k->d->xpos + 3 * k->base;
                    at += (x->pos[0] - p[0]) * r[1] + (x->pos[1] - p[1]) * r[4] + (x->pos[2] - p[2]) * r[7] < 0.;
                }
                k->support[at] += (x->geom[0] == k->floor ? 1 : -1) * (x->frame[2] * wrench[0]);
            }
    }
    return 0;
}

static int clearance(Tick *k) {
    double low = INFINITY;
    k->nclose = 0;
    for (int n = 0; n < k->npair; n++) {
        const double *a = k->d->geom_xmat + 9 * k->first[n], *b = k->d->geom_xmat + 9 * k->second[n];
        const double *pa = k->d->geom_xpos + 3 * k->first[n], *pb = k->d->geom_xpos + 3 * k->second[n];
        const double *ha = k->ha + 3 * n, *hb = k->hb + 3 * n;
        double e[3] = {pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]}, sum[3] = {0., 0., 0.}, gap = -INFINITY;
        for (int i = 0; i < 3; i++) {
            double reach = 0.;
            for (int j = 0; j < 3; j++) {
                double r = fabs(a[i] * b[j] + a[3 + i] * b[3 + j] + a[6 + i] * b[6 + j]);
                reach += r * hb[j];
                sum[j] += r * ha[i];
            }
            gap = nmax(gap, fabs(a[i] * e[0] + a[3 + i] * e[1] + a[6 + i] * e[2]) - ha[i] - reach);
        }
        for (int j = 0; j < 3; j++)
            gap = nmax(gap, fabs(b[j] * e[0] + b[3 + j] * e[1] + b[6 + j] * e[2]) - hb[j] - sum[j]);
        if (!(gap >= k->least[n] + MARGIN))
            k->close[k->nclose++] = n;
        low = nmin(low, gap);
    }
    k->low = low;
    if (!(fabs(low - .005) > MARGIN))                   /* the flag itself is undecided: take every pair */
        k->nclose = k->npair;
    return k->nclose;
}

static double norm(const double *x) { return sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]); }

/* ``speed`` is the forward speed of the base, a BLAS product that Python supplies. With ``given`` the
   support loads have been filled in by Python. Returns what Python has to finish. */
int tick(Tick *k, double t, double delta, double speed, int given, double *fresh) {
    const mjData *d = k->d;
    int need = 0;
    if (!given && changed(k->watch))
        return CHANGED;
    if (!given && supports(k))
        return SUPPORT;
    move(&k->speed, move(&k->peak, fresh, JOINTS), JOINTS);
    sense(k);
    if (k->npair && clearance(k))
        need |= CLEARANCE;
    double share = pmin(1, delta / .05);
    for (int n = 0; n < k->supports; n++)
        k->loads[n] += (k->support[n] - k->loads[n]) * share;
    double left = k->loads[0], right = k->loads[1], rear = k->loads[2], all = 0 + left + right + rear;
    if (k->supports == 4) {
        double other = k->loads[3];
        all += other;
        k->cop = pmin(pmin(k->length * (rear + other), k->length * (left + right)),
                      k->length * pmin(right * k->track + other * k->wide, left * k->track + rear * k->wide) / k->hypot);
    } else
        k->cop = pmin(k->length * rear, k->length * k->track * pmin(left, right) / k->hypot);
    k->cop = k->cop / pmax(1, all);
    if (t > .25) {
        const double *x = d->xmat + 9 * k->base, *com = d->subtree_com + 3 * k->base, *at = d->xpos + 3 * k->base;
        double yaw = d->qvel[5] * k->hub, a = k->radius * d->qvel[k->wvel[0]], b = k->radius * d->qvel[k->wvel[1]];
        k->slip += pmax(fabs(a - speed + yaw), fabs(b - speed - yaw)) * delta;
        k->margin = pmin(k->margin, k->cop);
        double u = com[0] - at[0], v = com[1] - at[1], fx = u * x[0] + v * x[3], fy = u * x[1] + v * x[4];
        double still = pmin(k->front - fx, ((fx - k->back) * k->taper + k->corner * k->reach - fabs(fy) * k->reach) / k->slant);
        if (k->supports == 4)
            still = pmin(still, fx - k->back);
        if (!(still >= k->margin_static + MARGIN))
            need |= STATIC;
    }
    for (int n = 0; n < 2; n++)
        if (!(norm(k->moment[n]) <= k->maximum_moment * (1. - MARGIN)) || !(norm(k->force[n]) <= k->maximum_force * (1. - MARGIN)))
            need |= NORMS;
    k->ntouch = 0;                                      /* Python looks these up in the live set of allowed pairs */
    for (int c = 0; c < d->ncon && c < k->room; c++) {
        int a = d->contact[c].geom[0], b = d->contact[c].geom[1];
        a = a >= 0 ? k->alias[a] : a;
        b = b >= 0 ? k->alias[b] : b;
        if (b >= 0 && k->robot[b]) {
            int s = a;
            a = b;
            b = s;
        }
        k->pairs[2 * c] = a;
        k->pairs[2 * c + 1] = b;
        if (a >= 0 && k->robot[a] && !(k->ground[a] && b == k->floor))
            k->touch[k->ntouch++] = c;
    }
    return need;
}

/* ---- fable.servo.JointInstrumented.drive, once per 5 ms tick ---- */
typedef struct {
    const Watch *watch;
    mjData *d;
    const double *res, *zero, *scale, *qmin, *qmax, *play, *kp, *kd, *max_speed, **target;     /* target: that of Wrist */
    double *raw, *cmd, *last, *max_err, *err_sq;
    int ids[JOINTS], q[JOINTS], wrist[6], finger[4], gap_q[4], wheel[2], wq[2], nu, blank;
    double home, track, radius, rate, tau, lift, lever;   /* lift, lever: instruments.gravity */
    double jaw[3], force[4];                            /* instruments.Jaws: half gap, gain, limit; NaN = no force */
    double enc[JOINTS], residual[JOINTS], odometry[2], excess, slew, proposal[64], bias[JOINTS];
} Drive;

static double nclip(double x, double lo, double hi) {   /* numpy clip: the bound wins a tie */
    x = isnan(x) || x > lo ? x : lo;
    return isnan(x) || x < hi ? x : hi;
}

/* Sensors.position and odometry */
int look(Drive *k) {
    const double *q = k->d->qpos;
    double turn[2];
    if (changed(k->watch))
        return CHANGED;
    for (int j = 0; j < JOINTS; j++) {
        double raw = q[k->q[j]];
        k->enc[j] = rint((raw + k->zero[j]) / k->res[j]) * k->res[j];
        k->residual[j] = k->enc[j] - raw;
    }
    for (int j = 0; j < 2; j++)
        turn[j] = rint(q[k->wq[j]] * (4096 / k->tau)) * (k->tau / 4096) * k->scale[j];
    k->odometry[0] = k->home + (turn[0] + turn[1]) * .5;
    k->odometry[1] = (turn[1] - turn[0]) / k->track;
    return OK;
}

static void grip(Drive *k) {                            /* Jaws.feedback on Sensors.gap */
    for (int j = 0; j < 4; j++) {
        double gap = rint(k->d->qpos[k->gap_q[j]] * 10000) * .0001;
        double trim = nclip(k->jaw[1] * (k->jaw[0] - gap), -k->jaw[2], k->jaw[2]);
        k->d->ctrl[k->finger[j]] = isnan(k->force[j]) ? trim : k->force[j];
    }
}

/* The command of this tick, up to the point where it enters the link. ``pitch``: cosines of both wrists, or 0 when Python has
   filled in ``bias`` with the gravity term of another body. */
void aim(Drive *k, const double *goals, double base_x, double base_vel, const double *pitch, double *fresh) {
    double *ctrl = k->d->ctrl, out[JOINTS];
    move(&k->max_err, move(&k->last, move(&k->cmd, move(&k->raw, fresh, JOINTS), JOINTS), JOINTS), JOINTS);
    k->excess = k->slew = -INFINITY;
    for (int j = 0; j < JOINTS; j++) {
        double goal = goals[j], step = k->max_speed[j] / k->rate, old = k->raw[j];
        k->excess = nmax(k->excess, nmax(k->qmin[j] - goal, goal - k->qmax[j]));
        k->slew = nmax(k->slew, fabs(goal - k->last[j]) / step);
        k->last[j] = goal;
        k->raw[j] = nclip(nclip(goal, k->qmin[j], k->qmax[j]), old - step, old + step);
        k->cmd[j] = nclip(k->cmd[j], k->raw[j] - k->play[j] / 2, k->raw[j] + k->play[j] / 2);
        double bias = !pitch ? k->bias[j] : j % 6 == 0 ? k->lift : j % 6 == 4 ? k->lever * pitch[j / 6] : 0.;
        out[j] = k->cmd[j] + (bias + k->kd[j] * ((k->raw[j] - old) * k->rate)) / k->kp[j];
    }
    for (int j = 0; j < JOINTS; j++)
        if (j % 6 < 3)                                  /* the wrist keeps its held duty */
            ctrl[k->ids[j]] = out[j];
    grip(k);
    double speed = base_vel + 6.0 * (base_x - k->odometry[0]);
    double turn = -9.0 * k->odometry[1] * k->track / 2;
    ctrl[k->wheel[0]] = nclip((speed - turn) / k->radius, -7, 7);
    ctrl[k->wheel[1]] = nclip((speed + turn) / k->radius, -7, 7);
    memcpy(k->proposal, ctrl, k->nu * sizeof(double));
    for (int j = 0; j < 6; j++)
        k->proposal[k->wrist[j]] = out[j / 3 * 6 + 3 + j % 3];
}

/* The command that leaves the link now, with the encoder residual of the inner loop. */
void apply(Drive *k, const double *previous, double *target) {
    double *ctrl = k->d->ctrl, held[6];
    *k->target = target;
    for (int j = 0; j < 6; j++) {
        target[j] = previous[k->wrist[j]];
        held[j] = ctrl[k->wrist[j]];
    }
    memcpy(ctrl, previous, k->nu * sizeof(double));
    for (int j = 0; j < 6; j++)
        ctrl[k->wrist[j]] = held[j];
    for (int j = 0; j < JOINTS; j++)
        ctrl[k->ids[j]] -= j % 6 < 3 ? k->residual[j] : 0.;
    grip(k);
    for (int j = 0; j < JOINTS; j++) {
        double e = fabs(k->enc[j] - k->last[j]);
        k->err_sq[j] += e * e;
        k->max_err[j] = nmax(k->max_err[j], e);
    }
}

const char *source(void) { return KERNEL_SOURCE; }
const char *compiler(void) { return __VERSION__; }
int layout(int n) { return n == 0 ? mjVERSION_HEADER : n == 1 ? (int)sizeof(Kernel) : n == 2 ? (int)sizeof(Tick) : (int)sizeof(Drive); }
