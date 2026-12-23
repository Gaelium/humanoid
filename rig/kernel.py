"""Compiled stepper for ``rig.g7.G7Robot``: ``G7Robot(..., stepper=kernel.CStepper)``.

``CStepper`` does the work of ``PythonStepper.block`` in rig/kernel.c and leaves the same bits in the same
arrays, dictionaries and events, so all scoring code runs unchanged. It also replaces ``Monitor.sample`` and
``servo.drive`` of this one robot with versions that give the same results. Anything the kernel does not cover
runs on the Python reference, and ``name`` is then "python: <reason>" instead of "c".

A study may change the robot during a run, and the change counts from the next call on, as in the reference:
- C works on the numpy arrays of the robot (encoder zeros, play, gains, limits, commands), so an edit inside one is seen at once.
  Where the reference makes a new array every tick, so does the kernel, and an array that a study has kept stays as it was.
- Any other change (an array in the place of another, a held command, a cleared peak) changes a dictionary of a live object, and
  ``changed`` in rig/kernel.c notices. Everything is then read again from the Python objects, in about 0.3 ms.
- After a patch or a wrapper the Python stepper takes over in the middle of the run, and ``name`` says from which step.
- Arrays that C has a copy of (addresses, whole-number gains) are made read-only, so an edit inside one raises.

Build once per worktree with ``bash native/build.sh``; simq builds every exported commit itself.
``python -m rig.check`` compares the two on real requests.
"""
import ctypes as ct
from functools import lru_cache
import math
from operator import itemgetter
from types import ModuleType

import mujoco as mj
import numpy as np

from fable import servo as joint_servo
from robot import bridge, bus_time, center_stats, instruments, machine, monitor, package, pendulum, series, wrist_drive, wrist_load
from robot.package import Clearance

from . import native
from .reference import Reference

I, L, D, P = ct.c_int, ct.c_longlong, ct.c_double, ct.c_void_p
JAW = ("speed_mm_s speed_at_s slider_mm_s slider_at_s peak_Nm peak_W rms_Nm work_J curve limited_ms min_mm max_mm asymmetry_mm "
       "deflection_mm peak_N force_at_s over_ms probe_N mean_probe_N samples probe_samples opening_mm_s closing_mm_s "
       "first_curve_s").split()
BUS = ["reads", "writes", "peak_norm"]
GUIDE = ("peak_mm speed_m_s spring_N stop_ms stop_N stop_s impulse_Ns minimum_mm maximum_mm elastic_N energy_mJ combined_N "
         "helper_ms max_time_s").split()
JAW_MAYBE = [JAW.index(k) for k in ("speed_at_s", "slider_at_s", "force_at_s", "first_curve_s")]    # None until it happens, NaN in C
JAW_COUNTS = [(JAW + BUS).index(k) for k in ("samples", "probe_samples", "reads", "writes")]
PARTS = itemgetter("dt", "m", "v", "guides", "wrist", "mon", "servo")
ERRORS = ("", "Wrist clock lost an update", "Missed previous jaw write", "No jaw read for this write",
          "Missing wrist reads before write", "A command is not finite", "More steps than the program has")
CHANGED, FATAL = -1, len(ERRORS)                    # something else changed the robot; MuJoCo gave up, the message comes with it


@lru_cache(None)
def reference():
    """The functions this file repeats. A study that patches one of them gets the Python stepper.
    tests/test_rig_kernel.py traces the Python stepper to see that none is missing."""
    from .g7 import PythonStepper                   # here, so that rig/g7.py may import this module
    return Reference(
        "rig/kernel.c", (PythonStepper, "block"), (mj, "mj_step mj_contactForce"),
        (series.Reading, "before sample"), (series.Regulator, "request duty"), (series.Audit, "before observe"),
        (series.Coupling, "travel effort"), (pendulum.Motor, "dry"), (bus_time.JawPoll, "update"), (bus_time.Poll, "update"),
        (wrist_drive.Drive, "update apply record"), (wrist_drive, "levels"), (wrist_load.Observer, "sample"),
        (center_stats.Recorder, "before observe"), (monitor.Monitor, "sample flag support_loads"), (monitor, "chassis_metrics"),
        (bridge.Sweep, "observe"), (Clearance, "observe"), (package, "added_mass pitch_moment"),
        (joint_servo.JointInstrumented, "drive gap sense"), (joint_servo.JointServo, "drive sense"),
        (instruments.Jaws, "feedback"), (instruments.Sensors, "position gap odometry"))


@lru_cache(None)
def gravity():
    """The gravity term of the joint loop. When another body has its own (package 6), the kernel calls that one at every tick."""
    return Reference("rig/kernel.c gravity", (instruments, "gravity"))


def fields(*groups):
    return [(n, kind) for kind, names in groups for n in names.split()]


class Jaw(ct.Structure):
    _fields_ = [*fields((I, "theta omega act q p u w a c loss read apply every pending"), (L, "tick"),
                        (D, "k high dead play drag kp speed touch force opening scale_um friction gain "
                            "demand goal command duty previous sq v f")), ("out", D * len(JAW + BUS))]


class Wrist(ct.Structure):
    _fields_ = [*fields((I, "every delay slot count")), ("seq", I * 2 * 6), *fields((I * 6, "angle speed ids"), (L, "used total n room"),
                (P, "r home offset kp kd drag gain target q v goal raw skew frame audit drive"))]


class Guide(ct.Structure):
    _fields_ = [*fields((I, "joint q v helped"), (D, "spring stroke dead helper previous")), ("out", D * len(GUIDE))]


class Watch(ct.Structure):
    _fields_ = fields((P, "dicts"), (L, "n"), (ct.c_ulonglong, "mark"))


class Kernel(ct.Structure):
    _fields_ = [*fields((P, "watch m d step"), (I, "jaws guides depth quiet"),
                        (D, "dt R RR ENC CTRL LIMIT STALL NO_LOAD EFFICIENCY COUNT RATE PWM ALLOW mm deep_t")),
                ("geom", I * 2), *fields((I, "error blank"), (L, "deep_event guide_event")),
                ("jaw", Jaw * 2), ("wrist", Wrist), ("guide", Guide * 2)]


class Tick(ct.Structure):
    _fields_ = [*fields((P, "watch m d contact alias first second robot ground ha hb least")), ("moment", P * 2), ("force", P * 2),
                *fields((P, "pairs touch close"), (I, "room npair floor base ntouch nclose"), (I * 12, "ids q dof")), ("wheel", I * 3), ("wvel", I * 2),
                *fields((I, "supports"), (P, "nominal limit qmin qmax peak speed rms loads"), (D, "track radius hub hypot maximum_moment maximum_force margin_static length wide front back reach taper corner slant"), (D * 4, "support"), (D, "actual_limit slip margin low cop"),
                        (L, "samples saturated nominal_saturated"))]


class Drive(ct.Structure):
    _fields_ = fields((P, "watch d res zero scale qmin qmax play kp kd max_speed target raw cmd last max_err err_sq"), (I * 12, "ids q"),
                      (I * 6, "wrist"), (I * 4, "finger gap_q"), (I * 2, "wheel wq"), (I, "nu blank"), (D, "home track radius rate tau lift lever"),
                      (D * 3, "jaw"), (D * 4, "force"), (D * 12, "enc residual"), (D * 2, "odometry"), (D, "excess slew"), (D * 64, "proposal"), (D * 12, "bias"))


SUPPORT, CLEARANCE, STATIC, NORMS = 1, 2, 4, 8


def library():
    """-> (kernel library, MuJoCo library, None) or (None, None, reason)."""
    lib, physics, why = native.opened("kernel")
    return (None, None, why) if why else prepared(lib, physics)


@lru_cache(None)
def prepared(lib, physics):
    lib.compiler.restype = ct.c_char_p
    if [lib.layout(n) for n in range(4)] != [mj.mj_version(), *map(ct.sizeof, (Kernel, Tick, Drive))]:
        return None, None, "rig/kernel.c was built for another MuJoCo or layout"
    lib.block.argtypes = [P, L, I, P]
    lib.tick.argtypes = [P, D, D, D, I, P]
    lib.square.argtypes, lib.square.restype = [D], D
    lib.look.argtypes, lib.aim.argtypes, lib.apply.argtypes = [P], [P, P, D, D, P, P], [P, P, P]
    lib.changed.argtypes = lib.note.argtypes = [P]
    lib.aim.restype = lib.apply.restype = lib.note.restype = None
    if not sees_changes(lib):
        return None, None, "changes of a dictionary cannot be seen in this Python"
    return lib, physics, None


def address(d):
    """Of a dictionary, or of the one behind the read-only view that vars() gives for a class."""
    return id(d) if type(d) is dict else P.from_address(id(d) + 16).value


def watching(dicts):
    """-> (Watch structure of these dictionaries, the array that it points to)."""
    where = np.array([address(x) for x in dicts], dtype=np.uint64)
    return Watch(where.ctypes.data, len(where)), where


def sees_changes(lib):
    """Does ``changed`` answer yes after every kind of change, and only then?"""
    class Probe:
        value = 0
    x, d, module = Probe(), dict(a=0), ModuleType("probe")
    x.value = module.value = 0
    watch, _where = watching([vars(x), vars(Probe), d, vars(module)])
    at = ct.addressof(watch)
    for k in range(1, 100):                         # often enough for an interpreter that rewrites busy code
        for change in (lambda: setattr(x, "value", k), lambda: setattr(Probe, "value", k), lambda: d.update(a=k),
                       lambda: setattr(module, "value", k), lambda: vars(x).pop("value")):
            lib.note(at)
            if lib.changed(at):
                return False
            change()
            if not lib.changed(at):
                return False
    return True


class Fresh:
    """Memory for arrays that the reference makes anew at every tick, for 128 ticks at a time: (address, array, array, ...)."""

    def __init__(self, parts, width):
        self.parts, self.width, self.left = parts, width, []

    def __next__(self):
        if not self.left:
            x = np.empty((128, self.parts, self.width))
            at, step = x.ctypes.data, x.strides[0]
            self.left = [(at + n * step, *rows) for n, rows in enumerate(x)]
        return self.left.pop()


def identity():
    """What to store beside a timing: source hash and compiler, or the reason there is no kernel."""
    lib, _, why = library()
    return dict(error=why) if why else dict(source=lib.source().decode(), compiler=lib.compiler().decode())


def view(array):
    """numpy window on an array inside a structure."""
    return np.ctypeslib.as_array(array)


def objects(r):
    """Every object of a robot whose methods the kernel stands in for."""
    out = [r.guides, r.guides.audit, r.wrist, r.wrist.drive, r.wrist.drive.poll, r.mon, r.servo, r.servo.sensor]
    for x in r.guides.audit.readers:
        out += x, x.loop, x.poll, x.plant, x.loop.law
    return out if r.mon.clearance is None else out + [r.mon.clearance, r.mon.clearance.bounds]


def dictionaries(r):
    """Everything outside r itself whose change could matter: classes, modules, objects and the dictionaries of the scorer."""
    owners = {id(k): k for owner, _ in reference().groups for k in (owner.__mro__[:-1] if isinstance(owner, type) else (owner,))}
    numbers = r.mon.b, r.mon.b.d, r.servo.d, *(x.loop.s for x in r.guides.audit.readers)
    out = [vars(x) for x in (*owners.values(), series, bus_time, wrist_drive, instruments, *objects(r), *numbers)]
    out += [r.guides.previous] + ([] if r.guides.depth is None else [r.guides.depth])
    for x in r.guides.audit.readers:
        out += x.out, x.poll.note
    for part in r.guides.parts:
        out += part[3:]
    return out


def other_jaw(x):
    if x.cartridge is not None or x.shoes or type(x.poll) is not bus_time.JawPoll or type(x.loop.law) is not series.Coupling:
        return "other jaw drive"
    return "other jaw motor" if type(x.plant) is not pendulum.Motor or x.plant.nonlinear else None


def unsupported(r, ours=()):
    """Why this robot needs the Python stepper, or None. ``ours``: methods that this file itself put on the live objects."""
    if why := reference().why():
        return why
    if bus_time.STALL != series.STALL:              # each module has the number under its own name
        return "two stall torques"
    g, w, s = r.guides, r.wrist, r.servo
    if type(g) is not center_stats.Recorder or type(g.audit) is not series.Audit:
        return "no series jaw drive"
    if type(w) is not wrist_load.Observer or type(w.drive) is not wrist_drive.Drive or type(w.drive.poll) is not bus_time.Poll:
        return "no polled wrist drive"
    d = w.drive
    if not d.quantized or not d.poll.slot or d.delay != d.poll.delay or len(w.ids) != 6 or len(s.ids) != 12:
        return "other wrist clock"
    if len(g.parts) > 2 or len(g.audit.readers) != 2:
        return "other hands"
    if why := other_jaw(g.audit.readers[0]) or other_jaw(g.audit.readers[1]):
        return why
    if type(s) is not joint_servo.JointInstrumented or r.m.nu > 64:
        return "no servo with sensors"
    if type(r.mon) is not monitor.Monitor or r.m.nflex or r.m.nplugin:
        return "other monitor or model"
    if r.mon.clearance is not None and (r.mon.clearance.bounds is None or not r.mon.clearance.bounds.least.flags.c_contiguous):
        return "other housing check"
    for x in objects(r):
        for name in vars(x):                        # an attribute of the object hides the method of its class
            if callable(getattr(type(x), name, None)) and (type(x), name) not in ours:
                return f"{type(x).__name__}.{name} of this robot is patched"
    return None


class CStepper:
    def __init__(self, robot):
        self.r = r = robot
        self.python = self.i = None                 # the reference stepper once it has taken over, and the next step
        self.ours, self.frozen, self.name = set(), [], "c"
        self.lib, physics, why = library()
        why = why or unsupported(r)
        if why:
            self.leave(why)
            return
        self.k = k = Kernel(m=r.m._address, d=r.v._address, step=ct.cast(physics.mj_step, P).value, quiet=1)
        self.at = ct.addressof(k)
        self.sampler, self.driver, self.fresh = Sampler(self, physics), Driver(self), Fresh(4, 6)
        self.driver.k.target = ct.addressof(k.wrist) + Wrist.target.offset
        self.fill()
        r.mon.sample, r.servo.drive = self.sampler.sample, self.driver.drive
        self.ours = {(type(r.mon), "sample"), (type(r.servo), "drive")}
        self.watch()

    # --- the live objects ---------------------------------------------------------------------
    def fill(self):
        """Read everything from the Python objects, which are up to date between two calls."""
        r, k = self.r, self.k
        s, g, w = r.servo, r.guides, r.wrist
        d, b = w.drive, w.drive.poll
        self.held = []
        for structure, owner, names, shape in (
                (k.wrist, d, "r home offset kp kd drag gain goal raw", (6,)), (k.wrist, b, "skew frame", (6,)), (k.wrist, b, "q v", (2, 6)),
                (k.wrist, s, "target=wrist_target", (6,)), (self.sampler.k, r.mon, "loads", (4 if r.mon.b.d.caster_half else 3,)),
                (self.sampler.k, s, "nominal=nominal_limit limit qmin qmax peak speed rms", (12,)), (self.driver.k, s.sensor, "scale", (2,)),
                (self.driver.k, s.sensor, "res zero", (12,)), (self.driver.k, s, "qmin qmax play kp kd max_speed raw cmd last max_err err_sq", (12,))):
            for name in names.split():
                field, _, name = name.partition("=")
                setattr(structure, field, self.pointer(owner, name or field, shape))
        for x in (w.ids, w.bias, *b.seq, d.angle, d.speed, d.ids, s.ids, s.q, s.dof, s.wvel, s.wrist_ids, s.fingers, s.gap_q, s.wheel, s.sensor.wq):
            self.freeze(x)
        for name, value in dict(dt=r.dt, R=series.R, RR=series.R**2, ENC=series.ENC, CTRL=series.CTRL, LIMIT=series.LIMIT,
                                STALL=series.STALL, NO_LOAD=series.NO_LOAD, EFFICIENCY=series.EFFICIENCY, COUNT=wrist_drive.COUNT,
                                RATE=wrist_drive.RATE, PWM=wrist_drive.PWM, ALLOW=wrist_drive.ALLOW, depth=g.depth is not None,
                                mm=g.depth["mm"] if g.depth is not None else 0., jaws=len(g.audit.readers), guides=len(g.parts)).items():
            setattr(k, name, value)
        self.jaws = [self._jaw(k.jaw[n], x) for n, x in enumerate(g.audit.readers)]
        self.parts = [self._guide(k.guide[n], part) for n, part in enumerate(g.parts)]
        a = k.wrist
        a.every, a.delay, a.slot, a.count, a.used, a.total, a.n, a.room = d.every, b.delay, b.slot, b.count, d.used, b.total, w.n, w.data.shape[1]
        a.audit, a.drive = w.data.ctypes.data, d.data.ctypes.data
        view(a.seq)[:] = b.seq
        for name, x in dict(angle=d.angle, speed=d.speed, ids=d.ids).items():
            view(getattr(a, name))[:] = x
        self.sampler.fill()
        self.driver.fill()

    def _jaw(self, a, x):
        m, loop, law, s, poll = self.r.m, x.loop, x.loop.law, x.loop.s, x.poll
        name = next(k for k, v in self.r.guides.audit.tags.items() if v is x)
        joint = {k: m.joint(name + k) for k in ("input", "l", "r")}
        a.theta, a.omega = joint["input"].qposadr[0], joint["input"].dofadr[0]
        (a.q, a.u), (a.p, a.w) = ((joint[k].qposadr[0], joint[k].dofadr[0]) for k in "lr")
        a.act, a.a, a.c = (m.actuator(name + k).id for k in ("input", "l", "r"))
        a.loss, a.read, a.apply, a.every, a.pending, a.duty = x.dof, poll.read, poll.apply, poll.every, poll.pending is not None, poll.pending or 0.
        for k in ("k", "high", "dead", "play", "drag"):
            setattr(a, k, getattr(law, k))
        for k in ("kp", "speed", "touch", "force", "scale_um"):
            setattr(a, k, getattr(s, k))
        a.opening = s.opening or 0.
        a.friction, a.gain, a.demand, a.goal, a.command = x.plant.friction, x.gain, loop.demand, loop.goal, loop.command
        a.previous, a.sq, a.tick = x.previous, x.sq, x.tick
        out = view(a.out)
        start = {**x.out, **poll.note}
        out[:] = [math.nan if start[k] is None else start[k] for k in JAW + BUS]
        return x, a, out

    def _guide(self, a, part):
        a.joint, _, _, g, stats = part
        joint = self.r.m.joint(a.joint)
        a.q, a.v, a.helped = joint.qposadr[0], joint.dofadr[0], "helper" in g
        a.spring, a.stroke, a.previous = g["spring"], g["stroke"], self.r.guides.previous[a.joint]
        if a.helped:
            a.dead, a.helper = g["dead"], g["helper"]
        out = view(a.out)
        out[:] = [math.nan if stats.get(k, 0.) is None else stats.get(k, 0.) for k in GUIDE]
        return stats, a, out

    def pointer(self, owner, name, shape):
        """Address of a live array, or of a copy as the reference would broadcast it. Another shape raises."""
        x = getattr(owner, name)
        plain = isinstance(x, np.ndarray) and x.dtype == float and x.shape == shape
        if not plain or not x.flags.c_contiguous:
            if isinstance(x, np.ndarray):
                self.freeze(x)
            x = np.array(np.broadcast_to(0. if x is None else x, shape), dtype=float)
            if plain:                               # a column of a table: from now on an array of its own
                setattr(owner, name, x)
        self.held.append(x)
        return x.ctypes.data

    def freeze(self, x):
        if x.flags.writeable:
            x.flags.writeable = False
            self.frozen.append(x)

    def watch(self):
        """Take the present state for the one that the structures hold."""
        self.dicts = dictionaries(self.r)           # held, so that the addresses stay good
        self.seen, self.where = watching(self.dicts)
        self.whole, self.watched = PARTS(vars(self.r)), ct.addressof(self.seen)
        self.k.watch = self.sampler.k.watch = self.driver.k.watch = self.watched
        self.lib.note(self.watched)

    def again(self):
        """Something else changed the robot since our last call: read it anew, or leave it to the Python stepper."""
        other = any(a is not b for a, b in zip(PARTS(vars(self.r))[1:], self.whole[1:]))    # C has their addresses
        why = "another model, monitor or servo" if other else unsupported(self.r, self.ours)
        if why is None:
            try:
                self.fill()
                self.watch()
            except (TypeError, ValueError) as error:
                why = f"a setting that does not fit, {error}"
        if why:
            self.leave(why)

    def leave(self, why):
        """The Python stepper goes on from here. Its objects are up to date between two calls."""
        from .g7 import PythonStepper
        self.python = PythonStepper(self.r)
        self.name = f"python: {why}" if self.i is None else f"python from step {self.i}: {why}"
        for x in sorted(self.frozen, key=lambda x: x.base is not None):     # a view only after the array it looks at
            x.flags.writeable = True

    # --- running ------------------------------------------------------------------------------
    def block(self, i, n):
        if self.python is None and PARTS(vars(self.r)) != self.whole:
            self.again()
        while self.python is None:
            at, *arrays = next(self.fresh)
            error = self.lib.block(self.at, i, n, at)
            if error != CHANGED:
                break
            self.again()
        else:
            return self.python.block(i, n)
        d = self.r.wrist.drive
        d.goal, d.raw, d.poll.skew, d.poll.frame = arrays
        self.i = i + n
        self.sync()
        self.lib.note(self.watched)
        if error:
            raise native.fatal(self.lib) if error == FATAL else ArithmeticError(ERRORS[error])

    def sync(self):
        """Bring the Python objects to where the reference would have them after the same steps."""
        k, r = self.k, self.r
        for x, a, out in self.jaws:
            values = out.tolist()
            for n in JAW_MAYBE:
                if values[n] != values[n]:
                    values[n] = None
            for n in JAW_COUNTS:
                values[n] = int(values[n])
            loop, poll = x.loop, x.poll
            x.out.update(zip(JAW, values))
            poll.note.update(zip(BUS, values[len(JAW):]))
            x.tick, x.previous, x.sq, x.v, x.force = a.tick, a.previous, a.sq, a.v, a.f
            loop.demand, loop.goal, loop.command = a.demand, int(a.goal), a.command
            poll.pending = a.duty if a.pending else None
        for stats, a, out in self.parts:
            for key, value in zip(GUIDE, out.tolist()):
                if key in stats:
                    stats[key] = None if value != value else value
            r.guides.previous[a.joint] = a.previous
        w, d = k.wrist, r.wrist.drive
        r.wrist.n, d.used, d.poll.total, d.poll.count = w.n, w.used, w.total, w.count
        depth = r.guides.depth
        if depth is not None and k.mm > depth["mm"]:
            depth.update(mm=k.mm, pair=[r.m.geom(j).name if j >= 0 else "fabric" for j in k.geom], t=k.deep_t)
        if k.deep_event >= 0 or k.guide_event >= 0:
            for step, _, name in sorted([(k.deep_event, 0, "deep_contact"), (k.guide_event, 1, "guide_limit")]):
                if step >= 0:
                    r.mon.events.setdefault(name, round(step * r.dt, 6) if name == "guide_limit" else step * r.dt)


class Sampler:
    """``Monitor.sample`` with the arithmetic in C. numpy sends dot products to BLAS, whose last bit depends on
    the processor, so running extremes that come from one are only screened in C: the reference expression
    runs whenever the screen says that the extreme could move."""

    def __init__(self, stepper, physics):
        self.stepper, r = stepper, stepper.r
        self.mon, self.v, n = r.mon, r.v, r.m.ngeom
        room = max(4096, 4 * n)
        self.keep = dict(alias=np.zeros(n, np.int32), robot=np.zeros(n, np.uint8), ground=np.zeros(n, np.uint8),
                         pairs=np.zeros((room, 2), np.int32), touch=np.zeros(room, np.int32))
        self.k = k = Tick(m=r.m._address, d=r.v._address, contact=ct.cast(physics.mj_contactForce, P).value, room=room,
                          base=r.m.body("base").id)
        self.at, self.fresh = ct.addressof(k), Fresh(2, 12)
        self.forward, self.velocity = r.v.body("base").xmat.reshape(3, 3)[:, 0], r.v.qvel[:3]

    def fill(self):
        mon, k, keep, s = self.mon, self.k, self.keep, self.mon.servo
        box = mon.clearance.bounds if mon.clearance is not None else None
        if box is not None:
            keep.update(first=box.ids[0].astype(np.int32), second=box.ids[1].astype(np.int32), ha=np.ascontiguousarray(box.ha),
                        hb=np.ascontiguousarray(box.hb), least=box.least, close=np.zeros(len(box.least), np.int32))
            for x in (box.ids, box.ha, box.hb):
                self.stepper.freeze(x)
        self.box, self.parts, k.npair = box, {}, 0 if box is None else len(box.least)
        d = mon.b.d
        k.track, k.length, k.wide, k.supports = d.track, d.wheel_x - d.caster_x, 2 * d.caster_half, len(mon.loads)
        k.hypot = math.hypot(k.length, d.track / 2 - d.caster_half)
        d = s.d
        k.radius, k.hub, k.front, k.back, k.corner = d.wheel_radius, d.track / 2, d.wheel_x, d.caster_x, d.caster_half
        k.reach, k.taper = d.wheel_x - d.caster_x, k.hub - d.caster_half
        k.slant = math.hypot(k.reach, k.taper)
        for name, x in keep.items():
            setattr(k, name, x.ctypes.data)
        k.moment[:], k.force[:], k.wvel[:] = [x.ctypes.data for x in mon.moments], [x.ctypes.data for x in mon.forces], s.wvel.tolist()
        for name, x in dict(ids=s.ids, q=s.q, dof=s.dof).items():
            view(getattr(k, name))[:] = x
        k.maximum_moment, k.maximum_force, k.margin_static, k.slip, k.margin = mon.max_moment, mon.max_force, mon.static, mon.slip, mon.margin
        k.actual_limit, k.samples, k.saturated, k.nominal_saturated = s.actual_limit, s.samples, s.saturated, s.nominal_saturated
        n = len(keep["alias"])
        keep["alias"][:] = [mon.pad_alias.get(g, g) for g in range(n)]
        for name in ("robot", "ground"):
            keep[name][:] = [g in getattr(mon, name) for g in range(n)]
        k.wheel[:], k.floor = sorted(mon.wheels, key=mon.wheels.get), mon.floor
        self.sets = set(mon.robot), set(mon.ground), dict(mon.wheels), dict(mon.pad_alias)

    def housing(self, t):
        """The reference check on the pairs that C could not rule out. Each pair is a product of its own, so a
        part of the list gives the same bits as the whole."""
        n, box = self.k.nclose, self.box
        if n > len(box.least) // 2:
            return box.observe(self.mon.v, t)
        chosen = self.keep["close"][:n]
        key = chosen.tobytes()
        part = self.parts.get(key)
        if part is None:
            part = self.parts[key] = object.__new__(Clearance)
            chosen = part.chosen = chosen.copy()
            part.ids, part.ha, part.hb = box.ids[:, chosen], box.ha[chosen], box.hb[chosen]
            part.records = [box.records[i] for i in chosen]
        part.least = box.least[part.chosen]
        part.observe(self.mon.v, t)
        box.least[part.chosen] = part.least
        return self.k.low

    def sample(self, t, delta, allowed):
        mon, k, up = self.mon, self.k, self.stepper
        if up.python is None and ((mon.robot, mon.ground, mon.wheels, mon.pad_alias) != self.sets or PARTS(vars(up.r)) != up.whole):
            up.again()                              # the content of a set has no version
        s, (at, peak, fastest) = mon.servo, next(self.fresh)
        speed = self.forward @ self.velocity
        while up.python is None:
            need = up.lib.tick(self.at, t, delta, speed, 0, at)
            if need != CHANGED:
                break
            up.again()
        else:
            return type(mon).sample(mon, t, delta, allowed)
        mon.t, mon.delta = t, delta
        if need == SUPPORT:
            view(k.support)[:k.supports] = mon.support_loads()
            need = up.lib.tick(self.at, t, delta, speed, 1, at)
        s.peak, s.speed = peak, fastest
        s.samples, s.saturated, s.nominal_saturated = k.samples, k.saturated, k.nominal_saturated
        if k.actual_limit > s.actual_limit:
            s.actual_limit = k.actual_limit
        if mon.clearance:
            mon.flag("housing", (self.housing(t) if need & CLEARANCE else k.low) < .005)
        if t > .25:
            mon.slip, mon.margin = k.slip, k.margin
            if need & STATIC:
                mon.static = k.margin_static = min(mon.static, monitor.chassis_metrics(mon.v, s)[0])
            mon.flag("tip", k.cop < .03)
            mon.flag("traction", mon.slip > .03)
        if need & NORMS:
            mon.max_moment = k.maximum_moment = max(mon.max_moment, *(np.linalg.norm(x) for x in mon.moments))
            mon.max_force = k.maximum_force = max(mon.max_force, *(np.linalg.norm(x) for x in mon.forces))
        n = self.v.ncon
        if n > k.room:
            raise ArithmeticError("More contacts than the kernel can list")
        pairs = list(map(tuple, self.keep["pairs"][:n].tolist()))
        # Only contacts of the robot are looked up, in the set itself: a change of the set counts at once.
        bad = None
        for x in self.keep["touch"][:k.ntouch].tolist():
            if pairs[x] not in allowed and pairs[x][::-1] not in allowed:
                bad = pairs[x]
                break
        mon.flag("collision", bad is not None, .02)
        if bad and not hasattr(mon, "first_pair"):
            a, b = bad
            mon.first_pair = mon.m.geom(a).name, mon.m.geom(b).name if b >= 0 else "fabric"
        up.lib.note(up.watched)
        return pairs


class Driver:
    """``JointInstrumented.drive``. The packet queue, its random stream and numpy's cosine stay in Python."""

    def __init__(self, stepper):
        r = stepper.r
        self.stepper, self.s = stepper, r.servo
        self.k = k = Drive(d=r.v._address, nu=r.m.nu, tau=math.tau)
        self.fresh, self.targets = Fresh(4, 12), Fresh(1, 6)
        self.at, self.enc, self.pitch, self.proposal, self.bias = ct.addressof(k), view(k.enc), view(k.enc)[4::6], view(k.proposal)[:k.nu], view(k.bias)

    def fill(self):
        k, s, z, d = self.k, self.s, self.s.sensor, self.s.d
        self.own = gravity().why() is None
        if self.own:
            level = instruments.gravity(d, np.zeros(len(s.ids)))    # cos(0) = 1 leaves the constant itself
            k.lift, k.lever = level[0], level[4]
        k.home, k.track, k.radius, k.rate = z.base_home, d.track, d.wheel_radius, d.rate
        for name, x in dict(ids=s.ids, q=s.q, wrist=s.wrist_ids, finger=s.fingers, gap_q=s.gap_q, wheel=s.wheel, wq=z.wq).items():
            view(getattr(k, name))[:] = x

    def grip(self, jaws):
        self.k.jaw[:] = jaws.half_gap, jaws.gain, jaws.limit
        self.k.force[:] = [math.nan if f is None else f for f in jaws.force] or [math.nan] * 4

    def drive(self, goals, base_x=0., base_vel=0., close=None, **more):
        s, k, up, wanted = self.s, self.k, self.stepper, np.array(goals, dtype=float).ravel()
        if up.python is None and (more or type(close) is not instruments.Jaws or len(wanted) != 12):
            up.leave("servo.drive is called in another way")
        elif up.python is None and PARTS(vars(up.r)) != up.whole:
            up.again()
        while up.python is None:
            if up.lib.look(self.at) != CHANGED:
                break
            up.again()
        else:
            return type(s).drive(s, goals, base_x, base_vel, close, **more)
        lib = up.lib
        s.next += 1 / s.d.rate
        pitch = np.cos(self.pitch) if self.own else None
        if pitch is None:
            self.bias[:] = instruments.gravity(s.d, self.enc.copy())
        self.grip(close)
        (at, *arrays), (there, target) = next(self.fresh), next(self.targets)
        lib.aim(self.at, wanted.ctypes.data, base_x, base_vel, None if pitch is None else pitch.ctypes.data, at)
        if k.excess > s.viol:
            s.viol = k.excess
        if k.slew > s.slew:
            s.slew = k.slew
        proposal = self.proposal.copy()
        if s.previous is None:
            s.previous, s.regulator = proposal.copy(), close
        lost = s.link.random() < s.loss
        s.total += 1
        s.dropped += int(lost)
        s.streak = s.streak + 1 if lost else 0
        s.longest = max(s.longest, s.streak)
        s.queue.append(None if lost else (proposal, close))
        s.age += 1
        if s.age * (1000 / s.d.rate) >= 60:
            s.stale = True
        if len(s.queue) > s.delay:
            packet = s.queue.popleft()
            if packet is not None and not s.stale:
                s.previous, s.regulator = packet
                s.age = s.delay
        self.grip(s.regulator)
        lib.apply(self.at, s.previous.ctypes.data, there)
        s.raw, s.cmd, s.last, s.max_err = arrays
        s.wrist_target = target
        lib.note(up.watched)
