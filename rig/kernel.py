"""Compiled stepper for ``rig.g7.G7Robot``: ``G7Robot(..., stepper=kernel.CStepper)``.

``CStepper`` does the work of ``PythonStepper.block`` in rig/kernel.c and leaves the same bits in the same
arrays, dictionaries and events, so all scoring code runs unchanged. It also replaces ``Monitor.sample`` and
``servo.drive`` of this one robot with versions that give the same results. Anything the kernel does not cover
runs on the Python reference, and ``name`` is then "python: <reason>" instead of "c". Settings of the robot
(encoder zeros, play, gains, limits) are read once, when the stepper is made.

Build once per worktree with ``bash native/build.sh``; simq builds every exported commit itself.
``python -m rig.check`` compares the two on real requests.
"""
import ctypes as ct
from functools import lru_cache
import hashlib
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from fable import servo as joint_servo
from robot import bridge, bus_time, center_stats, instruments, machine, monitor, package, pendulum, series, wrist_drive, wrist_load
from robot.package import Clearance

from .reference import Reference

ROOT = Path(__file__).resolve().parents[1]
I, L, D, P = ct.c_int, ct.c_longlong, ct.c_double, ct.c_void_p
JAW = ("speed_mm_s speed_at_s slider_mm_s slider_at_s peak_Nm peak_W rms_Nm work_J curve limited_ms min_mm max_mm asymmetry_mm "
       "deflection_mm peak_N force_at_s over_ms probe_N mean_probe_N samples probe_samples opening_mm_s closing_mm_s "
       "first_curve_s").split()
BUS = ["reads", "writes", "peak_norm"]
GUIDE = ("peak_mm speed_m_s spring_N stop_ms stop_N stop_s impulse_Ns minimum_mm maximum_mm elastic_N energy_mJ combined_N "
         "helper_ms max_time_s").split()
MAYBE = {"speed_at_s", "slider_at_s", "force_at_s", "first_curve_s", "stop_s"}      # None until it happens, NaN in C
COUNTS = {"samples", "probe_samples", "reads", "writes"}
ERRORS = ("", "Wrist clock lost an update", "Missed previous jaw write", "No jaw read for this write",
          "Missing wrist reads before write", "A command is not finite", "More steps than the program has")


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
        (instruments.Jaws, "feedback"), (instruments.Sensors, "position gap odometry"), (instruments, "gravity"))


def fields(*groups):
    return [(n, kind) for kind, names in groups for n in names.split()]


class Jaw(ct.Structure):
    _fields_ = [*fields((I, "theta omega act q p u w a c loss read apply every pending"), (L, "tick"),
                        (D, "k high dead play drag kp speed touch force opening scale_um friction gain "
                            "demand goal command duty previous sq v f")), ("out", D * len(JAW + BUS))]


class Wrist(ct.Structure):
    _fields_ = [*fields((I, "every delay slot count")), ("seq", I * 2 * 6), *fields((I * 6, "angle speed ids"), (L, "used total n room"),
                (D * 6, "r home offset kp kd drag gain")), ("q", D * 6 * 2), ("v", D * 6 * 2),
                *fields((D * 6, "skew frame goal raw target"), (P, "audit drive"))]


class Guide(ct.Structure):
    _fields_ = [*fields((I, "joint q v helped"), (D, "spring stroke dead helper previous")), ("out", D * len(GUIDE))]


class Kernel(ct.Structure):
    _fields_ = [*fields((P, "m d step"), (I, "jaws guides depth quiet"),
                        (D, "dt R RR ENC CTRL LIMIT STALL NO_LOAD EFFICIENCY COUNT RATE PWM ALLOW mm deep_t")),
                ("geom", I * 2), *fields((I, "error blank"), (L, "deep_event guide_event")),
                ("jaw", Jaw * 2), ("wrist", Wrist), ("guide", Guide * 2)]


class Tick(ct.Structure):
    _fields_ = [*fields((P, "m d contact alias first second robot ground allowed ha hb least")), ("moment", P * 2), ("force", P * 2),
                *fields((P, "pairs close"), (I, "room npair floor base bad nclose"), (I * 12, "ids q dof")), ("wheel", I * 3), ("wvel", I * 2),
                *fields((I, "blank2"), (D * 12, "nominal limit qmin qmax"),
                        (D, "track radius hub hypot maximum_moment maximum_force margin_static"),
                        (D * 12, "peak speed rms"), (D * 3, "loads support"), (D, "actual_limit slip margin low cop"),
                        (L, "samples saturated nominal_saturated"))]


class Drive(ct.Structure):
    _fields_ = fields((P, "d"), (I * 12, "ids q"), (I * 6, "wrist"), (I * 4, "finger gap_q"), (I * 2, "wheel wq"), (I, "nu blank"),
                      (D * 12, "res zero qmin qmax play kp kd max_speed"), (D * 2, "scale"), (D, "home track radius rate tau lift lever"),
                      (D * 3, "jaw"), (D * 4, "force"), (D * 12, "enc residual raw cmd last"), (D * 6, "target"),
                      (D * 12, "err_sq max_err"), (D * 2, "odometry"), (D, "excess slew"), (D * 64, "proposal"))


SUPPORT, CLEARANCE, STATIC, NORMS, COLLISION = 1, 2, 4, 8, 16


@lru_cache(None)
def library():
    """-> (kernel library, MuJoCo library, None) or (None, None, reason)."""
    path = ROOT / ".local" / "native" / mj.__version__ / "kernel.so"
    if not path.exists():
        return None, None, "kernel not built, run native/build.sh"
    try:
        lib = ct.CDLL(str(path))
        physics = ct.CDLL(str(next(Path(mj.__path__[0]).glob("libmujoco*"))))   # the copy the bindings already loaded
    except (OSError, StopIteration) as error:
        return None, None, f"kernel does not load: {error}"
    lib.source.restype = lib.compiler.restype = ct.c_char_p
    if lib.source().decode() != hashlib.sha256((ROOT / "rig" / "kernel.c").read_bytes()).hexdigest():
        return None, None, "kernel is older than rig/kernel.c, run native/build.sh"
    if [lib.layout(n) for n in range(4)] != [mj.mj_version(), *map(ct.sizeof, (Kernel, Tick, Drive))]:
        return None, None, "kernel was built for another MuJoCo or layout"
    lib.block.argtypes = [P, L, I]
    lib.tick.argtypes = [P, D, D, D, I]
    lib.square.argtypes, lib.square.restype = [D], D
    lib.look.argtypes, lib.aim.argtypes, lib.apply.argtypes = [P], [P, P, D, D, P], [P, P]
    lib.look.restype = lib.aim.restype = lib.apply.restype = None
    return lib, physics, None


def identity():
    """What to store beside a timing: source hash and compiler, or the reason there is no kernel."""
    lib, _, why = library()
    return dict(error=why) if why else dict(source=lib.source().decode(), compiler=lib.compiler().decode())


def view(array):
    """numpy window on an array inside a structure."""
    return np.ctypeslib.as_array(array)


def unsupported(r):
    """Why this robot needs the Python stepper, or None."""
    if why := reference().why():
        return why
    if bus_time.STALL != series.STALL:              # each module has the number under its own name
        return "two stall torques"
    g, w, s = r.guides, r.wrist, r.servo
    if type(g) is not center_stats.Recorder or type(g.audit) is not series.Audit:
        return "no series jaw drive"
    if type(w) is not wrist_load.Observer or type(w.drive) is not wrist_drive.Drive or type(w.drive.poll) is not bus_time.Poll:
        return "no polled wrist drive"
    if not w.drive.quantized or not w.drive.poll.slot or len(w.ids) != 6 or len(s.ids) != 12 or w.n or w.drive.used:
        return "other wrist clock"
    if len(g.parts) > 2 or len(g.audit.readers) != 2:
        return "other hands"
    for x in g.audit.readers:
        if x.cartridge is not None or x.shoes or type(x.poll) is not bus_time.JawPoll or type(x.loop.law) is not series.Coupling:
            return "other jaw drive"
        if x.plant.nonlinear or x.tick:
            return "other jaw motor"
    if type(r.mon) is not monitor.Monitor or type(s).sense is not machine.Servo.sense or r.m.nflex or r.m.nplugin:
        return "other monitor or model"
    if r.mon.clearance is not None and (r.mon.clearance.bounds is None or not r.mon.clearance.bounds.least.flags.c_contiguous):
        return "other housing check"
    for x in (g, g.audit, *g.audit.readers, w, w.drive, w.drive.poll, r.mon, s):
        if any(callable(vars(x).get(n)) for n in "before observe sample update apply record sense drive".split() if x is not w or n != "drive"):
            return f"{type(x).__name__} is patched"
    return None


class CStepper:
    name = "c"

    def __init__(self, robot):
        self.r = r = robot
        self.lib, physics, why = library()
        why = why or unsupported(r)
        if why:
            from .g7 import PythonStepper           # here, so that rig/g7.py may import this module
            self.name = "python: " + why
            self.block = PythonStepper(r).block
            return
        self.k = k = Kernel(m=r.m._address, d=r.v._address, step=ct.cast(physics.mj_step, P).value, dt=r.dt,
                            depth=r.guides.depth is not None, quiet=1, deep_event=-1, guide_event=-1,
                            R=series.R, RR=series.R**2, ENC=series.ENC, CTRL=series.CTRL, LIMIT=series.LIMIT, STALL=series.STALL,
                            NO_LOAD=series.NO_LOAD, EFFICIENCY=series.EFFICIENCY, COUNT=wrist_drive.COUNT, RATE=wrist_drive.RATE,
                            PWM=wrist_drive.PWM, ALLOW=wrist_drive.ALLOW)
        self.at = ct.addressof(k)
        self.jaws = [self._jaw(k.jaw[n], x) for n, x in enumerate(r.guides.audit.readers)]
        self.parts = [self._guide(k.guide[n], part) for n, part in enumerate(r.guides.parts)]
        k.jaws, k.guides = len(self.jaws), len(self.parts)
        if k.depth:
            k.mm = r.guides.depth["mm"]
        self._wrist(k.wrist)
        r.mon.sample = Sampler(r, self.lib, physics).sample
        if type(r.servo) is joint_servo.JointInstrumented and r.m.nu <= 64:
            r.servo.drive = Driver(r, self.lib).drive

    # --- filling the structures from the live objects -----------------------------------------
    def _jaw(self, a, x):
        m, tag, law, s = self.r.m, x.loop, x.loop.law, x.loop.s
        name = next(k for k, v in self.r.guides.audit.tags.items() if v is x)
        joint = {k: m.joint(name + k) for k in ("input", "l", "r")}
        a.theta, a.omega = joint["input"].qposadr[0], joint["input"].dofadr[0]
        (a.q, a.u), (a.p, a.w) = ((joint[k].qposadr[0], joint[k].dofadr[0]) for k in "lr")
        a.act, a.a, a.c = (m.actuator(name + k).id for k in ("input", "l", "r"))
        a.loss, a.read, a.apply, a.every, a.pending = x.dof, x.poll.read, x.poll.apply, x.poll.every, 0
        for k in ("k", "high", "dead", "play", "drag"):
            setattr(a, k, getattr(law, k))
        for k in ("kp", "speed", "touch", "force", "scale_um"):
            setattr(a, k, getattr(s, k))
        a.opening = s.opening or 0.
        a.friction, a.gain, a.demand, a.goal, a.command = x.plant.friction, x.gain, tag.demand, tag.goal, tag.command
        a.previous, a.sq, a.tick = x.previous, x.sq, x.tick
        out = view(a.out)
        start = {**x.out, **x.poll.note}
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
        keys = [k for k in GUIDE if k in stats]
        out[:] = [math.nan if stats.get(k, 0.) is None else stats.get(k, 0.) for k in GUIDE]
        return stats, a, out, keys

    def _wrist(self, a):
        w, d = self.r.wrist, self.r.wrist.drive
        b = d.poll
        a.every, a.delay, a.slot, a.count, a.room = d.every, b.delay, b.slot, b.count, w.data.shape[1]
        view(a.seq)[:] = b.seq
        for k, x in dict(angle=d.angle, speed=d.speed, ids=d.ids, r=d.r, home=d.home, offset=d.offset, kp=d.kp, kd=d.kd, drag=d.drag,
                         gain=d.gain, goal=d.goal, raw=d.raw).items():
            view(getattr(a, k))[:] = x
        a.audit, a.drive = w.data.ctypes.data, d.data.ctypes.data
        # The reference keeps these as arrays of its own. Here they are windows on the kernel's memory.
        d.goal, d.raw, b.q, b.v, b.skew = (view(x) for x in (a.goal, a.raw, a.q, a.v, a.skew))
        self.target = view(a.target)

    # --- running ------------------------------------------------------------------------------
    def block(self, i, n):
        self.target[:] = self.r.servo.wrist_target
        error = self.lib.block(self.at, i, n)
        self.sync()
        if error:
            raise ArithmeticError(ERRORS[error])

    def sync(self):
        """Bring the Python objects to where the reference would have them after the same steps."""
        k, r = self.k, self.r
        for x, a, out in self.jaws:
            values = out.tolist()
            x.out.update(zip(JAW, values))
            for key in MAYBE:
                if key in x.out and x.out[key] != x.out[key]:
                    x.out[key] = None
            bus = x.poll.note
            x.out["samples"], x.out["probe_samples"], bus["reads"], bus["writes"] = map(int, (values[19], values[20], values[24], values[25]))
            bus["peak_norm"] = values[26]
            loop = x.loop
            x.tick, x.previous, x.sq, x.v, x.force = a.tick, a.previous, a.sq, a.v, a.f
            loop.demand, loop.goal, loop.command = a.demand, int(a.goal), a.command
            x.poll.pending = a.duty if a.pending else None
        for stats, a, out, keys in self.parts:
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

    def __init__(self, robot, lib, physics):
        self.mon, self.lib, s, m, v = robot.mon, lib, robot.servo, robot.m, robot.v
        mon = self.mon
        alias = np.arange(m.ngeom, dtype=np.int32)
        for a, b in mon.pad_alias.items():
            alias[a] = b
        room = max(4096, 4 * m.ngeom)
        flags = {n: np.isin(np.arange(m.ngeom), list(x)).astype(np.uint8) for n, x in (("robot", mon.robot), ("ground", mon.ground))}
        self.keep = keep = dict(alias=alias, allowed=np.zeros((m.ngeom, m.ngeom), np.uint8), pairs=np.zeros((room, 2), np.int32), **flags)
        box = mon.clearance.bounds if mon.clearance is not None else None
        if box is not None:
            keep.update(first=box.ids[0].astype(np.int32), second=box.ids[1].astype(np.int32), ha=np.ascontiguousarray(box.ha),
                        hb=np.ascontiguousarray(box.hb), least=box.least, close=np.zeros(len(box.least), np.int32))
        self.box, self.parts = box, {}
        base = m.body("base").id
        self.k = k = Tick(m=m._address, d=v._address, contact=ct.cast(physics.mj_contactForce, P).value, room=room,
                          npair=0 if box is None else len(box.least), floor=mon.floor, base=base, bad=-1, track=mon.b.d.track,
                          radius=s.d.wheel_radius, hub=s.d.track / 2, hypot=math.hypot(.37, mon.b.d.track / 2),
                          maximum_moment=mon.max_moment, maximum_force=mon.max_force, margin_static=mon.static,
                          actual_limit=s.actual_limit, slip=mon.slip, margin=mon.margin,
                          samples=s.samples, saturated=s.saturated, nominal_saturated=s.nominal_saturated,
                          **{n: x.ctypes.data for n, x in keep.items()})
        k.moment[:] = [x.ctypes.data for x in mon.moments]
        k.force[:] = [x.ctypes.data for x in mon.forces]
        k.wheel[:] = sorted(mon.wheels, key=mon.wheels.get)
        k.wvel[:] = s.wvel.tolist()
        for name, x in dict(ids=s.ids, q=s.q, dof=s.dof, nominal=s.nominal_limit, limit=s.limit, qmin=s.qmin, qmax=s.qmax,
                            peak=s.peak, speed=s.speed, rms=s.rms, loads=mon.loads).items():
            view(getattr(k, name))[:] = x
        s.peak, s.speed, s.rms, mon.loads = (view(x) for x in (k.peak, k.speed, k.rms, k.loads))
        self.at, self.given, self.size = ct.addressof(k), None, 0
        self.forward, self.velocity = v.body("base").xmat.reshape(3, 3)[:, 0], v.qvel[:3]
        self.contact = v

    def allow(self, allowed):
        table = self.keep["allowed"]
        table[:] = 0
        for a, b in allowed:
            table[a, b] = table[b, a] = 1
        self.given, self.size = allowed, len(allowed)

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
        mon, k, s = self.mon, self.k, self.mon.servo
        mon.t, mon.delta = t, delta
        if allowed is not self.given or len(allowed) != self.size:
            self.allow(allowed)
        speed = self.forward @ self.velocity
        need = self.lib.tick(self.at, t, delta, speed, 0)
        if need == SUPPORT:
            view(k.support)[:] = mon.support_loads()
            need = self.lib.tick(self.at, t, delta, speed, 1)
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
        n = self.contact.ncon
        if n > k.room:
            raise ArithmeticError("More contacts than the kernel can list")
        pairs = list(map(tuple, self.keep["pairs"][:n].tolist()))
        mon.flag("collision", bool(need & COLLISION), .02)
        if need & COLLISION and not hasattr(mon, "first_pair"):
            a, b = pairs[k.bad]
            mon.first_pair = mon.m.geom(a).name, mon.m.geom(b).name if b >= 0 else "fabric"
        return pairs


class Driver:
    """``JointInstrumented.drive``. The packet queue, its random stream and numpy's cosine stay in Python."""

    def __init__(self, robot, lib):
        s, z, d = robot.servo, robot.servo.sensor, robot.servo.d
        self.s, self.lib = s, lib
        level = instruments.gravity(d, np.zeros(len(s.ids)))        # cos(0) = 1 leaves the constant itself
        self.k = k = Drive(d=robot.v._address, nu=robot.m.nu, home=z.base_home, track=d.track, radius=d.wheel_radius, rate=d.rate,
                           tau=math.tau, lift=level[0], lever=level[4])
        for name, x in dict(ids=s.ids, q=s.q, wrist=s.wrist_ids, finger=s.fingers, gap_q=s.gap_q, wheel=s.wheel, wq=z.wq, res=z.res,
                            zero=z.zero, qmin=s.qmin, qmax=s.qmax, play=s.play, kp=s.kp, kd=s.kd, max_speed=s.max_speed,
                            scale=z.scale, raw=s.raw, cmd=s.cmd, last=s.last, target=s.wrist_target, err_sq=s.err_sq,
                            max_err=s.max_err).items():
            view(getattr(k, name))[:] = x
        s.raw, s.cmd, s.last, s.wrist_target, s.err_sq, s.max_err = (view(x) for x in (k.raw, k.cmd, k.last, k.target, k.err_sq, k.max_err))
        self.at, self.pitch, self.proposal = ct.addressof(k), view(k.enc)[4::6], view(k.proposal)[:k.nu]

    def grip(self, jaws):
        self.k.jaw[:] = jaws.half_gap, jaws.gain, jaws.limit
        self.k.force[:] = [math.nan if f is None else f for f in jaws.force] or [math.nan] * 4

    def drive(self, goals, base_x=0., base_vel=0., close=None):
        s, k, lib = self.s, self.k, self.lib
        if type(close) is not instruments.Jaws:
            raise TypeError("The compiled drive takes instruments.Jaws")
        s.next += 1 / s.d.rate
        lib.look(self.at)
        goals, pitch = np.array(goals, dtype=float).ravel(), np.cos(self.pitch)
        self.grip(close)
        lib.aim(self.at, goals.ctypes.data, base_x, base_vel, pitch.ctypes.data)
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
        lib.apply(self.at, s.previous.ctypes.data)
