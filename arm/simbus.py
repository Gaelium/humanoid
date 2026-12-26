"""A servo bus whose servos drive a simulated arm: table, object and rack answer through load and jaw opening.

It is robot-sim's MockBus (its fault file, event log and hang are inherited) with MuJoCo in place of the
easing motion. Every bus call first integrates the model up to ``clock``, so the motion between two calls does
not depend on how often anyone reads. These faults are added to the four of MockBus:

    {"readback": {"5": 1500}}   servo 5 reads 1500 ticks away from where it is
    {"mute": [3]}               servo 3 does not answer (the Feetech driver leaves such a servo out of the list, and cannot say
                                whether it took a torque-off)
    {"deaf": true}              goals are taken but nothing moves towards them
    {"stuck": [2]}              the encoder of servo 2 stands still, for whoever reads it and for the servo itself
    {"unloaded": true}          every servo reports load 0
    {"volts": 7.0}              the supply sags
    {"restart": [2]}            servo 2 has restarted: no torque, and torque limit, acceleration and speed cap forgotten
    {"scaled": 0.5}             every load reading is half of what it should be; {"scaled": {"3": 0.5}} that of servo 3 only
    {"same": true}              every load reading stays at the value it has now
    {"cold": [3]}               servo 3 says 0 degrees Celsius
    {"every": 3}                whatever else is wrong with the readings shows in every third one only

``hand``: a person who holds the arm where it is while it has no torque. "start": until torque first comes on. Without one it falls, as the real arm does.

What the servos do with a goal, how load is reported, and all friction are priors: datasheet stall torque,
the bridge's 0.6 torque limit, the acceleration register's nominal ramp, bimanual-fold's gains. Real logs
replace them (arm/fit.py). ``scene`` also carries the injected errors, which only the scorer may know.

There are two models of a servo. Without ``gain`` it is the one above, stiffer than any published measurement. With ``gain``, the P value in the servos'
memory, it is ``Published`` below. The sources stand there and in arm/sources.json under "servo loop".
"""
from collections import deque
from dataclasses import dataclass
import json
from math import atan, cos, pi, sin, tan
import time

import mujoco as mj
import numpy as np

from .bridge.drivers import ServoReading, Unconfirmed
from .bridge.drivers.mock import MockBus
from .kin import JOINTS, MODELS, servos
from .link import DUTY
from .player import SIZES

DT = .002
ACCEL = 7.7             # rad/s^2, register value 50 at about 100 steps/s^2 per unit
SPEED = dict(STS3095=3.66, STS3215=4.71)    # rad/s without load, models/servos.json
PINION = .0125          # m of rack per radian, bimanual-fold hardware/gripper
OBJECTS = {             # mass kg and friction of the nominal articles (robot/home_layout.py); sizes: arm/player.py
    "block": dict(mass=.070, mu=.40),
    "spoon": dict(mass=.040, mu=.30),
    "plate": dict(mass=.250, mu=.30),
}
KEYS = ("pos_mm", "low_mm", "zero_mrad", "play_mrad", "mu_scale")
GEARS = dict(gain=0., big_Nm=14., gear_load=.2, gear_mrad=4., dead_ticks=1.)       # see Published. gain 0: the older model, and the others mean nothing
MORE = dict(delay_ms=0., load_noise=.008, friction_scale=1., jaw_zero_mrad=0., roll_mrad=0., read_ms=18., **GEARS)      # of this arm only, with the mock's defaults: time
#   a servo takes to act on a goal, noise of its load reading (share of full scale), joint friction, servo 7's zero error, what the wrist roll's
#   zero is off beyond that of the other joints, since the touches cannot show it, and what one reading of all seven servos takes


def errors(condition, seed, arm=None):
    """One draw of the injected errors, the way score/error_injection.py draws them: the direction of the scene
    offset by ``seed`` (one per try), the zero errors by ``arm`` (one per arm; an arm keeps them for all its tries).
    A condition may name its six zeros itself, in radians, as "zero"."""
    a = np.random.default_rng([seed, 4]).uniform(0., 2 * pi)
    unit = np.random.default_rng([seed if arm is None else arm, 6]).uniform(-1., 1., 6)
    more = {k: float(condition.get(k, v)) for k, v in MORE.items()}
    zero = [*map(float, condition.get("zero", condition.get("zero_mrad", 0.) * 1e-3 * unit)), more["jaw_zero_mrad"] * 1e-3]
    zero[5] += more["roll_mrad"] * 1e-3
    return dict(dx=condition.get("pos_mm", 0.) * 1e-3 * cos(a), dy=condition.get("pos_mm", 0.) * 1e-3 * sin(a),
                raise_m=condition.get("low_mm", 0.) * 1e-3, zero=zero,
                play=condition.get("play_mrad", 0.) * 1e-3, mu=condition.get("mu_scale", 1.),
                delay=more["delay_ms"] * 1e-3, noise=more["load_noise"], friction=more["friction_scale"], read=more["read_ms"] * 1e-3, gears={k: more[k] for k in GEARS})


def quat(z, x=0.):
    return f"{cos(z / 2) * cos(x / 2):.9g} {cos(z / 2) * sin(x / 2):.9g} {sin(z / 2) * sin(x / 2):.9g} {sin(z / 2) * cos(x / 2):.9g}"


def article(kind, size, x, y, yaw, z, mu):
    o = OBJECTS[kind]
    a, b, h = size[:3]
    # stiff contacts: with MuJoCo's default the light objects sink up to 5 mm into a finger that holds them with 8 N
    law = f'friction="{o["mu"] * mu:.5g} .003 .0001" priority="1" condim="4" solref=".004 1" solimp=".95 .99 .0005"'
    if kind == "block":
        body = f'<geom name="o0" type="box" size="{a / 2} {b / 2} {h / 2}" mass="{o["mass"]}" {law}/>'
        return f'<body name="object" pos="{x} {y} {z + h / 2}" quat="{quat(yaw)}"><freejoint/>{body}</body>'
    if kind == "spoon":
        body = (f'<geom name="o0" type="box" size="{.4 * a} {b / 2} {h / 2}" mass="{.6 * o["mass"]}" {law}/>'
                f'<geom name="o1" type="ellipsoid" pos="{.375 * a} 0 {.3 * h}" size="{.15 * a} {1.3 * b} {.8 * h}" mass="{.4 * o["mass"]}" {law}/>')
        return f'<body name="object" pos="{x} {y} {z + h / 2}" quat="{quat(yaw)}"><freejoint/>{body}</body>'
    # Plate standing on its edge: local z is the plate's axis and points at the arm (heading yaw), local y is up.
    a, h, foot, t = size
    r, rb = a / 2, foot / 2
    beta, n = atan(h / (r - rb)), 24
    parts = [f'<geom name="o0" type="cylinder" size="{rb} {t / 2}" mass="{.4 * o["mass"]}" {law}/>']
    length = (r - rb) / cos(beta)
    for i in range(n):
        f = 2 * pi * (i + .5) / n
        m = (r + rb) / 2
        R = np.column_stack([[cos(f) * cos(beta), sin(f) * cos(beta), sin(beta)], [-sin(f), cos(f), 0.],
                             [-cos(f) * sin(beta), -sin(f) * sin(beta), cos(beta)]])
        q = np.zeros(4)
        mj.mju_mat2Quat(q, R.ravel())
        parts.append(f'<geom name="o{i + 1}" type="box" pos="{m * cos(f):.7g} {m * sin(f):.7g} {h / 2:.7g}" quat="{" ".join(f"{v:.9g}" for v in q)}" '
                     f'size="{length / 2:.7g} {r * tan(pi / n):.7g} {t / 2:.7g}" mass="{.6 * o["mass"] / n}" {law}/>')
    c, s = cos(yaw), sin(yaw)                       # columns: local x sideways, y up, z along the heading
    q = np.zeros(4)
    mj.mju_mat2Quat(q, np.column_stack([[-s, c, 0.], [0., 0., 1.], [c, s, 0.]]).ravel())
    return f'<body name="object" pos="{x} {y} {z + r + .0005}" quat="{" ".join(f"{v:.9g}" for v in q)}"><freejoint/>{"".join(parts)}</body>'


def rack(size, x, y, yaw, z):
    """Slot that keeps the plate upright: two rails, 70 mm high, 1.5 mm wider apart than the plate is deep."""
    c, s = cos(yaw), sin(yaw)
    out = ""
    _, h, _, wall = size
    half = .5 * (h + wall + .0015) + .004
    for i, d in enumerate((.5 * h + half, .5 * h - half)):
        out += (f'<geom name="rack{i}" type="box" pos="{x + d * c} {y + d * s} {z + .035}" quat="{quat(yaw)}" size=".004 .05 .035" '
                f'rgba=".5 .5 .5 1"/>')
    return out


def scene_xml(jaw, scene):
    base = (MODELS / f"{jaw}.xml").read_text()
    e = scene["errors"]
    x, y, yaw = scene["pick"]
    size = scene.get("size") or SIZES[scene["object"]]
    x, y, z = x + e["dx"], y + e["dy"], e["raise_m"]
    world = f'<geom name="table" type="box" size=".6 .6 .02" pos="0 -.2 {z - .02}" friction=".5 .005 .0001"/>' + article(
        scene["object"], size, x, y, yaw, z, e["mu"])
    if scene["object"] == "plate":
        world += rack(size, x, y, yaw, z)
    head = f'<option timestep="{DT}" cone="elliptic" impratio="10"><flag multiccd="enable"/></option><size njmax="800" nconmax="200"/>'
    base = base.replace('<compiler angle="radian" />', '<compiler angle="radian" />' + head).replace('<compiler angle="radian"/>', '<compiler angle="radian"/>' + head)
    if head not in base:
        raise ValueError("model file without the expected compiler line")
    return base.replace("</worldbody>", world + "</worldbody>")


class Published:
    """Seven servos as far as anybody has measured them (sources and what is a guess: arm/sources.json, "servo loop"). The encoder sits on the output shaft; between it and the motor lies the play of the gears.
    The motor gets a share of the full voltage, the duty: ``per_rad`` for every radian that the encoder is off beyond the dead zone, and START on top. That duty is what a servo reports as its load.
    The motor turns against its own back EMF and against dry friction, which grows with what the gears carry.

    gain            P value in the servo's memory. 32 from the factory; the software of the arm's kit writes 16
    big_Nm          torque of an STS3095 at full duty. Nobody has published it: from the stall torque of its data sheet, 9.3, to 2.2 times that, as measured for the STS3215
    friction        dry friction without load (friction_scale), in shares of 0.17 N m for the small servos, and as much more for the large ones as they are stronger
    gear_load       dry friction per N m that the motor gives and per N m that the gears pass on
    gear_mrad       play between motor and encoder
    dead_ticks      dead zone to each side"""
    SMALL, FRICTION, START, SPEED, MOTOR = 6.5, .17, .016, 4.9, .0234      # N m at full duty and N m of an STS3215; share of full duty; rad/s without load; kg m^2 of its motor, seen from the output
    SPRING, DAMPER = 600., 2.                   # N m/rad, N m s/rad of the gears once they touch: as stiff as a step of 2 ms allows

    def __init__(self, big, friction, gain, big_Nm, gear_load, gear_mrad, dead_ticks):
        self.gain, self.full = gain, np.where(big, big_Nm, self.SMALL)
        self.per_rad, self.dead, self.play = .178 * gain, dead_ticks / 651.9, gear_mrad * 1e-3
        self.dry, self.carried, self.brake = friction * self.FRICTION * self.full / self.SMALL, gear_load, self.full / self.SPEED
        self.inertia = self.MOTOR * self.full / self.SMALL
        self.at, self.rate, self.duty = None, np.zeros(7), np.zeros(7)

    def torque(self, off, q, speed, limit, on):
        """One step. off: set point minus encoder; q, speed: of the output shafts; limit: most duty, 0 for a servo without torque -> N m on the output shafts"""
        self.at = q.copy() if self.at is None else q + np.clip(self.at - q, -.02 - self.play / 2., .02 + self.play / 2.)
        e = np.sign(off) * np.maximum(np.abs(np.round(off * 651.9) / 651.9) - self.dead, 0.)
        self.duty = np.clip(self.per_rad * e + self.START * np.sign(e), -limit, limit)
        x = self.at - q
        over = x - np.clip(x, -self.play / 2., self.play / 2.)
        out = np.sign(over) * np.maximum(self.SPRING * np.abs(over) + self.DAMPER * np.sign(over) * (self.rate - speed), 0.)
        push = self.full * self.duty
        free = self.rate + DT / self.inertia * (push - self.brake * self.rate * on - out)
        self.rate = np.sign(free) * np.maximum(np.abs(free) - DT / self.inertia * (self.dry + self.carried * (np.abs(push) + np.abs(out))), 0.)
        self.at += DT * self.rate
        return out


@dataclass
class SimBus(MockBus):
    jaw: str = "stock"
    scene: dict = None
    profile: dict = None
    start: tuple = None                             # joint pose at power-on, 7 values
    truth: str | None = None                        # scorer's log: object pose and contacts, 20 per second
    clock: object = time.monotonic
    hand: object = False                            # somebody supports the arm whenever it is limp

    def __post_init__(self):
        self.m = m = mj.MjModel.from_xml_string(scene_xml(self.jaw, self.scene))
        self.d = d = mj.MjData(m)
        names = (*JOINTS, "gripper")
        self.map = {j["servoId"]: (names.index(j["jointName"].split("_", 1)[1]), j) for j in self.profile["joints"]}
        self.qa = np.array([m.joint(n).qposadr[0] for n in names])
        self.act = np.array([m.actuator(n).id for n in names])
        stall = servos()
        self.full = np.array([stall[n] for n in names])
        speed = [SPEED[self.map[i][1]["servoModel"]] for i in sorted(self.map, key=lambda i: self.map[i][0])]
        accel = np.full(7, ACCEL)
        if self.jaw == "parallel48":
            self.full[6] /= PINION
            speed[6] *= PINION
            accel[6] *= PINION
        self.speed, self.accel = np.array(speed), accel
        e = self.scene["errors"]
        self.zero, self.play = np.array(e["zero"]), np.r_[np.full(6, e["play"]), 0.]
        self.lag, self.loud, self.coming = e["delay"], e["noise"], deque()
        self.slow = e.get("read", 0.) if self.clock is time.monotonic else 0.        # on made-up time arm.link.Direct charges it
        self.dof = np.array([m.joint(n).dofadr[0] for n in names])
        m.dof_frictionloss[self.dof] *= e["friction"]
        for n, x in json.loads((MODELS / "joint-limits.json").read_text())["joints"].items():       # where the printed parts meet
            lo, hi = x["mechanical_stop_rad"]
            m.jnt_limited[m.joint(n).id], m.jnt_range[m.joint(n).id] = 1, (-pi if lo is None else lo, pi if hi is None else hi)
        self.side = np.zeros(7)
        self.noise = np.random.default_rng([self.scene["seed"], 5])
        d.qpos[self.qa] = np.asarray(self.start) - self.zero
        mj.mj_forward(m, d)
        self.point = np.asarray(self.start, dtype=float).copy()     # the servo's own ramped set point
        self.rate = np.zeros(7)
        self.goal = self.point.copy()
        self.limit = np.full(7, 1.)                 # as after power-on: the bridge sets all three
        self.cap, self.ramp = np.zeros(7, int), np.zeros(7, int)
        self.live = np.ones(7, bool)                # False: restarted since torque came on
        self.held_at = None
        self.heat = np.full(7, 30.)
        self.t0, self.n, self.next_truth = None, 0, 0.
        self.rows = deque()
        body = m.geom_bodyid
        obj, moving = m.body("object").id, m.body("Moving_Jaw").id
        self.knock = self.hard = 0.         # peaks since the last row, over every step: force of the hand on table or rack, and true load of the hardest pushing servo, share of full scale
        self.kind = np.array(["o" if body[g] == obj else "t" if m.geom(g).name[:4] in ("tabl", "rack") else
                              "m" if body[g] == moving else "f" for g in range(m.ngeom)])
        hand = np.isin(self.kind, ("f", "m"))
        self.presses = np.outer(hand, self.kind == "t") | np.outer(self.kind == "t", hand)
        self.servo = None
        if e.get("gears", GEARS)["gain"]:
            if self.jaw != "stock":
                raise ValueError("the published servos are for the hinge jaw")
            self.servo = Published(self.full > 5., e["friction"], **e["gears"])
            m.actuator_gainprm[self.act, 0], m.actuator_biasprm[self.act] = 1., 0.
            m.actuator_forcelimited[self.act], m.dof_frictionloss[self.dof], m.dof_armature[self.dof] = 0, 0., .01      # what the servo model holds itself. The rest of the joint's inertia: a guess
        self.power(False)

    # --- physics ---------------------------------------------------------------------------
    def power(self, on):
        self.on = on
        self.hand = self.hand if self.hand is True or not on else False
        span = self.full * self.limit * self.live if on else np.zeros(7)
        self.most = self.limit * self.live if on else np.zeros(7)
        self.m.actuator_forcerange[self.act] = np.stack([-span, span], 1)
        self.held_at = None

    def limits(self):
        """Speed and acceleration of the set points: the servo's own, or the caps that were written to it. 0 is no cap."""
        turn = 1. if self.jaw == "stock" else np.r_[np.ones(6), PINION]
        speed = np.where(self.cap > 0, np.minimum(self.speed, self.cap / 651.9 * turn), self.speed)
        return speed, np.where(self.ramp > 0, np.minimum(self.accel, self.ramp * ACCEL / 50. * turn), 5. * self.accel)

    def advance(self):
        now = self.clock()
        if self.t0 is None:
            self.t0 = now
        steps = int((now - self.t0) / DT) - self.n
        m, d = self.m, self.d
        speed, accel = self.limits()
        for _ in range(max(0, steps)):
            while self.coming and self.coming[0][0] <= self.t0 + self.n * DT:
                self.goal = self.coming.popleft()[1]
            if self.on:
                gap = self.goal - self.point
                want = np.sign(gap) * np.minimum(speed, np.sqrt(2. * accel * np.abs(gap)))
                self.rate += np.clip(want - self.rate, -accel * DT, accel * DT)
                move = self.rate * DT
                for k in self.stuck if self.servo is None else ():       # it sees no progress, so it goes on at the speed it may: the set point runs away
                    move[k] = np.sign(self.goal[k] - self.stuck[k]) * speed[k] * DT if abs(self.goal[k] - self.stuck[k]) > .002 else 0.
                    gap[k] = move[k]
                self.point += np.where(np.abs(move) > np.abs(gap), gap, move)
            force = d.actuator_force[self.act] / self.full
            self.side += .05 * (np.clip(force / .02, -1., 1.) - self.side)      # which flank of the gear play carries
            if self.servo is None:
                d.ctrl[self.act] = self.point - self.zero - .5 * self.play * self.side
            else:
                seen = self.angles()
                for k, x in self.stuck.items():
                    seen[k] = x
                d.ctrl[self.act] = self.servo.torque(self.point - seen, d.qpos[self.qa], d.qvel[self.dof], self.most, self.most > 0.)
                force = self.servo.duty
            self.hard = max(self.hard, float(np.abs(force).max()))
            limp = ~self.live if self.on else np.ones(7, bool)
            if self.hand and limp.any():
                self.held_at = d.qpos[self.qa].copy() if self.held_at is None else self.held_at
                d.qfrc_applied[self.dof] = limp * (d.qfrc_bias[self.dof] + m.dof_M0[self.dof] * (1600. * (self.held_at - d.qpos[self.qa]) - 80. * d.qvel[self.dof]))
            else:
                d.qfrc_applied[self.dof] = 0.
            mj.mj_step(m, d)
            if d.ncon and self.presses[(g := d.contact.geom)[:, 0], g[:, 1]].any():
                self.knock = max(self.knock, self.forces()["table"])
            self.heat += DT / 300. * (30. + 60. * (force / .6) ** 2 - self.heat)
            self.n += 1
            if d.time >= self.next_truth:
                self.next_truth += .05
                self.watch()

    def forces(self):
        """Normal forces now, N: each finger on the object, table and rack on the object, hand on table and rack."""
        m, d = self.m, self.d
        hit = dict(fixed=0., moving=0., support=0., table=0.)
        f = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            pair = "".join(sorted(self.kind[[c.geom1, c.geom2]]))
            name = {"fo": "fixed", "mo": "moving", "ot": "support", "ft": "table", "mt": "table"}.get(pair)
            if name:
                mj.mj_contactForce(m, d, i, f)
                hit[name] += float(f[0])
        return hit

    def watch(self):
        """What happened, for the scorer. "table" is the peak since the row before, so that no short knock is missed."""
        m, d = self.m, self.d
        hit = dict(self.forces(), table=float(self.knock), load=self.hard)
        self.knock = self.hard = 0.
        b = m.body("object").id
        row = dict(t=self.t0 + d.time, p=d.xpos[b].round(5).tolist(), up=d.xmat[b].reshape(3, 3)[2].round(4).tolist(),
                   x=d.xmat[b].reshape(3, 3)[:, 0].round(4).tolist(), on=self.on, **{k: round(v, 2) for k, v in hit.items()})
        self.rows.append(row)
        if self.truth:
            with open(self.truth, "a") as fh:
                fh.write(json.dumps(row) + "\n")

    def angles(self):
        return self.d.qpos[self.qa] + self.zero + .5 * self.play * self.side

    # --- bus -------------------------------------------------------------------------------
    def _poll_fault_file(self):
        old = self._fault_file_mtime
        super()._poll_fault_file()
        if self.fault_file and self._fault_file_mtime != old:
            with open(self.fault_file) as fh:
                extra = json.load(fh)
            self.shift = {int(k): v for k, v in extra.get("readback", {}).items()}
            self.mute, self.deaf = set(extra.get("mute", ())), bool(extra.get("deaf"))
            self.unloaded, self.volts = bool(extra.get("unloaded")), extra.get("volts")
            self.scaled, self.same, self.cold, self.every = extra.get("scaled", 1.), bool(extra.get("same")), set(extra.get("cold", ())), extra.get("every", 1)
            self.scaled = {int(k): v for k, v in self.scaled.items()} if isinstance(self.scaled, dict) else self.scaled
            self.stick(extra.get("stuck", ()))
            for sid in extra.get("restart", ()):
                self.restart(sid)
            if {*extra} - {"thermal", "overload", "buserror", "hang"}:
                self._log("fault", faults=extra)

    mute, shift, deaf, unloaded, volts, stuck = frozenset(), {}, False, False, None, {}
    scaled, same, cold, every, asked, kept = 1., False, frozenset(), 1, 0, None

    def stick(self, ids):
        q = self.angles()
        self.stuck = {self.map[int(sid)][0]: float(q[self.map[int(sid)][0]]) for sid in ids}

    def restart(self, sid):
        k = self.map[int(sid)][0]
        self.limit[k], self.cap[k], self.ramp[k], self.live[k] = 1., 0, 0, False
        self.power(self.on)

    def _bus_call(self, op):
        super()._bus_call(op)
        self.advance()

    def close(self):
        super().close()
        self.power(False)

    def read_positions(self, ids):
        wait = .5 * self.slow * len(ids or self._ids) / 7.
        time.sleep(wait)
        self._bus_call("read_positions")
        q = self.angles()
        load = (self.d.actuator_force[self.act] / self.full if self.servo is None else self.servo.duty) + self.noise.normal(0., self.loud, 7)
        self.kept = (load if self.kept is None else self.kept) if self.same else None
        self.asked += len(ids or self._ids) > 1             # the bridge's own watch asks one servo at a time
        wrong, out = self.asked % self.every == 0, []
        for sid in ids or self._ids:
            if wrong and sid in self.mute:
                continue
            k, j = self.map[sid]
            ticks = (round(j["zeroOffsetTicks"] + j["sign"] * self.stuck.get(k, q[k]) * j["ticksPerRadian"]) + self.shift.get(sid, 0)) % 4096       # one turn, then from 0 again
            said = 0. if wrong and self.unloaded else (load if self.kept is None else self.kept)[k] * ((self.scaled.get(sid, 1.) if isinstance(self.scaled, dict) else self.scaled) if wrong else 1.)
            out.append(ServoReading(id=sid, ticks=ticks, load=1. if wrong and self._faulted("overload", sid) else round(float(said) * j["sign"], 3),
                                    temperature=0 if wrong and sid in self.cold else 90 if wrong and self._faulted("thermal", sid) else int(round(self.heat[k])),
                                    voltage=round(12. - .6 * float(np.abs(load).sum()), 1) if self.volts is None or not wrong else self.volts,
                                    torque=bool(self.on and self.live[k]), limit=round(float(self.limit[k]), 3), acceleration=int(self.ramp[k]), speed=int(self.cap[k])))
        time.sleep(wait)
        return out

    def write_positions(self, targets):
        super().write_positions(targets)            # keeps the event log and the faults
        if self.deaf:
            return
        goal = (self.coming[-1][1] if self.coming else self.goal).copy()
        for sid, ticks in targets.items():
            k, j = self.map[sid]
            goal[k] = (ticks - j["zeroOffsetTicks"]) / (j["sign"] * j["ticksPerRadian"])
        self.coming.append((self.clock() + self.lag, goal))

    def read_loop(self, ids):
        """P, D, I and the two dead zones. The older model has none: here the P that would make a servo as stiff as it is"""
        self._bus_call("read_loop")
        p = np.full(7, self.servo.gain) if self.servo else self.m.actuator_gainprm[self.act, 0] / self.full / DUTY
        dead = int(self.scene["errors"]["gears"]["dead_ticks"]) if self.servo else 0
        return {sid: (round(float(p[self.map[sid][0]]), 3), 32, 0, dead, dead) for sid in ids or self._ids}

    def set_torque(self, enable, ids):
        super().set_torque(enable, ids)
        if enable and not self.on:
            self.point = self.angles().copy()
            self.rate[:] = 0.
            self.live[:] = True
        self.power(bool(enable))
        if self.mute:                               # the packet for all servos reached them, but these cannot say so
            if enable:
                super().set_torque(False, ids)
                self.power(False)
            raise Unconfirmed(f"torque {'on' if enable else 'off'} not confirmed by servos {sorted(self.mute)}")

    def set_torque_limit(self, fraction, ids):
        self._bus_call("set_torque_limit")
        self.limit[:] = float(fraction)
        self.power(self.on)

    def set_acceleration(self, value, ids):
        super().set_acceleration(value, ids)
        self.ramp[:] = int(value)

    def set_goal_speed(self, value, ids):
        super().set_goal_speed(value, ids)
        self.cap[:] = int(value)


def bus_from(spec, **kw):
    """``spec``: dict(jaw, scene, profile, start[, hand]), as arm/trial.py writes it for the mock process."""
    return SimBus(jaw=spec["jaw"], scene=spec["scene"], profile=spec["profile"], start=tuple(spec["start"]), hand=spec.get("hand", False), **kw)
