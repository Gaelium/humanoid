"""One try with everything written down that only the simulator can know: where each joint was told to be, where its encoder said it was and where it really was.

The eyes sit between controller and robot (arm.trial.run, wrap) and change nothing. At the last command of every phase, and at the first of "close", they keep

behind_mrad     plan minus encoder, per joint: what the servo leaves (friction, dead zone, weight, delay)
hidden_mrad     encoder minus joint: zero errors and the play that no encoder sees
tip_mm          from where the plan wants the fixed fingertip to where it is, along the closing direction (to the moving finger), the approach and up; the part that the encoders show and the part that they hide
low_mm          lowest point of the fixed and of the moving finger above the real table
load            duty of the six joints
"""
import numpy as np

from arm import player, trial
from arm.robot import TAG

KEEP = ("reach", "+feel table", "back off", "settle", "close", "lift", "carry", "lower", "open")


class Eyes:
    def __init__(self, c, a, _):
        self.c, self.a, self.bus = c, a, a.link.t.bus
        self.kin = trial.kinematics("stock")
        self.hand, self.at, self.phase, self.trace = player.Hand(self.kin), {}, None, None
        self.table = self.bus.scene["errors"]["raise_m"]
        self.rows, self.peak, self.knock = 0, {}, {}

    def __getattr__(self, name):
        return getattr(self.c, name)

    def look(self, q):
        """q: what the plan wants"""
        bus, (dx, dz, _) = self.bus, self.a.spec.notes["finger"]
        true = bus.d.qpos[bus.qa].copy()
        said = bus.angles()

        def tip(x):
            p, R = self.kin.fk(x)
            return p + dx * R[:, 1] + dz * R[:, 0], R
        (want, R), (enc, _), (is_, _) = tip(q), tip(said[:6]), tip(true[:6])
        axes = np.array([R[:, 1], R[:, 0], [0., 0., 1.]])
        o = bus.d.xpos[bus.m.body("object").id]
        return dict(t=round(self.a.clock(), 2), behind_mrad=(1e3 * (q - said[:6])).round(1).tolist(), trim_mrad=(1e3 * (self.a.trim + self.a.shook)).round(1).tolist(), hidden_mrad=(1e3 * (said[:6] - true[:6])).round(1).tolist(),
                    tip_enc_mm=(1e3 * axes @ (enc - want)).round(2).tolist(), tip_hid_mm=(1e3 * axes @ (is_ - enc)).round(2).tolist(),
                    low_mm=[round(1e3 * (x - self.table), 2) for x in self.hand.tips(true[:6], self.kin.jaw.to_open(true[6]))],
                    load=(bus.servo.duty if bus.servo else bus.d.actuator_force[bus.act] / bus.full).round(3).tolist(), jaw_mm=round(1e3 * self.kin.jaw.to_open(true[6]), 2), object_mm=(1e3 * o).round(1).tolist())

    def step(self, reading):
        was = getattr(self.c, "last", None)
        out = self.c.step(reading)
        phase = out.phase if out is not None else "end"
        if phase != self.phase and self.phase is not None and was is not None:
            self.at[self.phase] = self.look(was)
        self.phase = phase
        rows = self.bus.rows
        while self.rows < len(rows):                # hardest press of the hand on table or rack, N, by phase
            self.knock[phase] = max(self.knock.get(phase, 0.), rows[self.rows]["table"])
            self.rows += 1
        load = np.abs(np.r_[reading.load[TAG], reading.jaw_load[TAG]])
        self.peak[phase] = np.maximum(self.peak.get(phase, 0.), load)
        if self.trace is not None and out is not None:
            self.trace.append((reading.t, phase, self.look(self.c.last)))
        return out

    def after(self, a, _):
        if self.phase != "end" and getattr(self.c, "last", None) is not None:
            self.at[self.phase + " (cut)"] = self.look(self.c.last)


def one(test, config, condition, seed, arm, options, trace=False):
    """-> (run/1 record, eyes)"""
    kept = []

    def wrap(c, a, b):
        e = Eyes(c, a, b)
        e.trace = [] if trace else None
        kept.append(e)
        return e
    r = trial.run(test, config, condition, seed, arm=arm, options=options, wrap=wrap)
    return r, kept[0] if kept else None
