"""Fills a calibration folder: the joint check and the touches with torque off, then ramps in free air.

    python -m arm.calibrate joints FOLDER --owner-at-the-switch     each joint turned by hand, and one jaw opening against a ruler
    python -m arm.calibrate touch  FOLDER --owner-at-the-switch     18 touches on the grid sheet, by hand
    python -m arm.calibrate excite FOLDER --owner-at-the-switch     about 3 minutes of slow motion in free air
    python -m arm.fit FOLDER                                        error ranges and the new servo zeros

With --mock both talk to a mock arm instead; its touches are drawn by ``hidden_touches``.
"""
import argparse
import datetime
import json
from pathlib import Path

import numpy as np

from rig import api, play
from . import robot, setup, trial
from .bf import frames
from .bf.arm import ArmKinematics as TouchArm
from .bf.capture import run_touches, write_touch_log
from .bf.grid import GRID_LABELS, recommended_placement, synthetic_touches
from .fit import SIDES, TOOL

LABELS = [p + s for p in GRID_LABELS for s in "LR"]
FRICTION = .1                                   # N m per joint in the mock's model file
# What a rising joint value does, looking from behind the base along the reaching arm. tests/test_arm.py holds this against the model.
TURNS = (("shoulder_pan", "swing the whole arm to the right"), ("shoulder_lift", "raise the upper arm"), ("elbow_flex", "raise the forearm"),
         ("wrist_flex", "tip the hand down"), ("wrist_yaw_joint", "swing the hand to the right"), ("wrist_roll", "turn the hand clockwise about its own length"),
         ("gripper", "close the jaw"))
TURNED = .15                                    # rad a joint must have moved to count
GAP_MM, GAP_RAD, BACK_MM, BACK_TOL_MM = 50., .520, 45.3, 1.5     # tips this far apart by the ruler: joint 7 stands there (stock_jaw.json),
                                                # and 21 mm further back the fingers are that far apart
SPEEDS, SPAN, REPEATS = (.1, .25, .5), .14, 2   # rad/s, rad to each side; below the 1 rad/s goal limit


class Excite:
    """Moves one joint at a time between start - SPAN and start + SPAN, up and down, at three speeds."""

    def __init__(self, spec, home):
        self.home = np.array(home)
        lo, hi = (np.array([getattr(j, k) for j in spec.arms[robot.TAG]]) for k in ("lower", "upper"))
        self.steps = []                         # (phase, goal, speed)
        for j in range(6):
            a, b = self.home.copy(), self.home.copy()
            a[j], b[j] = max(lo[j] + .02, home[j] - SPAN), min(hi[j] - .02, home[j] + SPAN)
            self.steps.append((f"move:{j}", a, .3))
            for v in SPEEDS:
                for n in range(REPEATS):
                    self.steps += [(f"ramp:{j}:{v}:{n}", b, v), (f"ramp:{j}:{-v}:{n}", a, v)]
            self.steps.append((f"move:{j}", self.home, .3))
        self.k, self.q, self.t, self.rest = 0, None, None, 0.
        self.outcome = None

    def step(self, reading):
        if self.q is None:
            if np.abs(reading.q[robot.TAG] - self.home).max() > .1:
                self.outcome = "not at the start pose"
                return None
            self.q, self.t = reading.q[robot.TAG].copy(), reading.t
        dt, self.t = min(reading.t - self.t, .1), reading.t
        phase, goal, v = self.steps[self.k]
        self.q = self.q + np.clip(goal - self.q, -v * dt, v * dt)
        if np.abs(goal - self.q).max() < 1e-9:
            self.rest += dt
            if self.rest > .4:
                self.k, self.rest = self.k + 1, 0.
                if self.k == len(self.steps):
                    self.outcome = "finished"
                    return None
        return api.Command(t=reading.t, q={robot.TAG: self.q}, jaw={robot.TAG: api.Grip(.030)}, phase=phase)


def check_joints(arm, path, ask=input, tell=print):
    """Torque off. The owner turns every joint the way the text says; then sets the fingertips 50 mm apart. -> what was found"""
    pose = lambda: np.r_[arm.look().q[robot.TAG], arm._joint7(arm.raw)]
    rows = []
    for k, (name, way) in enumerate(TURNS):
        ask(f"  {k + 1} of 7. Hold the arm still, then press Enter ")
        a = pose()
        ask(f"     Now {way}, about 15 degrees, only that. Press Enter ")
        d = pose() - a
        ok = bool(d[k] > TURNED and np.abs(np.delete(d, k)).max() < .7 * d[k])
        rows.append(dict(joint=name, asked=way, moved_rad=d.round(3).tolist(), ok=ok))
        tell("     right" if ok else f"     WRONG: servo {arm.ids[k]} read {np.degrees(d[k]):+.0f} degrees; the others {np.degrees(np.delete(d, k)).round().tolist()}")
    ask(f"  Set the inner edges of the fingertips {GAP_MM:.0f} mm apart with a ruler, hold them there, press Enter ")
    arm.look()
    ticks, m = arm.raw[6], arm.mapping[6]
    back = float(ask("     Gap between the fingers 21 mm behind the tips, in mm: "))
    zero = int(round(ticks - m["sign"] * GAP_RAD * m["ticksPerRadian"]))
    jaw = dict(tips_mm=GAP_MM, back_mm=back, expected_back_mm=BACK_MM, ok=abs(back - BACK_MM) <= BACK_TOL_MM, zero_ticks=zero, servo=arm.ids[6])
    tell("     the jaw matches its drawing" if jaw["ok"] else f"     NOT the drawing's jaw ({BACK_MM} +- {BACK_TOL_MM} mm expected). Friction pads on the fingers? The opening table must be redone")
    out = dict(format="arm-joints/1", source=arm.config.source, turns=setup.turns(arm.config.profile), rows=rows, jaw=jaw, ok=jaw["ok"] and all(r["ok"] for r in rows))
    Path(path).write_text(json.dumps(out, indent=1) + "\n")
    return out


def hidden_touches(condition, seed, sheet=None, noise=True):
    """Readings a person would get from an arm with these errors. -> {label: (6,) rad}, true zeros"""
    from .simbus import errors
    sheet = recommended_placement("left")["T_base_S"] if sheet is None else sheet
    where, arm = recommended_placement("left"), TouchArm("left", TOOL)
    zero, play_ = np.array(errors(condition, seed)["zero"][:6]), 1e-3 * condition.get("play_mrad", 0.)
    out, rng = {}, np.random.default_rng([seed, 8])
    for side, sign in SIDES.items():
        q = synthetic_touches(arm, sheet, where["headings_S"], where["tilts"], np.zeros(6), rng if noise else None, ticks_per_rad=None)
        for n, x in zip(GRID_LABELS, q):
            lean = np.sign(arm.jacobian(x).T @ (sheet[:3, :3] @ [sign, 0., 0.]))
            out[n + side] = np.round((x + zero - .5 * play_ * lean) * 651.9) / 651.9
    return out, zero


def excite(arm, home, path):
    log = trial.ArmStream(path, trial.header(arm, "arm.calibrate.Excite"), arm)
    c = Excite(arm.spec, home)
    why = play.run(arm, c, log)
    log.end(arm.reading.t, outcome=c.outcome, stop=why)
    return why, c.outcome


def hidden_arm(folder, condition, seed, place_error=None):
    """The whole calibration of a mock arm whose errors only the caller knows."""
    folder, config = Path(folder), setup.mock_config()
    folder.mkdir(parents=True, exist_ok=True)
    sheet = recommended_placement("left")["T_base_S"]
    if place_error is not None:
        sheet = frames.planar(*place_error, 0.) @ sheet
    q, zero = hidden_touches(condition, seed, sheet)
    write_touch_log(folder / "touches.jsonl", q, config.profile, arm="left", sheet="grid", tool=TOOL.name)
    from .player import home
    q0 = home(trial.kinematics(config.jaw))
    true, _ = trial.scene(dict(object="block", pick="P1", goal="P2", turn=90), condition, seed, sheet)
    arm, bus = trial.direct(config, true, q0)
    try:
        why = excite(arm, q0, folder / "excite.jsonl")
    finally:
        arm.close()
    return why, zero


def job(p):
    """simq entry: calibrate hidden mock arms (p: seeds, condition, excite) and see whether the intervals hold the truth."""
    import tempfile
    from .fit import fit
    inside, rows = {}, []

    def note(key, truth, x):
        inside.setdefault(key, []).append(bool(x["lo"] <= truth <= x["hi"]))
        return [round(truth, 5), round(x["value"], 5), round(x["lo"], 5), round(x["hi"], 5)]
    for seed in p["seeds"]:
        with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
            place = np.random.default_rng([seed, 9]).uniform(-1., 1., 3) * [.01, .01, .05]
            if p.get("excite"):
                why, zero = hidden_arm(tmp, p["condition"], seed, place_error=place)
            else:
                sheet = frames.planar(*place, 0.) @ recommended_placement("left")["T_base_S"]
                q, zero = hidden_touches(p["condition"], seed, sheet)
                why = None
                write_touch_log(Path(tmp) / "touches.jsonl", q, setup.mock_profile(), arm="left", sheet="grid", tool=TOOL.name)
            f = fit(tmp)
        m = f["measured"]
        r = dict(seed=seed, stop=why, ranges=f["ranges"], unknown=f["unknown"], misfit=m["touch"]["misfit"],
                 zero={n: note("zero." + n, zero[k + 1], m["touch"]["zero"][n]) for k, n in enumerate(m["touch"]["zero"])},
                 play=note("play", 1e-3 * p["condition"].get("play_mrad", 0.), m["touch"]["play"]))
        if "servo" in m:
            r["servo"] = m["servo"]
            for n, s in m["servo"].items():
                note("friction." + n, FRICTION, s["friction_N_m"])
                if "load_scale" in s:
                    note("load_scale." + n, 1., s["load_scale"])
        rows.append(r)
    return dict(inside={k: [sum(v), len(v)] for k, v in inside.items()}, rows=rows, condition=p["condition"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("joints", "touch", "excite"))
    ap.add_argument("folder", type=Path)
    ap.add_argument("--owner-at-the-switch", action="store_true")
    ap.add_argument("--url", default="ws://127.0.0.1:8765")
    a = ap.parse_args()
    from .run import aside, owner_arm, watched
    a.folder.mkdir(parents=True, exist_ok=True)
    with owner_arm(a.url, a.owner_at_the_switch) as arm:
        if a.what == "joints":
            arm.connect_only()
            arm.link.set_torque(False)
            print("Torque stays off. Stand behind the base and look along the reaching arm.")
            found = check_joints(arm, a.folder / "joints.json")
            print("All as in the model. Put the path of joints.json into private/arm.json." if found["ok"] else "Not as in the model: the arm stays off. Show the agent joints.json.")
        elif a.what == "touch":
            arm.link.connect_bus(arm.config.port, arm.config.profile["defaultBaudRate"], arm.ids, arm.config.profile["busProtocol"])
            print("Torque stays off. Reach each cross moving LEFT (labels ending in L) or RIGHT (R) and stop on it without backing up.")
            n = run_touches(arm.link, arm.config.profile, LABELS, a.folder / "touches.jsonl", arm=arm.config.side, sheet="grid", tool=TOOL.name)
            print(f"{n} of {len(LABELS)} touches, {datetime.date.today()}")
        else:
            from .player import home
            q0, path = home(arm.kin[robot.TAG]), a.folder / "excite.jsonl"
            c = Excite(arm.spec, q0)
            why = watched(arm, c, q0, path, controller="arm.calibrate.Excite")
            if (why, c.outcome) != ("done", "finished"):
                aside(path)                         # half a log is not for the fit
            print(f"Stopped: {why}, {c.outcome}." + ("" if path.exists() else " Run it again."))


if __name__ == "__main__":
    main()
