"""Fills a calibration folder: the joint check and the touches with torque off, then ramps in free air.

    python -m arm.calibrate joints FOLDER --owner-at-the-switch     each joint turned by hand, and known poses that give the first zeros
    python -m arm.calibrate touch  FOLDER --owner-at-the-switch     18 touches on the grid sheet, by hand
    python -m arm.fit FOLDER                                        error ranges and the final servo zeros
    python -m arm.calibrate excite FOLDER --owner-at-the-switch     the weighing and about 4 minutes of slow motion in free air, before the forecast

Each step may be broken off and started again in the same folder: touches go on where they stopped, the other two begin anew. The slow motion only after
a stop by the owner's own key: after any other stop its last line says to switch the arm off and to ask the agent.
With --mock the same questions are asked about a mock arm that somebody seems to move as told. Nothing real is needed for that.
"""
import argparse
from contextlib import contextmanager
import datetime
import itertools
import json
from pathlib import Path
import time

import numpy as np
from scipy.optimize import least_squares

from rig import api, play, record
from . import kin as K, link, robot, setup, simbus, trial
from .bf import frames
from .bf.arm import ArmKinematics as TouchArm, offsets_to_zero_ticks
from .bf.capture import TOUCH_FORMAT, capture_touch, load_touches, write_touch_header, write_touch_log
from .bf.grid import GRID_LABELS, recommended_placement, synthetic_touches
from .bf.servo_log import mapping_from_profile, ticks_to_rad
from .fit import SIDES, TOOL, first_zeros

LABELS = [p + s for p in GRID_LABELS for s in "LR"]
FRICTION = .1                                   # N m per joint in the mock's model file
TURNED = .15                                    # rad a joint must have moved to count
TIPS_MM, BACK_MM, BACK_TOL_MM = 50., 45.3, 1.5  # with the tips this far apart by the ruler, 21 mm further back the fingers are that far apart
TIPS_TOL_MM = 2.5                               # between the ruler and the opening that servo 7's reading gives once its zero is taken with the tips touching
PLACES = (("about 300 mm in front of the turning axis, the hand steep", False), ("at the same place, the hand as flat as it goes", True),
          ("about 400 mm in front of the turning axis, the hand steep", False), ("at the same place, the hand as flat as it goes", True))      # True: both tips, the jaw wide open, which shows the roll of the hand
WIDE_MM = 80.
MISS_MM = 6.                                    # that a fingertip may miss the table by in the best explanation of all poses
STILL = "left"                                  # where the finger that does not move is then, seen from behind the base. tests/test_arm.py holds it against the model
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


def number(ask, text):
    """Asks until the answer is a number. A decimal comma is one too."""
    while True:
        try:
            return float(ask(text).strip().replace(",", "."))
        except ValueError:
            text = "     That was no number. In mm, for example 45.3: "


def check_joints(arm, path, ask=input, tell=print):
    """Torque off. The owner turns every joint the way the text says, then brings the arm to poses that are known: the jaw against a ruler,
    the fingertips on the table, the arm straight ahead. They give the servo zeros to about 3 degrees, enough to begin the touches with, in
    profile-0.json beside ``path``. The ticks of the poses are kept, so that setup.guard_motion can ask any later profile where it believes the
    arm was. -> what was found"""
    pose = lambda: np.r_[arm.look().q[robot.TAG], arm._joint7(arm.raw)]
    rows = []
    tell(f"  The bridge reads the servos in its {arm.link.bridge.get('reading')} way.")
    for k, name in enumerate((*K.JOINTS, "gripper")):
        way = K.WAYS[name][0]
        while True:
            ask(f"  {k + 1} of 7. Hold the arm still, then press Enter ")
            a = pose()
            ask(f"     Now {way}, about 15 degrees, only that. Press Enter ")
            d = (pose() - a + np.pi) % (2. * np.pi) - np.pi      # a servo whose scale ends here goes on at its other end
            ok = bool(d[k] > TURNED and np.abs(np.delete(d, k)).max() < .7 * d[k])
            tell("     right" if ok else f"     WRONG: servo {arm.ids[k]} read {np.degrees(d[k]):+.0f} degrees; the others {np.degrees(np.delete(d, k)).round().tolist()}")
            if ok or ask("     Enter to do this joint again, n if it really turns the other way ").strip().lower() == "n":
                break
        rows.append(dict(joint=name, asked=way, moved_rad=d.round(3).tolist(), ok=ok))

    def ticks(text):
        ask(text)
        arm.look()
        return list(map(int, arm.raw))
    m = arm.mapping[6]
    touching = ticks("  Close the jaw by hand until the two fingertips just touch, hold it there, press Enter ")[6]
    apart = ticks(f"  Set the inner edges of the fingertips {TIPS_MM:.0f} mm apart with a ruler, hold them there, press Enter ")[6]
    back = number(ask, "     Gap between the fingers 21 mm behind the tips, in mm: ")
    zero = int(round(touching - m["sign"] * K.CLOSED * m["ticksPerRadian"]))
    tips = K.tip_gap(m["sign"] * (apart - zero) / m["ticksPerRadian"])
    jaw = dict(back_mm=back, expected_back_mm=BACK_MM, tips_mm=TIPS_MM, tips_by_servo_mm=round(tips, 1), touching_ticks=touching, zero_ticks=zero, servo=arm.ids[6],
               ok=abs(back - BACK_MM) <= BACK_TOL_MM and abs(tips - TIPS_MM) <= TIPS_TOL_MM)
    tell("     the jaw matches its drawing" if jaw["ok"] else f"     NOT the drawing's jaw: 21 mm behind the tips {back} mm (expected {BACK_MM} +- {BACK_TOL_MM}), and from touching to "
         f"{TIPS_MM:.0f} mm servo 7 turned as for {tips:.1f} mm. Friction pads on the fingers? Then the opening table must be redone")
    poses = dict(table=[[ticks((f"  Open the jaw wide, about {WIDE_MM:.0f} mm, and stand BOTH fingertips on the bare table, {p}" if both else f"  Close the jaw and stand the fingertips on the bare table, {p}")
                               + ". Hold still, press Enter "), both] for p, both in PLACES],
                 straight=ticks(f"  Point the arm straight ahead over the middle of its base, forearm and hand in one straight line, both fingers level side by side, the one that stays still on your {STILL}. "
                                "Hold still, press Enter "),
                 touching=touching)
    angles = lambda raw: [float(ticks_to_rad(x, k)) for x, k in zip(raw, arm.mapping)]
    zeroed = lambda raw: K.jaw_map("stock").to_open(m["sign"] * (raw[6] - zero) / m["ticksPerRadian"])
    found, miss = first_zeros([(angles(raw), max(0., zeroed(raw)), both) for raw, both in poses["table"]], angles(poses["straight"]), arm.kin[robot.TAG])
    profile = json.loads(json.dumps(arm.config.profile))
    names = [j["jointName"] for j in profile["joints"]]
    put = dict(offsets_to_zero_ticks(profile, names[:6], [-found[n]["value"] for n in K.JOINTS]), **{names[6]: zero})
    for j in profile["joints"]:
        j.update(zeroOffsetTicks=put[j["jointName"]], homingOffsetRef=arm.offsets.get(j["servoId"]))
    profile.update(calibrated=True, zerosFrom="joint check")
    # A horn that sits elsewhere than in the drawing moves the end of its servo's scale. Where that end comes to lie inside the drawing's range, this arm gets a
    # narrower one: robot.spec_for and the planner take it from the profile. Only an end inside what the tests need is a reason to stop.
    ends, own = K.short(profile), {}
    for k, name in enumerate(K.JOINTS):
        if np.abs(K.span(profile)[k] - K.limits()[k]).max() > 1e-9:
            own[str(arm.ids[k])] = np.degrees(K.span(profile)[k]).round(1).tolist()
            if arm.ids[k] not in ends and np.degrees(np.abs(K.span(profile)[k] - K.limits()[k]).max()) > 1.:
                tell(f"     Servo {arm.ids[k]} ends its scale a little early: on this arm {name.replace('_joint', '').replace('_', ' ')} goes from {own[str(arm.ids[k])][0]:.0f} to {own[str(arm.ids[k])][1]:.0f} "
                     f"degrees instead of {' to '.join(f'{x:.0f}' for x in np.degrees(K.limits()[k]))}. The plans keep to that; nothing to do.")
    fits = miss <= MISS_MM and not ends
    out = dict(format="arm-joints/3", source=arm.config.source, turns=setup.turns(profile), zeros=setup.zeros(profile), rows=rows, jaw=jaw, poses=poses, zero=found, worst_tip_mm=round(miss, 1),
               ends_of_scale={str(k): v for k, v in ends.items()}, own_range_deg=own, bridge=arm.link.bridge, ok=bool(fits and jaw["ok"] and all(r["ok"] for r in rows)))
    if miss > MISS_MM:
        tell(f"     These poses do not fit together: some fingertip would be {miss:.0f} mm off the table. One of them was read while the arm was not as the text says. Do this step again.")
    for i, miss_deg in ends.items():
        tell(f"     Servo {i} ends its scale {miss_deg:.0f} degrees inside the range that the tests need: its horn sits too far from where the drawing has it" + (", or the hand was held half a turn round" if i == 6 else "") +
             ". Do this step once more in a new folder. If it says so again, leave the arm off and show the agent both joints.json. Change no number in a servo.")
    Path(path).with_name("profile-0.json").write_text(json.dumps(profile, indent=1) + "\n")
    Path(path).write_text(json.dumps(out, indent=1) + "\n")
    return out


def touches(arm, path, labels=LABELS, ask=input, tell=print):
    """The owner holds the touch point on each cross. A step broken off goes on here in the same file. -> how many labels have a still touch"""
    path, ids, client = Path(path), arm.ids, arm.link
    client.set_torque(False)
    have = {}
    if path.exists() and kind_of(path) is None:     # the program or the power went before the first line was whole, so no touch is in there either
        if path.stat().st_size:
            aside = path.with_name(f"touches-broken-{datetime.datetime.now():%H%M%S%f}.txt")
            path.rename(aside)
            tell(f"  {path.name} broke off in its first line, before any touch. It is now {aside.name}, and a new one begins.")
    if path.exists() and path.stat().st_size:
        old = load_touches(path)
        if old["header"]["profile"]["joints"] != mapping_from_profile(arm.config.profile):
            raise setup.Refused(f"{path} was begun with another servo profile. Use a new folder.")
        have = old["q"]
        tell(f"  {len(have)} of {len(labels)} are there already.")
    else:
        with path.open("w") as fh:
            write_touch_header(fh, arm=arm.config.side, sheet="grid", profile=arm.config.profile, tool=TOOL.name, created=datetime.datetime.now().isoformat(timespec="seconds"), bridge=client.bridge)
    todo, k, t0 = [n for n in labels if n not in have], 0, time.monotonic()
    while k < len(todo):
        n = todo[k]
        way = "from the RIGHT, moving LEFT" if n[2] == "L" else "from the LEFT, moving RIGHT"
        said = ask(f"  {n[:2]}, {way}. Stop on the cross without backing up, hold still, press Enter (b = the one before again, s = skip, q = go on another time) ").strip().lower()
        if said == "q":
            break
        if said in ("s", "b"):
            k = k + 1 if said == "s" else max(0, k - 1)
            continue
        r = capture_touch(client, ids, sleep=arm.sleep)
        record.append(path, {"kind": "touch", "label": n, "t": round(time.monotonic() - t0, 3), **r})
        if r["still"]:
            have[n] = True
            k += 1
        else:
            tell(f"     it moved (up to {max(r['spread'].values())} ticks): once more")
    return len(have)


def kind_of(path):
    """"mock" or "real", from the first line of a log, or what stands there instead; None if the log is empty or its first line was cut off."""
    first = next((x for x in path.read_text(errors="replace").split("\n") if x.strip()), "")
    try:
        return json.loads(first).get("source", "unknown")
    except (json.JSONDecodeError, AttributeError):
        return None


def passed(folder):
    """The joint check comes before everything else in a folder, and all of it has to be right.

    :raises Refused: if it is missing or failed"""
    path = Path(folder) / "joints.json"
    if not path.exists():
        raise setup.Refused(f"No joint check in {folder} yet. First: python -m arm.calibrate joints {folder}")
    if not json.loads(path.read_text()).get("ok"):
        raise setup.Refused(f"The joint check in {folder} did not pass, so touches would measure nonsense. Do it again in a new folder; if it fails twice, show the agent both joints.json.")


def note_connection(arm, folder, what):
    """The first connections are the first news of the real servos: which way of reading the driver chose, what the bridge holds, each servo's own offset."""
    record.append(Path(folder) / "connections.jsonl", dict(at=datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"), what=what, torque=False, source=arm.config.source,
                                                           reading=arm.link.bridge.get("reading"), cycle=arm.cycle, bridge=arm.link.bridge, offsets=arm.offsets))
    print(f"One reading of all seven servos takes {arm.cycle['read_ms']:.0f} ms, so a round of the program lasts {arm.cycle['cycle_ms']:.0f} ms ({1e3 * arm.limits.cycle_s[0]:.0f} to {1e3 * arm.limits.cycle_s[1]:.0f} is what it was tried with).")


def hidden_touches(condition, seed, sheet=None, noise=True):
    """Readings a person would get from an arm with these errors. -> {label: (6,) rad}, true zeros. "lean" in the condition: "weight" if the arm's
    own weight decides on which side the gears rest, whatever way the hand comes; each joint then keeps one side."""
    from .simbus import errors
    sheet = recommended_placement("left")["T_base_S"] if sheet is None else sheet
    where, arm = recommended_placement("left"), TouchArm("left", TOOL)
    zero, play_ = np.array(errors(condition, seed)["zero"][:6]), 1e-3 * condition.get("play_mrad", 0.)
    out, rng = {}, np.random.default_rng([seed, 8])
    for side, sign in SIDES.items():
        q = synthetic_touches(arm, sheet, where["headings_S"], where["tilts"], np.zeros(6), rng if noise else None, ticks_per_rad=None)
        for n, x in zip(GRID_LABELS, q):
            lean = np.sign(trial.kinematics("stock").gravity(x) if condition.get("lean") == "weight" else arm.jacobian(x).T @ (sheet[:3, :3] @ [sign, 0., 0.]))
            out[n + side] = np.round((x + zero - .5 * play_ * lean) * 651.9) / 651.9
    return out, zero


def excite(arm, home, path):
    """The slow motion of a mock arm, and before it the weighing, as the owner starts them"""
    from . import run, watch
    arm.connect_only()                  # so that the log's head says how long a reading takes
    log = trial.ArmStream(path, trial.header(arm, "arm.calibrate.Excite"), arm)
    c = Excite(arm.spec, home)
    why = play.run(arm, run.Held(c, arm, watch.Hands(arm), np.array(home)), log)
    log.end(arm.reading.t, outcome=c.outcome, stop=why)
    return why, c.outcome


def hidden_arm(folder, condition, seed, place_error=None, moves=True):
    """The calibration of a mock arm whose errors only the caller knows. moves False: the touches alone, all that the first pick waits for."""
    folder, config = Path(folder), setup.mock_config()
    folder.mkdir(parents=True, exist_ok=True)
    sheet = recommended_placement("left")["T_base_S"]
    if place_error is not None:
        sheet = frames.planar(*place_error, 0.) @ sheet
    q, zero = hidden_touches(condition, seed, sheet)
    write_touch_log(folder / "touches.jsonl", q, config.profile, arm="left", sheet="grid", tool=TOOL.name)
    if not moves:
        return ("done", "finished"), zero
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
        r = dict(seed=seed, stop=why, ranges=f["ranges"], unknown=f["unknown"], misfit=m["touch"]["misfit"], weighed=m.get("weighed"),
                 zero={n: note("zero." + n, zero[k + 1], m["touch"]["zero"][n]) for k, n in enumerate(m["touch"]["zero"])},
                 play=note("play", 1e-3 * p["condition"].get("play_mrad", 0.), m["touch"]["play"]))
        if "servo" in m:
            r["servo"] = m["servo"]
            for n, s in m["servo"].items():
                note("friction." + n, FRICTION * p["condition"].get("friction_scale", 1.), s["friction_N_m"])
                if "load_scale" in s:
                    note("load_scale." + n, 1., s["load_scale"])
            for k, usual in (("delay_ms", 0.), ("friction_scale", 1.), ("load_noise", .008), ("read_ms", 18.)):      # what the forecast draws its arms from
                if k in f["ranges"]:
                    inside.setdefault("range." + k, []).append(bool(f["ranges"][k][0] <= p["condition"].get(k, usual) <= f["ranges"][k][1]))
        rows.append(r)
    return dict(inside={k: [sum(v), len(v)] for k, v in inside.items()}, rows=rows, condition=p["condition"])


def set_up(folder, condition, seed, hand=None):
    """The owner's way through steps 4 and 5 on a hidden mock arm: joint check, sheet of crosses taped down a little off, touches, fit. condition: with "zero",
    six rad, the places of its horns. hand: what they wrote on the paper sheets. -> what the joint check found, what it said, and if it passed: fit, config, true page"""
    import contextlib
    import io
    from .fit import corrected, fit, joint_check
    said, folder = [], Path(folder)
    with contextlib.redirect_stdout(io.StringIO()), mock_owner(condition, link.Clock()) as (arm, ghost):
        arm.connect_only()
        ghost.ask = lambda text: str(BACK_MM) if "in mm" in text else ""
        found = check_joints(arm, folder / "joints.json", ghost, tell=said.append)
    said = [x.strip() for x in said if "Servo" in x or "NOT" in x or "do not fit" in x]
    if not found["ok"]:
        return found, said, None, None, None
    if hand:
        (folder / "measurements.json").write_text(json.dumps(hand))
    first = json.loads((folder / "profile-0.json").read_text())
    page = frames.planar(*np.random.default_rng([seed, 9]).uniform(-1., 1., 3) * [.01, .01, .05], 0.) @ recommended_placement("left")["T_base_S"]
    q, _ = hidden_touches(dict(condition, zero=(np.array(condition["zero"]) - shifts(first)[:6]).tolist()), seed, page)
    write_touch_log(folder / "touches.jsonl", q, first, arm="left", sheet="grid", tool=TOOL.name)
    f = joint_check(folder, fit(folder))
    return found, said, f, setup.check(dict(base_fixed=True, port="mock", profile=corrected(first, f["zero_ticks"]))), page


def shifts(profile):
    """rad by which each zero of a profile lies beside the drawing's"""
    return np.array([(a["zeroOffsetTicks"] - 2048) * a["sign"] / a["ticksPerRadian"] for a in profile["joints"]])


def built(p):
    """simq entry: hidden mock arms whose horns were screwed on by hand. p: seeds, deg (one standard deviation of every joint's zero), objects.
    Each goes the owner's way (set_up), then one try of each object at a place its planner accepts, on servos whose scales end where they really do."""
    import tempfile
    from . import player, predict
    rows = []
    for seed in p["seeds"]:
        r = np.random.default_rng([seed, 11])
        zero, jaw = r.normal(0., np.radians(p["deg"]), 6), float(r.normal(0., np.radians(p["deg"])))
        condition = dict(zero=zero.tolist(), jaw_zero_mrad=1e3 * jaw, play_mrad=float(r.uniform(3., 12.)))
        with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
            found, said, f, config, page = set_up(tmp, condition, seed)
        row = dict(seed=seed, horns_deg=np.degrees([*zero, jaw]).round(1).tolist(), ok=found["ok"], ends_of_scale=found["ends_of_scale"], own_range_deg=found["own_range_deg"], worst_tip_mm=found["worst_tip_mm"],
                   turned=all(x["ok"] for x in found["rows"]), jaw=found["jaw"]["ok"], left_after_check_deg=np.degrees([found["zero"][n]["value"] - z for n, z in zip(K.JOINTS, zero)]).round(1).tolist(), said=said)
        if f:
            row.update(left_after_touches_mrad=(1e3 * (shifts(config.profile) - [*zero, jaw])).round(1).tolist(), short=K.short(config.profile), tries=[])
            spec, sheet = robot.spec_for(config), np.array(f["sheet"])
            for o in p.get("objects", ()):
                options = predict.OPTIONS.get(o, {})
                places = [dict(object=o, pick=a, goal=b, turn=t, size=None) for t in trial.TURNS[o] for a in GRID_LABELS for b in GRID_LABELS if (a == b) == (o == "plate")]
                for n, k in enumerate(r.permutation(len(places))):
                    try:
                        player.plan(trial.place(places[k], sheet), spec, trial.kin_for(spec), **options)
                        break
                    except player.Refusal:
                        pass
                got = trial.run(places[k], config, dict(condition, name="built"), seed, sheet, name="arm-built", true_sheet=page, options=options, servos=setup.mock_profile())
                row["tries"].append(dict(object=o, places_asked=n + 1, worked=got["delivered"], stop=got["metrics"].get("stop"), detail=got["metrics"].get("detail"), outcome=got["metrics"].get("outcome"), refusal=got["refusal"]))
        rows.append(row)
    return json.loads(json.dumps(dict(p, code=trial.plays_hash(), rows=rows, passed=sum(x["ok"] for x in rows), of=len(rows)), default=float))


class Wall:
    """The machine's clock with the shape of link.Clock."""
    __call__ = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)


class Ghost:
    """--mock: stands in for the hands that move a limp arm. It answers no question, it only moves the mock arm as the text just asked."""

    def __init__(self, arm, bus, ask=input):
        self.arm, self.bus, self.ask, self.touch = arm, bus, ask, hidden_touches(dict(play_mrad=6.), 1)[0]
        self.q0, self.backwards, self.ahead = bus.d.qpos[bus.qa].copy(), None, .3      # backwards: number of a joint that turns the other way

    def put(self, q, jaw=None):
        self.bus.d.qpos[self.bus.qa[:6]] = np.asarray(q)[:6]
        if jaw is not None:
            self.bus.d.qpos[self.bus.qa[6]] = jaw
        self.bus.d.qvel[:] = 0.
        self.bus.power(False)                       # holds the new place

    def on_table(self, ahead, both):
        """Closed tips on the table with a steep hand, or both open ones with a flat hand, rolled until both touch."""
        from .kin import pointing
        from .player import Hand
        k = self.arm.kin[robot.TAG]
        hand = Hand(k)
        for pitch in np.radians((30., 40., 45., 50.) if both else (75., 60., 50.)):
            z, q = .03, self.q0[:6]
            for _ in range(5):
                q, ok, _ = k.ik(np.array([0., -ahead, z]), pointing(-np.pi / 2, pitch, np.pi), q)
                z -= hand.low(q, 1e-3 * WIDE_MM if both else 0.)
            if ok and both:
                q = q + least_squares(lambda x: 1e3 * np.array(hand.tips(q + [0., 0., 0., x[0], 0., x[1]], 1e-3 * WIDE_MM)), [0., 0.], diff_step=1e-4).x @ np.eye(6)[[3, 5]]
            if ok:
                return q
        raise ValueError(f"The mock arm does not reach the table {1e3 * ahead:.0f} mm in front of its axis")

    def __call__(self, text):
        said = self.ask(text)
        if text.strip()[:2] in GRID_LABELS and not said.strip():
            self.put(self.touch[text.strip()[:2] + ("L" if "moving LEFT" in text else "R")])
        for j, name in enumerate((*K.JOINTS, "gripper")):
            if f"Now {K.WAYS[name][0]}," in text:
                self.bus.d.qpos[self.bus.qa[j]] += -.25 if j == self.backwards else .25
                self.bus.power(False)
        self.ahead = .3 if "300 mm" in text else .4 if "400 mm" in text else self.ahead
        for words, do in (("just touch", lambda: self.put(self.q0, K.CLOSED)), ("inner edges", lambda: self.put(self.q0, K.tip_angle(TIPS_MM))),
                          ("on the bare table", lambda: self.put(self.on_table(self.ahead, "BOTH" in text), K.jaw_map("stock").to_joint(1e-3 * WIDE_MM) if "BOTH" in text else K.CLOSED)), ("straight ahead", lambda: self.put([0., *self.q0[1:3], 0., 0., 0.]))):
            if words in text:
                do()
        return said


@contextmanager
def mock_owner(condition=dict(zero_mrad=90., play_mrad=6.), clock=None):
    """An arm in this process, in real time. ``condition``: its errors; the servo zeros are what the joint check has to find."""
    from .player import home
    config, q0 = setup.mock_config(), home(trial.kinematics("stock"))
    world, _ = trial.scene(dict(object="block", pick="P1", goal="P2", turn=90), condition, 1, trial.nominal_sheet())
    clock = clock or Wall()
    bus = simbus.bus_from(dict(trial.bus_spec(config, world, q0), hand=True), clock=clock)
    arm = robot.ArmRobot(config, link.Link("", "", transport=link.Direct(bus, clock, lambda op: .001), clock=clock), trial.kinematics("stock"), clock=clock, sleep=clock.sleep)
    bus.m.geom_contype[:] = bus.m.geom_conaffinity[:] = 0       # nothing on the table yet, and the hands put the arm exactly where they are told
    try:
        yield arm, Ghost(arm, bus)
    finally:
        arm.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("joints", "touch", "excite"))
    ap.add_argument("folder", type=Path)
    ap.add_argument("--owner-at-the-switch", action="store_true")
    ap.add_argument("--mock", action="store_true", help="rehearse on a mock arm; use a folder of its own")
    ap.add_argument("--url", default="ws://127.0.0.1:8765")
    a = ap.parse_args()
    from . import run
    a.folder.mkdir(parents=True, exist_ok=True)
    marks = {kind_of(p) for p in a.folder.glob("*excite*.jsonl")}
    if a.mock and "real" in marks or not a.mock and "mock" in marks or (a.folder / "MOCK").exists() != a.mock and any(a.folder.iterdir()):
        raise setup.Refused(f"{a.folder} holds readings of {'the real' if a.mock else 'a mock'} arm. Use another folder.")
    if a.mock:
        (a.folder / "MOCK").write_text("Readings of a mock arm. Nothing in here was measured.\n")
        print("REHEARSAL on a mock arm. Nothing real moves, and what comes out says nothing about the real arm.")
    if not (a.folder / "measurements.json").exists():
        from . import checklist
        (a.folder / "measurements.json").write_text(json.dumps(checklist.blanks(), indent=1) + "\n")     # for the readings on paper
    if a.what == "touch":
        passed(a.folder)
    try:
        if a.what == "excite":
            excited(run.mock_arm(trial.scene(dict(object="block", pick="P1", goal="P2", turn=90), {}, 1, trial.nominal_sheet())[0], _home(), a.folder / "bridge") if a.mock
                    else run.owner_arm(a.url, a.owner_at_the_switch), a.folder, run.watched)
            return
        with (mock_owner() if a.mock else _real(run, a)) as (arm, ask):
            arm.connect_only()
            arm.link.set_torque(False)
            note_connection(arm, a.folder, a.what)
            if a.what == "joints":
                print("Torque stays off: the arm falls where you let go. Stand behind the base and look along the reaching arm. Later, once it has torque, nobody stands there.")
                found = check_joints(arm, a.folder / "joints.json", ask)
                print("All as in the model. The touches come next:\n  " + after("arm.calibrate touch", a) if found["ok"] else "NOT PASSED: something is not as in the model, and the arm stays off. Do this step once more in a new folder. If it says so again, show the agent both joints.json.")
                if found["ok"] and not a.mock:
                    setup.remember(profile=a.folder / "profile-0.json", joints=a.folder / "joints.json")
            else:
                print("Torque stays off. The touching point is the tip edge of the FIXED finger, on the side where it meets the moving one, at mid width.\n"
                      "Come to each cross from the side that is named and stop on it. L and R are as you see the page with its lower edge towards the arm.")
                n = touches(arm, a.folder / "touches.jsonl", ask=ask)
                print(f"{n} of {len(LABELS)} touches, {datetime.date.today()}." + (" Next:\n  " + after("arm.fit", a) if n == len(LABELS) else " Run it again to go on."))
    except api.Stopped as stop:
        show = "\n" + run.SHOW if a.what == "excite" or stop.reason == "bad_reading" else ""       # the two other steps never bring torque on: a loose plug may be put right there
        raise setup.Refused(f"Stopped: {stop}. Torque off confirmed: {stop.torque_cut}.{run.later(str(stop)) or show}") from None


def after(command, a):
    """The next line to type, with the folder and the flag of this one, so that nobody has to think of either"""
    return f"python -m {command} {a.folder}" + ("" if command == "arm.fit" else " --mock" if a.mock else " --owner-at-the-switch")


def _home():
    from .player import home
    return home(trial.kinematics("stock"))


@contextmanager
def _real(run, a):
    with run.owner_arm(a.url, a.owner_at_the_switch) as arm:
        yield arm, input


def excited(open_arm, folder, watched):
    """The slow motion as the owner starts it. "Run it again" stands only after a stop by their own key; every other stop may mean that a reading is wrong, and then nobody goes back to the arm before an agent has seen why."""
    from . import run
    with open_arm as arm:
        q0 = _home()
        c, names = Excite(arm.spec, q0), (f"{folder.name}-excite-{n:02d}" for n in itertools.count())
        with run.plain_end():
            why, told, went = watched(arm, c, q0, folder, next(x for x in names if not (folder / f"{x}.jsonl").exists()), input, controller="arm.calibrate.Excite")
        ended = run.never(told) if not went else "The motion broke off" if why != "done" else "The motion is complete"
        if not run.again(arm, why):
            print(f"{ended}. Stopped by {run.sentence(arm)}.\n{run.SHOW}")
        elif why == "owner_key":
            print(f"{ended}. Run it again.")
        else:
            print(f"{ended}. Next:\n  python -m arm.fit {folder}")


if __name__ == "__main__":
    main()
