"""What the logs of one arm say about its errors, with 95% intervals, and "unknown" where they say nothing.

    python -m arm.fit FOLDER      -> FOLDER/fit.json, and FOLDER/profile.json: the profile-0.json of the joint check with the zeros put right.
                                  For the real arm private/arm.json then names it.

FOLDER holds touches.jsonl and ...excite....jsonl from arm/calibrate.py and a filled measurements.json, whichever exist.
The error ranges come out under the keys the simulator injects (rig.record.CONDITION): pos_mm, low_mm, zero_mrad,
play_mrad, mu_scale. A key that the data cannot give is null in ``ranges`` with the reason in ``unknown``;
arm/predict.py then uses its assumption for that key and says so. A joints.json in the folder gives servo 7's zero.

touches   the grip-face edge of the fixed finger on nine printed crosses, torque off, each reached once moving
          left and once moving right, so that the play leans both ways. Model:
              FK(reading - zero + play / 2 * sign(J' d)) = sheet pose * cross + touch error
          with one play for all joints and d the direction of approach. The intervals also hold for joints whose
          weight decides instead (PLAY). Sheet, touch noise and the Jacobian are
          bimanual-fold's (arm/bf/grid.py). The pan zero cannot be seen: turning the arm equals turning the sheet.
excite    slow ramps up and down at three speeds per joint, in free air. Lag against speed gives the delay, its
          sign change the friction band; load against the modelled weight gives the load scale (servos and model
          masses together), its sign change the friction torque. A joint that carries no weight keeps an unknown scale.
"""
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.stats import t as student

from rig import record
from . import kin as K
from .bf import frames
from .bf.arm import ArmKinematics as TouchArm, TouchTool, offsets_to_zero_ticks
from .bf.capture import load_touches
from .bf.grid import GRID_LABELS, SHEET_Z_M, TOUCH_NOISE_PRIOR_M, fit_grid, grid_points_S
from .bf.servo_log import ticks_to_rad
from . import simbus
from .simbus import OBJECTS

TOOL = TouchTool("grip_edge", (-.010, 0., .104), "tip edge of the fixed finger's grip face, mid-width; the same in both jaw models")
SIDES = {"L": -1., "R": 1.}
SEEN = .040                         # rad; a zero known less well than this is reported as unknown and stays as somebody set it by eye, which is about 50 mrad
                                    # (predict.BY_EYE). Of 300 mock arms the least known wrist flex had 21 mrad, and the best known roll 105
ODD = 1.8                           # misfit, in touch noises, above which the touch that fits worst is left out, three at most. On a mock arm with 12 mrad of play
                                    # the play of one joint can settle on the other side at a cross, and that one touch moved the wrist's zero by up to 73 mrad
PLAY = .015                         # rad: a joint whose own weight, not the hand, chooses the side hides its play from the touches, and up to 0.8 of it
                                    # looks like a zero error (mock arms, 30 for each play). So at least this much stays possible. Upper end of
                                    # arm/predict.py's assumption. Play that does show still shifts the wrist by up to half of itself
STEPS = (.4, .03)                   # goals arrive every 40 ms, a slow ramp is a staircase and each stair adds a push:
                                    # mock arms with 0.100 N m read up to 0.15, so friction and load scale get at least this half-width
NO_DELAY_S = .098                    # what this fit reads on a mock arm whose servos have no delay: the loop's own, and the servo's way of speeding up. At 43 ms per cycle; half of a longer one adds to it
SOFT, EMF_S = 50., .060              # P values up to here belong to servos in the factory's range; the older simulator's would need 60 and more. And how much less than NO_DELAY_S this fit reads on such a servo, beside what its back EMF
#                                   delays: 4 slow motions of 2 mock arms, delays then came out within 5 ms
LOADS = (.65, 1.6)                  # what the load readings may say, times what the arm's weight asks for: a guess about how well the data sheet's torques hold. Mock arms came to 0.73 to 1.22. Servo 4 has
#                                   no word in this: it carries as little as its own friction, and the scale of mock arms came to 0.58
PLACE_MM = 2.                       # how well a person sets an object on a pencil outline; an assumption until measured


def value(x, half):
    return dict(value=float(x), lo=float(x - half), hi=float(x + half))


def interval(x, se, df, least=0.):
    return value(x, max(least * abs(x), float(student.ppf(.975, max(1, df)) * se)))


# --- touches ---------------------------------------------------------------------------------
def fit_touches(q, labels):
    """q (N, 6) readings; labels like "P4L": cross and direction of approach along the page's x."""
    arm, w = TouchArm("left", TOOL), 1. / np.asarray(TOUCH_NOISE_PRIOR_M)
    crosses = dict(zip(GRID_LABELS, grid_points_S()))
    s = np.array([crosses[n[:2]] for n in labels])
    way = np.array([[SIDES[n[2]], 0., 0.] for n in labels])
    first = fit_grid(arm, q, points_S=s)

    def pose(x):
        return frames.planar(x[6], x[7], x[8], SHEET_Z_M)

    def links(x):
        T = pose(x)
        base = q - np.r_[0., x[:5]]
        lean = np.array([np.sign(arm.jacobian(b).T @ (T[:3, :3] @ d)) for b, d in zip(base, way)])
        return base + .5 * x[5] * lean

    def miss(x):
        return arm.points(links(x)) - frames.apply(pose(x), s)
    yaw = frames.yaw_of(first.T_base_S[:3, :3])
    start = np.r_[-first.offsets_rad[1:], .005, first.T_base_S[0, 3], first.T_base_S[1, 3], yaw]

    def solve(use, x0=start):
        return least_squares(lambda x: (miss(x)[use] * w).ravel(), x0, x_scale=np.r_[np.full(6, .005), .005, .005, .01])

    def off(r):
        return float(np.sqrt(r.fun @ r.fun / (r.fun.size - r.x.size)))
    use = np.ones(len(q), bool)
    r = solve(use)
    while off(r) > ODD and use.sum() > max(12, len(q) - 3):
        without = {k: solve(use & (np.arange(len(q)) != k)) for k in np.flatnonzero(use)}
        k = min(without, key=lambda k: off(without[k]))
        use[k], r = False, without[k]
    df = r.fun.size - r.x.size
    scale = max(1., off(r) ** 2)                    # never tighter than the touch noise assumed
    se = np.sqrt(np.diag(np.linalg.pinv(r.jac.T @ r.jac)) * scale)
    # Tip error at a cross that did not take part: leave both touches of a cross out in turn.
    out = np.zeros((0, 3))
    for n in sorted({x[:2] for x, u in zip(labels, use) if u}):
        here = np.array([x[:2] == n for x in labels])
        if (use & ~here).sum() * 3 > r.x.size + 3:
            out = np.vstack([out, miss(solve(use & ~here, r.x).x)[use & here]])
    play = interval(r.x[5], se[5], df)
    zero = {n: interval(x, e, df) for n, x, e in zip(K.JOINTS[1:], r.x[:5], se[:5])}
    # lo and hi hold the true zero even then. Such an error is shared by the joints and by the sheet's pose, so most of it cancels at the fingertip: that is left_out_m.
    # A forecast draws the joints one by one, where nothing cancels, so it takes the narrower ``alone``.
    hidden, shy = max(PLAY - r.x[5], .5 * r.x[5], 0.), .5 * max(0., PLAY - r.x[5])
    return dict(zero={n: dict(z, lo=z["lo"] - hidden, hi=z["hi"] + hidden, alone=.5 * (z["hi"] - z["lo"]) + shy) for n, z in zero.items()}, play=dict(play, lo=max(0., play["lo"]), hi=max(PLAY, play["hi"])),
                sheet=pose(r.x), touches=int(use.sum()), odd=[x for x, u in zip(labels, use) if not u], misfit=off(r), left_out_m=out)


# --- the joint check's poses ---------------------------------------------------------------------
EYE, STAND, BUILD = np.radians(3.), 1., np.radians(15.)     # one standard deviation: rad by which two links look in line; mm of a fingertip on the
                                                            # table; rad by which a servo horn may sit on another tooth than the drawing says


def slopes(f, h=1e-5):
    """The Jacobian of f by differences of a fixed size. scipy takes steps in proportion to x, and a joint that is read as zero then gets a step of nothing."""
    return lambda x: np.array([(f(x + d) - f(x - d)) / (2. * h) for d in h * np.eye(len(x))]).T


def first_zeros(table, straight, kin):
    """Zeros good enough to begin with, from the poses that arm.calibrate.check_joints asks for. table: [(q, jaw opening, both tips down?)] and
    straight: q, all read with the drawing's zeros. -> {joint: interval of what its reading is too high by}, mm by which the worst fingertip misses the table"""
    from .player import Hand
    hand, line = Hand(kin), [0, 3, 4, 5]            # in the straight pose these four joints are at 0
    table = [(np.array(q[:6]), a, both) for q, a, both in table]

    def heights(x):
        return np.concatenate([(lambda t: t if both else [min(t)])(hand.tips(q - x, a)) for q, a, both in table])

    def miss(x):
        return np.r_[(np.array(straight)[line] - x[line]) / EYE, x[1:3] / BUILD, 1e3 * heights(x) / STAND]
    first = np.zeros(6)
    first[line] = np.array(straight)[line]
    best = min((least_squares(miss, first + [0., a, b, 0., 0., 0.], jac=slopes(miss)) for a in np.radians((-15., 0., 15.)) for b in np.radians((-15., 0., 15.))), key=lambda r: r.cost)
    se = np.sqrt(np.diag(np.linalg.inv(best.jac.T @ best.jac)) * max(1., 2. * best.cost / 4.))
    return {n: value(x, 2. * e) for n, x, e in zip(K.JOINTS, best.x, se)}, float(1e3 * np.abs(heights(best.x)).max())


def roll(table, straight, kin):
    """The wrist roll's zero from the poses with both tips down, once the other joints are right: then only the roll makes one tip higher than the other."""
    from .player import Hand
    hand, pairs = Hand(kin), [(np.array(q[:6]), a) for q, a, both in table if both]

    def miss(x):
        apart = [np.subtract(*hand.tips(q - x[0] * np.eye(6)[5], a)) for q, a in pairs]
        return np.r_[1e3 * np.array(apart) / (np.sqrt(2.) * STAND), (straight[5] - x[0]) / EYE]
    r = least_squares(miss, [straight[5]], jac=slopes(miss))
    return value(r.x[0], 2. * np.sqrt(max(1., 2. * r.cost / len(pairs)) / float((r.jac ** 2).sum())))


# --- excitation --------------------------------------------------------------------------------
def weight(model, q, jaw):
    """Gravity torque of the six arm joints, N m."""
    d = mj.MjData(model)
    d.qpos[[model.joint(n).qposadr[0] for n in K.JOINTS]] = q
    d.qpos[model.joint("gripper").qposadr[0]] = jaw
    mj.mj_forward(model, d)
    return d.qfrc_bias[[model.joint(n).dofadr[0] for n in K.JOINTS]].copy()


def ramps(rows):
    """Per ramp of the excitation log: joint number, speed, then per reading lag (rad), load and pose."""
    head = rows[0]["robot"]
    decode = lambda raw: np.array([float(ticks_to_rad(x, m)) for x, m in zip(raw, head["mapping"])])
    sent_t, sent, out, now = [], [], [], None
    for r in rows:
        if r["kind"] == "cmd" and r["raw"]:
            sent_t.append(r["t"])
            sent.append(decode(r["raw"]))
            now = r["phase"]
        elif r["kind"] == "read" and r["fresh"] and now and now.startswith("ramp"):
            out.append((now, r["t"] - r["age"], decode(r["raw"]), np.array(r["load"]["a"]), r["jaw"]["a"]))
    sent_t, sent = np.array(sent_t), np.array(sent)
    done = {}
    for phase, t, q, load, jaw in out:
        done.setdefault(phase, []).append((t, q, load, jaw))
    for phase, x in done.items():
        _, joint, speed, _ = phase.split(":")
        j, v = int(joint), float(speed)
        t = np.array([a[0] for a in x])
        goal = np.interp(t, sent_t, sent[:, j])
        rate = (np.interp(t + .05, sent_t, sent[:, j]) - np.interp(t - .05, sent_t, sent[:, j])) / .1
        early = (np.interp(t - .15, sent_t, sent[:, j]) - np.interp(t - .25, sent_t, sent[:, j])) / .1
        steady = (np.abs(rate - v) < .1 * abs(v)) & (np.abs(early - v) < .1 * abs(v))
        if steady.sum() >= 4:
            q = np.array([a[1][:6] for a in x])[steady]
            yield j, v, goal[steady] - q[:, j], np.array([a[2][j] for a in x])[steady], q, np.array([a[3] for a in x])[steady]


def regress(X, y):
    b, *_ = np.linalg.lstsq(X, y, rcond=None)
    df = len(y) - X.shape[1]
    e = y - X @ b
    return b, np.sqrt(np.diag(np.linalg.pinv(X.T @ X)) * (e @ e) / max(1, df)), df


def fit_excite(rows, jaw):
    """Delay, friction band, load scale and friction torque per arm joint, one mean per ramp so that errors are not
    counted once per reading."""
    model, full = K.ArmKinematics(jaw).model, K.servos()
    by, loud = {}, {}
    for j, v, lag, load, q, open_m in ramps(rows):
        loud.setdefault(j, []).append(np.diff(load))
        at = K.jaw_map(jaw).to_joint(float(open_m.mean()))
        g = np.array([weight(model, x, at)[j] for x in q[::3]])
        half = len(q) // 2
        for part, gp in ((slice(None, half), g[:len(g) // 2 or 1]), (slice(half, None), g[len(g) // 2:])):
            by.setdefault(j, []).append((v, lag[part].mean(), load[part].mean(), gp.mean() / full[K.JOINTS[j]]))
    out, unknown = {}, {}
    for j, name in enumerate(K.JOINTS):
        a = np.array(by.get(j, np.zeros((0, 4))))
        if len(a) < 12:
            unknown[f"servo.{name}"] = f"only {len(a) // 2} usable ramps"
            continue
        v, lag, load, g = a.T
        s, one = np.sign(v), np.ones(len(a))
        # A set point with limited acceleration trails a ramp by v^2 / 2a, so three speeds are needed to tell it from the delay.
        b, se, df = regress(np.column_stack([v, s, v * np.abs(v), one]), lag)
        o = dict(delay_s=interval(b[0], se[0], df), band_mrad=interval(1e3 * b[1], 1e3 * se[1], df))
        heavy = np.abs(g).mean() > .03              # the weight must stand out of the load reading's noise
        c, ce, df = regress(np.column_stack([g if heavy else one, s, v]), load)
        d = np.concatenate(loud[j])                 # from one reading to the next: the weight and the friction hardly change in between
        o.update(load_noise=interval(d.std() / np.sqrt(2.), d.std() / np.sqrt(4. * len(d)), len(d)))
        o.update(friction_N_m=interval(c[1] * full[name], ce[1] * full[name], df, STEPS[0]), viscous_N_m_s=interval(c[2] * full[name], ce[2] * full[name], df))
        if heavy:
            o.update(load_scale=interval(c[0], ce[0], df, STEPS[1]))
        else:
            unknown[f"load_scale.{name}"] = f"the arm's weight is only {100 * np.abs(g).mean():.1f}% of this joint's full scale"
        out[name] = o
    return out, unknown


def spoon(servo, like=None):
    """What the slow motion says about the spoon. On the mock arm (pkg4-sweep50) it worked in 15 of 20 tries with 3 times the friction and in 20 with 120 ms more delay
    than drawn, in 1 of 20 with 5 times and in 9 of 20 with 200 ms more. This fit reads a mock arm without delay as 0.10 s. That was counted with the older simulated servos.
    like: for servos whose P value is known, how much later than one without delay and how many times as stiff as others measured it: their friction in N m is larger, and so is what they push with."""
    if like:
        good = like["late_ms"] <= 120. and like["friction"] <= 3.
        return (f"The spoon {'is' if good else 'is NOT'} worth trying: the latest joint answers {like['late_ms']:.0f} ms later than a servo without delay (up to 120 is fine), and the stiffest has {like['friction']:.1f} times the friction that "
                "others measured (up to 3). How often it will work, the forecast says.")
    late, stiff = max(s["delay_s"]["value"] for s in servo.values()), max(s["friction_N_m"]["value"] for s in servo.values())
    good = late <= .22 and stiff <= .30
    return f"The spoon {'is' if good else 'is NOT'} worth trying: the latest joint follows {late:.2f} s behind (up to 0.22 is fine), the stiffest has {stiff:.2f} N m of friction (up to 0.30)."


def steady(servo):
    """What the slow motion says about the load readings. With noise of 0.05 of full scale the block, the spoon and the plate worked in 20, 19 and 19 of 20 tries on
    the mock arm (pkg4-sweep50), with 0.10 in 20, 15 and 16, with 0.15 in 8, 1 and 0: the watches of arm/robot.py take such readings for a fault and stop the arm. How often they stop a good one was counted up to 0.05."""
    loud = max(s["load_noise"]["value"] for s in servo.values())
    return (f"The load readings scatter by {loud:.3f} of full scale (up to 0.05 is fine)" +
            ("." if loud <= .05 else ": NOT worth trying anything yet. The program would take them for a fault and stop the arm for nothing. Tell the agent."))


def loads(weighed):
    """What the weighing before the slow motion says. Later motions compare theirs with it (arm.run.Held), so one that is wrong now would go unnoticed for ever."""
    weighed = {i: x for i, x in weighed.items() if i != "4"}
    good = all(LOADS[0] <= x <= LOADS[1] for x in weighed.values())
    return ("The load readings of servos " + ", ".join(weighed) + " are " + ", ".join(f"{x:.2f}" for x in weighed.values()) + f" times what the arm's weight asks for ({LOADS[0]} to {LOADS[1]} is fine)" +
            ("." if good else ": NOT worth trying anything yet, because the load stops would come too early or too late. Tell the agent."))


def grip(mu):
    """What sheet K5 says about the block. On the mock arm (pkg4-sweep50) it worked in 20 of 20 tries with 0.7 of the friction that the simulator believes,
    in 14 with 0.55 and in 12 with 0.4. The spoon worked in all of them, the plate in 20, 20 and 18."""
    good = mu["value"] >= .6
    return (f"The block {'is' if good else 'is NOT'} worth trying as it is: bare fingers grip {mu['value']:.2f} times as well as the simulator believes (0.6 or more is fine)" +
            ("." if good else "; expect it to slip out."))


# --- readings by hand ----------------------------------------------------------------------------
def slip(readings):
    """Rows of sheet K5: object, press and sideways pull of one bare finger as it slides. -> ratio to the friction the
    simulator believes."""
    rows = [(r["object"], r["pull_g"] / r["press_g"] / OBJECTS[r["object"]]["mu"]) for r in readings if r["press_g"] and r["pull_g"]]
    x = [v for _, v in rows]
    return None if len(x) < 6 or len({o for o, _ in rows}) < 2 else dict(value=float(np.median(x)), lo=min(x), hi=max(x))


def fit(folder):
    folder = Path(folder)
    ranges, unknown, seen = dict.fromkeys(("pos_mm", "low_mm", "zero_mrad", "play_mrad", "mu_scale", "roll_mrad")), {}, {}
    hand = json.loads((folder / "measurements.json").read_text()) if (folder / "measurements.json").exists() else {}
    out = dict(format="arm-fit/1", source=None, zero_ticks=None, sheet=None)
    if (folder / "touches.jsonl").exists() and (folder / "touches.jsonl").stat().st_size:      # an empty file is no log
        got = load_touches(folder / "touches.jsonl")
        labels = [n for n in got["q"] if n[:2] in GRID_LABELS and n[2:] in SIDES]
        out["source"] = "real" if got["header"]["bridge"].get("driver", "mock") != "mock" else "mock"
        if len(labels) >= 12 and {n[2] for n in labels} == set("LR"):
            f = fit_touches(np.array([got["q"][n] for n in labels]), labels)
            lost = f.pop("left_out_m")
            seen["touch"] = dict(f, left_out_mm=(1e3 * lost).round(2))
            side = got["header"]["arm"]
            prof = got["header"]["profile"]
            width = {n: z["alone"] for n, z in f["zero"].items()}
            known = [n for n in width if width[n] <= SEEN]
            for n in sorted(width.keys() - set(known)):
                unknown[f"zero_mrad.{n}"] = f"touches give it only within {1e3 * width[n]:.0f} mrad: the touch point lies near its axis"
            out["zero_ticks"] = offsets_to_zero_ticks(prof, [f"{side}_{n}" for n in known], np.array([-f["zero"][n]["value"] for n in known]))
            out["sheet"] = f["sheet"]
            half = float(np.sqrt(np.mean([width[n] ** 2 for n in known]))) if known else SEEN      # one number for all joints, with the same uncertainty in total
            place = hand.get("place_mm", PLACE_MM)
            plane, up = 1e3 * np.hypot(*lost[:, :2].T), 1e3 * lost[:, 2]
            # What is left once the fitted zeros are in the profile.
            ranges.update(zero_mrad=[0., 1e3 * half], play_mrad=[max(0., 1e3 * f["play"]["lo"]), 1e3 * f["play"]["hi"]],
                          pos_mm=[0., float(np.quantile(plane, .95) + place)], low_mm=[float(-up.max()), float(-up.min())])
            if "place_mm" not in hand:
                unknown["place_mm"] = f"placing by hand not measured; {PLACE_MM:.0f} mm assumed inside pos_mm"
        else:
            for k in ("pos_mm", "low_mm", "zero_mrad", "play_mrad"):
                unknown[k] = f"{len(labels)} touches; needs 12 or more, from both sides"
        unknown["zero_mrad.shoulder_pan"] = "turning the arm equals turning the sheet; it does not matter for objects placed on the sheet"
    else:
        unknown.update({k: "no touches" for k in ("pos_mm", "low_mm", "zero_mrad", "play_mrad")})
    ranges["read_ms"] = ranges["gain"] = None
    if rows := finished(folder):
        out["source"] = rows[0]["source"]
        if read := (rows[0].get("cycle") or {}).get("read_ms"):         # then the forecast's arms answer as slowly as this one
            ranges["read_ms"] = [.9 * read, 1.1 * read + 1.]
        said = next((r for r in rows if r["kind"] == "event" and r["name"] == "weighed"), None)
        if said:
            seen["weighed"] = {i: x["scale"] for i, x in said["scales"].items()}
        seen["servo"], more = fit_excite(rows, "parallel48" if "parallel48" in rows[0]["robot"]["name"] else "stock")
        unknown.update(more)
    else:
        unknown["servo"] = "no excitation log"
    if len(seen.get("servo", {})) >= 4:             # then the forecast is made of arms that follow as late and as stiffly as this one
        late, stiff = (np.array([s[k]["value"] for s in seen["servo"].values()]) for k in ("delay_s", "friction_N_m"))
        nominal, gains = float(np.median(K.ArmKinematics("stock").model.dof_frictionloss[:6])), [x[0] for x in (rows[0].get("loop") or {"": [0.]}).values()]
        own = NO_DELAY_S + .5 * (float(np.median(np.diff([r["t"] for r in rows if r["kind"] == "cmd"]))) - .043)
        soft = 0. < max(gains) <= SOFT                  # servos as somebody has measured them, and not those of the older simulator (simbus.Published)
        ranges["gain"] = [min(gains), max(gains)] if soft else [0., 0.]
        if soft:                                    # their friction in shares of what they can do, and the lag that comes of their own back EMF is no delay
            stiff = np.array([s["friction_N_m"]["value"] / K.servos()[n] for n, s in seen["servo"].items()]) * simbus.Published.SMALL
            nominal, own = simbus.Published.FRICTION, own - EMF_S + 1. / (.178 * simbus.Published.SPEED * float(np.median(gains)))
        ranges["delay_ms"] = [max(0., 1e3 * (late.min() - own) - 10.), max(20., 1e3 * (late.max() - own) + 10.)]
        # One number for all six in the simulator. The middle one of them came to 1.04 to 1.37 times the truth on 24 mock arms (pkg4-cal40, pkg4-cal50), the largest to 1.11 to 1.64 times. Until pkg4-day50 this went from 0.7 of the
        # smallest to 1.6 of the largest: half the arms of a forecast were then stiffer than any the arm at hand could be, and 12 of 12 forecasts for stiff arms were more than 15 points too low (14 of all 30 were near enough). Since then 25 of 30 are (pkg4-day51, new arms), 10 of 15 for stiff ones.
        out["like"] = dict(P=[min(gains), max(gains)], late_ms=1e3 * float(late.max() - own), friction=float(stiff.max() / nominal)) if soft else None
        ranges["friction_scale"] = [.7 * float(np.median(stiff)) / nominal, 1.25 * stiff.max() / nominal]
        loud = np.array([s["load_noise"]["value"] for s in seen["servo"].values()])
        ranges["load_noise"] = [.8 * float(loud.min()), 1.25 * float(loud.max())]
    mu = slip(hand.get("slip", []))
    if mu:
        seen["mu_scale"], ranges["mu_scale"] = mu, [mu["lo"], mu["hi"]]
    else:
        unknown["mu_scale"] = f"{sum(bool(r['press_g'] and r['pull_g']) for r in hand.get('slip', []))} slip readings; needs 6 on two objects"
    return record.clean(dict(out, ranges=ranges, unknown=unknown, measured=seen))


def finished(folder):
    """The last excitation log that ran to its end, or None."""
    for path in sorted(folder.glob("*excite*.jsonl"), reverse=True):
        try:
            rows = record.read_stream(path)
        except ValueError:                          # cut off
            continue
        if rows[-1]["kind"] == "end" and (rows[-1]["stop"], rows[-1]["outcome"]) == ("done", "finished"):
            return rows
    return None


def stopped(folder):
    """What stopped the last slow motion that was started in this folder, if an agent has to read that before anybody starts the arm again (arm.run.again). Else None. A log that breaks off says nothing."""
    ends = []
    for path in [*folder.glob("*excite*.jsonl"), *folder.glob("not-started/*excite*.jsonl")]:
        try:
            rows = record.read_stream(path, lambda s: None)
        except ValueError:
            continue
        if rows[-1]["kind"] == "end":
            ends.append((rows[0].get("started_at", ""), rows[-1]))
    last = max(ends, key=lambda x: x[0])[1] if ends else {}
    return last["sentence"] if last.get("again") is False else None


def joint_check(folder, out):
    """What ``arm.calibrate joints`` adds: servo 7's zero, and that of the wrist roll, which the touches can hardly show."""
    path = Path(folder) / "joints.json"
    j = json.loads(path.read_text()) if path.exists() else dict(ok=False)
    if not j["ok"]:
        out["unknown"]["jaw_zero"] = "no passed joint check in this folder"
        return out
    out["zero_ticks"] = dict(out["zero_ticks"] or {}, gripper=j["jaw"]["zero_ticks"])
    first = Path(folder) / "profile-0.json"
    if "zero_mrad.wrist_roll" in out["unknown"] and "touch" in out["measured"] and first.exists():
        profile, kin = corrected(json.loads(first.read_text()), out["zero_ticks"]), K.ArmKinematics("stock")
        angles = lambda raw: np.array([float(ticks_to_rad(x, m)) for x, m in zip(raw, profile["joints"])])
        table = [(q, max(0., kin.jaw.to_open(q[6])), both) for q, both in ((angles(raw), both) for raw, both in j["poses"]["table"])]
        z = out["measured"]["roll"] = roll(table, angles(j["poses"]["straight"]), kin)
        out["zero_ticks"].update(offsets_to_zero_ticks(profile, [profile["joints"][5]["jointName"]], [-z["value"]]))
        half = 500. * (z["hi"] - z["lo"])
        out["ranges"]["roll_mrad"] = [-half, half]
        out["unknown"]["zero_mrad.wrist_roll"] = f"the touches do not show it; both fingertips on the table give it within {half:.0f} mrad"
    return out


def corrected(profile, ticks, weighed=None):
    """The servo profile with the fitted zeros, and with what the load readings said when the arm weighed itself."""
    for j in profile["joints"]:
        j["zeroOffsetTicks"] = ticks.get(j["jointName"], ticks.get(j["jointName"].split("_", 1)[1], j["zeroOffsetTicks"]))
    return dict(profile, zerosFrom="touches", **(dict(loadScale=weighed) if weighed else {}))


def for_the_agent(folder):
    """How the forecast is made of this calibration. A job of 420 tries took 12 to more than 50 minutes on the busy queue of 24 December 2026, and simq ends one after 15 if nobody says otherwise."""
    name = Path(folder).name
    return [f"type the readings of sheets K3 and K5 into {folder}/measurements.json, then python -m arm.fit {folder} once more",
            f"python -m arm.predict jobs --fit {folder}/fit.json --profile {folder}/profile.json --sizes {folder}/measurements.json > {folder}/jobs.jsonl",
            f"python -m simq submit --batch pkg4-{name} --track pkg4 --entry arm.predict:job --jobs {folder}/jobs.jsonl --priority 1 --timeout 7200",
            f"python -m simq wait pkg4-{name} --timeout 540, again until all three are done. If none starts, the queue itself does not run since the laptop's restart: the lead starts it with python -m simq run",
            f"python -m arm.predict freeze pkg4-{name} arm/predictions/{name}.json, then commit that file and tell the owner its name"]


def last_words(folder, result):
    """What the owner does next. A finished slow motion may still have ended in doubt, while the arm waited for the hand: that is named beside the result, for the agent has to know it."""
    from . import run
    if "touch" not in result["measured"] or not (folder / "profile.json").exists():
        return f"NOT done: {result['unknown'].get('zero_mrad', result['unknown'].get('jaw_zero', 'the joint check comes first, in the same folder'))}. Go on with arm.calibrate."
    fault = result.get("stopped")
    if "servo" not in result["measured"]:
        next_ = f"python -m arm.calibrate excite {folder} " + ("--owner-at-the-switch" if result["source"] == "real" else "--mock")
        return f"The touches are done, but the last slow motion was stopped by {fault}.\n{run.SHOW}" if fault else f"The touches are done. Next the slow motion, and then this command again:\n  {next_}"
    if fault:
        return f"{folder.name} is measured, but the last slow motion ended in doubt: {fault}.\nDo not run it again. Switch the arm's power off, pull its USB cable, and show the agent these two lines."
    return f"Done. Tell the agent, once the arm's power is off and its USB cable out: {folder.name} is done."


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    from .calibrate import passed
    passed(folder)                      # Refused is a SystemExit: nothing is written
    result = joint_check(folder, fit(folder))
    fault = stopped(folder)
    if fault:
        result["stopped"] = fault       # for the agent too: a finished motion may still have ended in doubt, while the arm waited for the hand
    if "servo" in result["measured"] and result["source"] == "real":
        result["for_the_agent"] = [f"first of all python -m arm.run why {folder}, because the last slow motion ended in doubt: {fault}"] * bool(fault) + for_the_agent(folder)
    (folder / "fit.json").write_text(json.dumps(result, indent=1) + "\n")
    first = folder / "profile-0.json"
    if first.exists() and "touch" in result["measured"]:
        (folder / "profile.json").write_text(json.dumps(corrected(json.loads(first.read_text()), result["zero_ticks"], result["measured"].get("weighed")), indent=1) + "\n")
        if result["source"] == "real":
            from . import setup
            setup.remember(profile=folder / "profile.json")
    print(json.dumps(dict(ranges=result["ranges"], unknown=result["unknown"]), indent=1))
    if "servo" in result["measured"]:
        print("\n" + steady(result["measured"]["servo"]) + "\n" + spoon(result["measured"]["servo"], result.get("like")))
        if result.get("like"):
            low, high = result["like"]["P"]
            print(f"  For the agent: the servos hold their places with P {low:.0f}{f' to {high:.0f}' if high > low else ''}. The factory writes 32, the software of the arm's kit 16. At 16 they push half as hard and sag twice as far.")
        if "weighed" in result["measured"]:
            print(loads(result["measured"]["weighed"]))
    if "mu_scale" in result["measured"]:
        print("\n" + grip(result["measured"]["mu_scale"]))
    print("\n" + last_words(folder, result))
    if "for_the_agent" in result:
        print(f"\nFor the agent, not for you (it is in {folder}/fit.json too):\n  " + "\n  ".join(result["for_the_agent"]))
