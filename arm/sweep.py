"""Which unknown of the built arm the success rate depends on most. That one is measured first.

    python -m arm.sweep jobs [spoon] > jobs.jsonl;  python -m simq submit --batch NAME --track pkg4 --entry arm.sweep:job --jobs jobs.jsonl --timeout 1200
    python -m arm.sweep table NAME > arm/results/sweep.json
    python -m arm.sweep fits [NAME] > arm/results/stock_fit.json     does each object fit the hinge jaw? From geometry, and beside it the tries of a batch of arm.sweep:named

Two designs. "lines": one error at a time, the others zero, a new possible arm for every try. "cloud": possible arms with every
error drawn at once from WIDE, ten tries each; an error matters if the arms in one third of its range do worse than those in
another third while all others vary. The made-up servos here are still the older ones, stiffer than any that others have measured (arm/simbus.py): P value, strength and gear friction are not among the errors,
so these counts are kinder than arm/results/forecast.json, above all to the spoon.
"""
import json
import sys

import numpy as np

from . import player, predict, robot, setup, trial

# Wider than any arm should be after its calibration. A sign means a direction; zero_mrad draws each joint's sign itself, and roll_mrad comes on top of it at the wrist roll.
WIDE = dict(pos_mm=[0., 15.], low_mm=[-6., 6.], zero_mrad=[0., 20.], play_mrad=[0., 30.], delay_ms=[0., 120.], load_noise=[.005, .10],
            friction_scale=[.3, 3.], mu_scale=[.4, 1.2], jaw_zero_mrad=[-40., 40.], roll_mrad=[-70., 70.],
            read_ms=[5., 58.])      # as wide as arm.robot gives torque at all: a cycle of 40 to 62 ms
LINES = dict(pos_mm=(3, 6, 10, 15), low_mm=(-6, -3, -1.5, 1.5, 3, 6), zero_mrad=(3, 6, 12, 20), play_mrad=(5, 10, 20, 30), delay_ms=(30, 60, 120, 200),
             load_noise=(.02, .05, .10, .15), friction_scale=(.3, 2, 3, 5), mu_scale=(.4, .55, .7, .85, 1.2), jaw_zero_mrad=(-40, -20, 20, 40), roll_mrad=(-70, -35, 35, 70), read_ms=(18, 36, 50, 58))
ARMS, TRIES, PER_JOB = 200, 10, 100
NAMED = "none", "tuned", "mid", "firstbuild"        # of score/conditions.py
WOODEN = (.200, .012, .010)     # m, assumed: a wooden spoon to use instead if the owner agrees; length, handle width and thickness
PLAYED = (("block", "block", None, {}), ("spoon", "spoon", None, {"feel": True}), ("spoon_without_feeling", "spoon", None, {}), ("wooden_spoon", "spoon", WOODEN, {"feel": True}),
          ("wooden_spoon_without_feeling", "spoon", WOODEN, {}), ("plate", "plate", None, {}))


def job(p):
    """simq entry. p: object, and either arms (seeds of the cloud) or lines (names of errors), and options of the player."""
    config, (tests, _), out = setup.mock_config(), predict.frozen(p["object"]), []
    how = p.get("options", {})
    for arm in p.get("arms", ()):
        c = {k: round(float(np.random.default_rng([arm, i, 78]).uniform(*v)), 4) for i, (k, v) in enumerate(WIDE.items())}
        runs = [trial.run(tests[(arm + i) % len(tests)], config, c, 1000 * arm + i, arm=arm, options=how) for i in range(TRIES)]
        out.append(dict(arm=arm, condition=c, **predict.counts(runs)))
    for key in p.get("lines", ()):
        for v in LINES[key]:
            runs = [trial.run(t, config, {key: v}, 5000 + i, arm=5000 + i, options=how) for i, t in enumerate(tests)]
            out.append(dict(line=key, value=v, **predict.counts(runs)))
    return dict(p, rows=out, code=trial.plays_hash())


def named(p):
    """simq entry: 20 tries of every row of PLAYED under package 2's named error conditions, a new possible arm for every try."""
    from score.conditions import CONDITIONS
    config, rows = setup.mock_config(), []
    for what, o, size, how in PLAYED:
        tests = predict.frozen(o, size=size)[0]
        for name in NAMED:
            c = CONDITIONS[name].record()
            rows.append(dict(what=what, object=o, size=size, condition=name, options=how, **predict.counts([trial.run(t, config, c, 7000 + i, arm=7000 + i, options=how) for i, t in enumerate(tests)])))
    return dict(rows=rows, code=trial.plays_hash())


def jobs(only=None):
    """Every object as the trials will play it, or one object with a player without options."""
    for o in [only] if only else trial.OBJECTS:
        more = {} if only else dict(options=predict.OPTIONS.get(o, {}))
        for a in range(0, ARMS, PER_JOB):
            yield dict(object=o, arms=list(range(a + 1, a + PER_JOB + 1)), **more)
        yield dict(object=o, lines=tuple(LINES), **more)


def thirds(rows, key):
    """Success in the thirds of one error's range, and the largest difference between two thirds with its 95% bootstrap interval over arms."""
    x, y = np.array([r["condition"][key] for r in rows]), np.array([r["worked"] / r["of"] for r in rows])
    lo, hi = WIDE[key]
    part = np.clip(((x - lo) / (hi - lo) * 3).astype(int), 0, 2)
    rate = np.array([y[part == i].mean() for i in range(3)])
    a, b = int(rate.argmax()), int(rate.argmin())
    r = np.random.default_rng(0)
    gaps = [r.choice(y[part == a], (part == a).sum()).mean() - r.choice(y[part == b], (part == b).sum()).mean() for _ in range(2000)]
    edges = np.linspace(lo, hi, 4).round(3).tolist()
    return dict(rate_by_third=rate.round(3).tolist(), thirds=[edges[i:i + 2] for i in range(3)], arms=[int((part == i).sum()) for i in range(3)],
                loses=round(float(rate[a] - rate[b]), 3), loses_95=np.quantile(gaps, (.025, .975)).round(3).tolist())


def by_chance(rows, rounds=2000):
    """What the errors would seem to lose if none of them mattered: the arms' results are dealt out to the arms at random, again and again. -> the 95th percentile
    of the largest of all losses. The best third minus the worst is never negative, so errors that do nothing still give a ranking."""
    y, r = np.array([x["worked"] / x["of"] for x in rows]), np.random.default_rng(1)
    parts = [np.clip(((np.array([x["condition"][k] for x in rows]) - lo) / (hi - lo) * 3).astype(int), 0, 2) for k, (lo, hi) in WIDE.items()]
    member = np.array([[(p == i) / max(1, (p == i).sum()) for i in range(3)] for p in parts])
    return round(float(np.quantile([np.ptp(member @ r.permutation(y), axis=1).max() for _ in range(rounds)], .95)), 3)


def table(batch):
    from simq import store
    return table_of(batch, store.results(batch))


def table_of(batch, got):
    done, out = [g for g in got if g["status"] == "done"], {}
    for o in trial.OBJECTS:
        rows = [r for g in done if g["record"]["object"] == o for r in g["record"]["rows"]]
        cloud, why = [r for r in rows if "arm" in r], {}
        for r in cloud:
            for k, n in r["why"].items():
                why[k] = why.get(k, 0) + n
        effect = {k: thirds(cloud, k) for k in WIDE} if len(cloud) >= 30 else {}
        order = sorted(effect, key=lambda k: -effect[k]["loses"])
        chance = by_chance(cloud) if effect else None
        out[o] = dict(arms=len(cloud), worked=sum(r["worked"] for r in cloud), clean=sum(r["clean"] for r in cloud), of=sum(r["of"] for r in cloud), outcomes=why,
                      chance=chance, matters=[k for k in order if effect[k]["loses"] > chance], order=order, effect=effect,
                      lines={k: [[r["value"], r["worked"], r["clean"], r["of"]] for r in rows if r.get("line") == k] for k in LINES})
    return dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["record"]["code"] for g in done}),
                jobs=[len(done), len(got)], options={g["record"]["object"]: g["record"].get("options", {}) for g in done}, ranges=WIDE,
                note="Mock arm only. lines: value, tries that worked, worked without touching the table, tries. loses: best minus worst third. chance: what the largest of as many errors that do nothing would seem to lose, in 95 of 100 cases. Only the errors in matters are above it; the rest of order is not a ranking.", objects=out)


MOTION = "delay_ms", "load_noise", "friction_scale"      # only the slow motion shows these; read_ms is known at the first connection. The touches show all others but mu_scale, which sheet K5 gives


def first_day(z):
    """What the ranking says about the order of the owner's page. The touches always come first: without zeros no torque comes on. The slow motion comes
    before the tries of an object if one of the errors that only it shows loses more there than every other error, and at least 10 points. That rule was
    written before pkg4-sweep15 had a result. It forgot the grip of the bare fingers, which that batch then put first for the block; the same words now
    hold for sheet K5. In pkg4-sweep40, after the watches for quiet faults were built, the noise of the load readings came first, so the slow motion now comes before
    the block. In pkg4-sweep50 the block depended most on the grip again and the spoon on the delay, which asks for the same order."""
    for o, x in z["objects"].items():
        worst = x["order"][0] if x["effect"] else None
        if worst and x["effect"][worst]["loses"] >= max(.10, x["chance"]) and worst in (*MOTION, "mu_scale"):
            yield f"{o}: {'slow motion' if worst in MOTION else 'sheet K5'} before its tries, it depends most on {worst}"
        elif worst:
            yield f"{o}: the touches are enough, it depends most on {worst}"


# --- does it fit? ------------------------------------------------------------------------------
ENTRY = 2.                      # mm that should stay free on each side while the fingers go in (arm/results/p4_hinge.json)


def grasp(test):
    """At one frozen grasp, in mm and mm per mrad: free height under the hand while it closes, height of the object above the fixed tip, and how
    much one joint error of 1 mrad each, added as squares, moves the tip across the jaws and in height."""
    kin, spec = trial.kinematics("stock"), robot.spec_for(setup.mock_config())
    s = player.plan(trial.place(test, trial.nominal_sheet()), spec, kin)[1]
    q, (dx, dz, _) = s.path[-1], kin.finger
    p, R = kin.fk(q)
    J = np.array([(kin.fk(q + d)[0] - p) / 1e-4 for d in 1e-4 * np.eye(6)])     # m per rad = mm per mrad
    low = player.Hand(kin).low(q, s.open_m, 0.)
    return 1e3 * low, 1e3 * ((test["size"] or player.SIZES[test["object"]])[2] - (p + dx * R[:, 1] + dz * R[:, 0])[2]), np.linalg.norm(J @ R[:, 1]), np.linalg.norm(J[:, 2])


def fits(batch=None):
    """Gap needed, gap available and margin per object under package 2's error conditions, and what the mock did under the same ones."""
    from score.conditions import CONDITIONS
    from simq import store
    out, played = {}, [r for g in (store.results(batch) if batch else ()) if g["status"] == "done" for r in g["record"]["rows"]]
    # width across the jaws, widest usable gap (block and plate: what the planner lets the jaw open; spoon: moving tip still 1 mm below the
    # top of the handle), and how much of the object the fixed finger must still cover, mm
    for kind, (width, have, cover, about) in dict(
            block=(34., 80., 10., "wooden block 43 x 34 x 52 mm, gripped across 34 mm; across 43 mm every side margin is 4.5 mm less"),
            spoon=(12.6, 41.3, 1., "handle 12.6 mm wide and 5 mm thick, lying flat"),
            wooden_spoon=(12., 41.3, 1., "not one of the three objects: suggested instead of the spoon, handle 12 mm wide and 10 mm thick (assumed size)"),
            plate=(5., 80., None, "rim of a 160 mm plate with a 5 mm wall, standing in a rack; the table is not involved")).items():
        _, o, size, _ = next(x for x in PLAYED if x[0] == kind)
        low, over, side1, up1 = np.array([grasp(t) for t in predict.frozen(o, size=size)[0]]).T
        room = None if cover is None else (float(low.min()), float(over.min() - cover))
        out[kind] = o = dict(what=about, gap_needed_mm=width + 2. * ENTRY, gap_available_mm=have, gap_opened_mm=min(80., width + 2e3 * player.SIDE[o]),
                 may_be_too_low_mm=room and round(room[0], 1), may_be_too_high_mm=room and round(room[1], 1), conditions={})
        for name in NAMED:
            c = CONDITIONS[name].record()
            joint = float(np.hypot(c["zero_mrad"] / np.sqrt(3.), .5 * c["play_mrad"]))      # one standard deviation; play sits on one flank
            wrong, high = c["pos_mm"] + 2. * joint * float(side1.mean()), c["low_mm"] + 2. * joint * float(up1.mean())
            free = .5 * (o["gap_opened_mm"] - width) - wrong
            o["conditions"][name] = dict(side_error_mm=round(wrong, 1), side_margin_mm=round(free, 1), height_error_mm=round(high, 1),
                                         height_margin_mm=room and round(min(room[0] - high, room[1] - (high - c["low_mm"])), 1),
                                         mock_tries=[[r["worked"], r["clean"], r["of"]] for r in played if (r["what"], r["condition"]) == (kind, name)],
                                         mock_tries_without_feeling=[[r["worked"], r["clean"], r["of"]] for r in played if (r["what"], r["condition"]) == (kind + "_without_feeling", name)],
                                         fits=bool(free >= 0. and (room is None or min(room[0] - high, room[1] - (high - c["low_mm"])) >= 0.)))
    fine = lambda k: [n for n, c in out[k]["conditions"].items() if c["fits"]]
    out["block"]["verdict"] = f"Fits under {', '.join(fine('block'))}."
    out["spoon"]["verdict"] = (f"Sideways yes; in height only under {', '.join(fine('spoon'))}: it has to feel for the table. An object that fits better: a wooden spoon with a handle "
                               "about 12 mm wide and 10 mm thick, see wooden_spoon.")
    out["wooden_spoon"]["verdict"] = f"Fits under {', '.join(fine('wooden_spoon'))} by geometry. Each condition shows the mock's tries with and without feeling for the table."
    out["plate"]["verdict"] = (f"This small plate in a rack fits under {', '.join(fine('plate'))}. The 210 mm, 0.38 kg plate of the home scenes does not work: flat on the table its rim fits "
                               "the gap, but holding it level needs about 2.2 N m at the jaw against 1.77 available (estimate), and upright none of the 9 places is in reach.")
    return dict(note="Computed from CAD, not measured. An error is pos_mm (side) or low_mm (height) of the condition plus two standard deviations of what its joint zeros and play "
                     "do at the frozen grasps. Friction pads on the fingers, if fitted, make every gap smaller.", source="arm/results/p4_hinge.json, arm/models/stock_jaw.json",
                entry_clearance_mm=ENTRY, batch=batch, mock_tries="tries that worked, worked without an accidental touch, tries", objects=out)


if __name__ == "__main__":
    do = sys.argv[1] if len(sys.argv) > 1 else ""
    if do == "jobs":
        print("\n".join(json.dumps(j) for j in jobs(*sys.argv[2:3])))
    elif do == "fits":
        print(json.dumps(fits(*sys.argv[2:3]), indent=1))
    elif do == "table" and len(sys.argv) > 2:
        print(json.dumps(table(sys.argv[2]), indent=1))
    else:
        raise SystemExit(__doc__)
