"""The success rate the simulator expects of the arm. Before the arm is calibrated it is a range over the errors nobody
can know yet; after the calibration it is frozen before anyone tries the arm.

    python -m arm.predict jobs [--fit fit.json --profile profile.json --sizes measurements.json] [--feel no] > jobs.jsonl        "no": for a spoon with a thick handle, if the lead says so (results/stand_in.json)
    python -m simq submit --batch NAME --track pkg4 --entry arm.predict:job --jobs jobs.jsonl
    python -m arm.predict range NAME... > arm/results/forecast.json              before the calibration
    python -m arm.predict freeze NAME... arm/predictions/ID.json                 after it; then commit that file

One arm keeps its zero errors, play, height and friction for all its tries, so a prediction is made of many
possible arms: each is drawn once from the error ranges and does the same 20 frozen tries. The mean over arms is
the expected rate; the spread between arms is what 20 real tries may show. "worked" is what the owner can see, "soft" also wants
that nothing pressed on the table with more than 10 N, "clean" that nothing but the feeling touched it at all. "turned" worked too: a plate that stands, but has rolled on in its rack (arm.trial.ROLLS). Ranges come from arm/fit.py. Keys the
fit could not give, and all keys before a calibration, use ASSUMED and the file says so.

``check`` is the gate of the trial runner: no committed file for this very code, jaw and servo profile, no try.
"""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

from . import robot, setup, trial
from .kin import HERE

FOLDER = HERE / "predictions"
TRIES, SEED, ARM_SEED = 20, 20261227, 91000
# Drawn anew on 24 December 2026, once the watches of arm/robot.py had been set for the fourth round. The numbers there and in the player were set by watching other
# tries, on the arms below 91000 and on the places that SEED 20261226 and those before it chose. No forecast since then uses those arms.
MARGIN = .15                        # the brief: within 15 points of the prediction
OPTIONS = {"spoon": {"feel": True}}     # of arm/player.py: a 5 mm thick handle leaves 1 mm for errors in height
# Not measured. Upper ends are the "mid" condition of score/error_injection.py.
BY_EYE = 50.                        # mrad, 3 degrees: how well somebody sees that two links are in line
ASSUMED = dict(pos_mm=[0., 5.], low_mm=[-3., 3.], zero_mrad=[0., 5.], play_mrad=[0., 15.], mu_scale=[.7, 1.],
               delay_ms=[0., 60.], load_noise=[.005, .03], friction_scale=[.5, 2.], jaw_zero_mrad=[-20., 20.], roll_mrad=[-30., 30.],
               read_ms=[5., 58.],       # guesses. read_ms: one reading of all seven servos, so that a cycle of the program lasts 40 to 62 ms
               gain=[16., 32.], big_Nm=[9.3, 20.6], gear_load=[0., .28], gear_mrad=[0., 15.], dead_ticks=[1., 1.])      # simbus.Published. gain: 16 is what the software of the arm's kit writes, 32 what the
#   factory does; the bridge reads it, so after the first connection it is known. gear_mrad: the data sheet promises at most 8.7, a bench measured 15


def frozen(kind, jaw="stock", sheet=None, size=None, zeros=None):
    """The 20 tries of one object: a fixed draw from those the planner accepts, repeated if there are fewer. zeros: see setup.mock_config."""
    good, bad = trial.tests(kind, robot.spec_for(setup.mock_config(jaw, zeros)), sheet, size)
    if not good:
        return [], len(bad)
    order = np.random.default_rng([SEED, trial.OBJECTS.index(kind)]).permutation(len(good))
    return [good[order[i % len(good)]] for i in range(TRIES)], len(bad)


def draw(ranges, arm):
    r = np.random.default_rng([arm, 77])
    return dict(name=f"arm{arm}", **{k: round(float(r.uniform(*ranges[k])), 4) for k in ASSUMED})


def counts(runs):
    why = {}
    for r in runs:
        key = "worked" if r["delivered"] else f"{r['cause']}:{r['events'][0] if r['events'] else 'misplaced'}"
        why[key] = why.get(key, 0) + 1
    turned = [r["delivered"] and not r["metrics"].get("unturned", True) for r in runs]         # a plate that stands, but has rolled on about its own axis: see trial.ROLLS
    soft = [r["delivered"] and max(r["metrics"].get("table_N", 0.), r["metrics"].get("touch_N", 0.)) <= trial.TOUCH_N for r in runs]
    return dict(worked=sum(r["delivered"] for r in runs), soft=sum(soft), clean=sum(r["strict"] for r in runs), turned=sum(turned), of=len(runs), why=why)


def job(p):
    """simq entry: object, ranges, arms (seeds), sheet or null, zeros of the built arm or null -> counts per possible arm, and without any error."""
    config = setup.mock_config(zeros=p.get("zeros"))
    sheet = None if p.get("sheet") is None else np.array(p["sheet"])
    tests, refused = frozen(p["object"], sheet=sheet, size=p.get("size"), zeros=p.get("zeros"))

    def twenty(condition, arm):
        return dict(condition=condition, **counts([trial.run(t, config, condition, 1000 * arm + i, sheet, arm, options=p["options"]) for i, t in enumerate(tests)]))
    out = dict(p, tests=tests, places_refused=refused, code=trial.plays_hash(), commit=trial.commit(),
               perfect=twenty(dict(name="none"), 0), arms=[dict(twenty(draw(p["ranges"], a), a), arm=a) for a in p["arms"]])
    return out


def measured_sizes(hand):
    """Sheet K3 in millimetres -> sizes as arm/player.py wants them, for the objects that are complete."""
    x = (hand or {}).get("sizes_mm", {})
    names = dict(block=("block_long", "block_short", "block_height"), spoon=("spoon_length", "spoon_width", "spoon_thick"), plate=("plate_diameter", "plate_height", "plate_base", "plate_rim"))
    out = {k: [1e-3 * float(np.mean(x[n])) for n in v] for k, v in names.items() if all(x.get(n) for n in v)}
    if "plate" in out:                  # measured lying flat over everything; the player counts from the middle of its wall below to the middle above
        out["plate"][1] -= out["plate"][3]
    return out


def jobs(fit=None, profile=None, hand=None, arms=20, options=OPTIONS):
    sizes = measured_sizes(hand)
    ranges, assumed, sheet = {k: list(v) for k, v in ASSUMED.items()}, list(ASSUMED), None
    if fit:
        ranges.update({k: v for k, v in fit["ranges"].items() if v})
        assumed = [k for k in ASSUMED if not fit["ranges"].get(k)]
        blind = [k for k in fit["unknown"] if k.startswith("zero_mrad.") and k.split(".")[1] not in ("shoulder_pan", "wrist_roll")]
        if blind:                                       # then they keep the zeros that somebody set by eye
            ranges["zero_mrad"][1] = max(ranges["zero_mrad"][1], BY_EYE)
            assumed.append(f"zero_mrad up to {BY_EYE:.0f}, for " + ", ".join(k.split(".")[1] for k in blind))
        sheet = fit["sheet"]
    real = bool(fit and fit["source"] == "real" and profile and profile.get("calibrated") is True)
    zeros = {str(j["servoId"]): j["zeroOffsetTicks"] for j in profile["joints"]} if profile else None      # they decide where each servo's scale ends
    return [dict(object=o, zeros=zeros, size=sizes.get(o), options=options.get(o, {}), jaw="stock", ranges=ranges, assumed=assumed, sheet=sheet, arms=list(range(ARM_SEED + 1, ARM_SEED + arms + 1)), calibrated=real,
                 profile=setup.profile_hash(profile) if profile else "mock") for o in trial.OBJECTS]


def gather(batches):
    """Queue results -> what the simulator expects, per object."""
    from simq import store
    rows = [r for b in batches for r in store.results(b)]
    bad = [r for r in rows if r.get("status") != "done"]
    if bad:
        raise SystemExit(f"{len(bad)} of {len(rows)} jobs did not finish")
    got = [r["record"] for r in rows]
    same = {json.dumps([g.get("zeros")] + [g[k] for k in ("jaw", "ranges", "assumed", "sheet", "calibrated", "profile", "code", "commit")]) for g in got}
    if len(same) != 1 or len({g["object"] for g in got}) != len(got):
        raise SystemExit("These jobs do not belong to one prediction")
    g, objects = got[0], {}
    for r in got:
        k = np.array([a["worked"] for a in r["arms"]])
        n = r["arms"][0]["of"]
        means = np.random.default_rng(SEED).choice(k / n, (4000, len(k))).mean(1)
        why = {}
        for a in r["arms"]:
            for c, m in a["why"].items():
                why[c] = why.get(c, 0) + m
        objects[r["object"]] = dict(
            expected_rate=round(float(k.mean() / n), 3), expected_rate_95=[round(float(x), 3) for x in np.quantile(means, (.025, .975))],
            worked=int(k.sum()), of=int(n * len(k)), without_touching_the_table=int(sum(a["clean"] for a in r["arms"])), per_arm=k.tolist(),
            twenty_tries_90=[int(np.quantile(k, .05, method="lower")), int(np.quantile(k, .95, method="higher"))],
            within_10_N=int(sum(a["soft"] for a in r["arms"])), worked_and_not_turned=int(sum(a["worked"] - a.get("turned", 0) for a in r["arms"])), different_places=len({(t["pick"], t["goal"], t["turn"]) for t in r["tests"]}),
            size_m=r.get("size"), options=r["options"], without_errors=[r["perfect"][k] for k in ("worked", "clean", "of")], outcomes=why, places_refused=r["places_refused"], tests=r["tests"])
    return dict(format="arm-prediction/1", status="calibrated" if g["calibrated"] else "uncalibrated", jaw=g["jaw"], profile=g["profile"], simulated=True,
                commit=g["commit"], code=g["code"], batches=batches, seed=SEED, arm_seeds=got[0]["arms"] and [a["arm"] for a in got[0]["arms"]], ranges=g["ranges"],
                assumed=g["assumed"], sheet=g["sheet"], margin=MARGIN, objects=objects)


def check(path, config, kind):
    """-> the prediction, or setup.Refused."""
    path = Path(path).resolve()
    git = lambda *a: subprocess.run(["git", "-C", str(HERE.parent), *a], capture_output=True, text=True)
    if FOLDER not in path.parents or not path.exists():
        raise setup.Refused(f"No prediction at {path}. Predictions live in {FOLDER}.")
    name = path.relative_to(HERE.parent).as_posix()
    if git("cat-file", "-e", f"HEAD:{name}").returncode or git("diff", "--quiet", "HEAD", "--", name).returncode:
        raise setup.Refused(f"{name} is not committed as it stands. Commit the prediction before the first try.")
    p = json.loads(path.read_text())
    if p["code"] != trial.plays_hash():
        raise setup.Refused("The code that plans, plays or simulates has changed since this prediction. Predict again.")
    if p["jaw"] != config.jaw or kind not in p["objects"]:
        raise setup.Refused(f"This prediction is for the {p['jaw']} jaw and {sorted(p['objects'])}.")
    if config.source == "real" and (p["status"] != "calibrated" or p["profile"] != setup.profile_hash(config.profile)):
        raise setup.Refused("The real arm needs a prediction made from its own calibration and this servo profile.")
    if not p["objects"][kind]["tests"]:
        raise setup.Refused(f"The planner found no place for the {kind}.")
    return p


def main():
    do = sys.argv[1] if len(sys.argv) > 1 else ""
    if do == "jobs":
        opt = dict(zip(sys.argv[2::2], sys.argv[3::2]))
        load = lambda k: json.loads(Path(opt[k]).read_text()) if k in opt else None
        for p in jobs(load("--fit"), load("--profile"), load("--sizes"), options=OPTIONS if opt.get("--feel") != "no" else {k: v for k, v in OPTIONS.items() if "feel" not in v}):
            print(json.dumps(p))
    elif do == "range" and len(sys.argv) > 2:
        print(json.dumps(gather(sys.argv[2:]), indent=1))
    elif do == "freeze" and len(sys.argv) > 3:
        out, p = Path(sys.argv[-1]), gather(sys.argv[2:-1])
        if p["status"] != "calibrated":
            raise SystemExit("Predictions are frozen after the calibration only. Use range for an arm that is not calibrated.")
        out.parent.mkdir(exist_ok=True)
        with open(out, "x") as f:                       # a prediction is never overwritten
            json.dump(p, f, indent=1)
            f.write("\n")
        print(f"Wrote {out}. Commit it before the first try.")
    else:
        raise SystemExit(__doc__)


if __name__ == "__main__":
    main()
