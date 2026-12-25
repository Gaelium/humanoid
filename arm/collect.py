"""Finished queue batches -> the data files in arm/results/ and a short text.

    python -m arm.collect 30 feel=12 reg=12              batches pkg4-cast30, ..., pkg4-feel12, ... Unfinished ones are named and leave their file alone.
    python -m arm.collect 30 feel=12 reg=12 --print      text only
"""
import json
import sys

import numpy as np

from simq import store

from . import faults, predict, sweep, trial, watch
from .kin import HERE

JOBS = dict(fault=3, replay=1, named=1, cast=3, sweep=9, sweepplain=1, cal=6, day=10, dayfirst=5, calnoise=1, watch=12, pace=18, horns=3, feel=12, reg=30)       # how many each batch of the last order has
BEFORE = "int-h5reg2"           # the lead's 30 requests, two conditions each, before this track changed rig/play.py and rig/api.py
CLIPS = "The mock block and the mock spoon: in the rehearsal batch the job of that object with the lowest seed, its first try. The fault: in the fault batch the first kind in the order of arm.faults.KINDS at the moment \"carrying\"."
# Fixed on 23 December 2026, before any run of these batches had begun, for clip 6 of the film plan. Whether the try worked plays no part in it. The batches were
# pkg4-mile15 and pkg4-fault16. arm/results/clip6.json stays as it is: its clips are replayed from the commits of their own runs, so later batches change no clip.


def calibration(batch):
    """How often the fitted intervals held the truth of hidden mock arms, over all jobs."""
    inside, stops = {}, 0
    for r in store.results(batch):
        for k, (a, b) in r["record"]["inside"].items():
            was = inside.get(k, (0, 0))
            inside[k] = (was[0] + a, was[1] + b)
        stops += sum(x["stop"] not in (None, ["done", "finished"]) for x in r["record"]["rows"])
    return dict(batch=batch, source="mock", simulated=True, held_the_truth=inside, calibrations_that_stopped=stops)


def days(batch):
    """The owner's first day on hidden arms (arm.run:day). A miss: fewer than 16 of 20 tries worked. Was the owner told before the first try that few would?"""
    rows, tally = [], dict(objects=0, misses=0, misses_told_before=0, told_but_worked=0, within_15_points=0)
    for r in (g["record"] for g in store.results(batch) if g["status"] == "done"):
        row = {k: r.get(k) for k in ("seed", "how", "condition", "joint_check", "said", "zero_left_mrad", "slow_motion", "slow_motion_said", "weighed")}
        row["objects"] = {}
        for o, x in r["objects"].items():
            row["objects"][o] = z = {k: x[k] for k in ("worked", "of", "expected_rate", "per_arm", "warned", "said", "why", "details", "ranges", "assumed", "places_refused")}
            if x["of"]:
                miss = x["worked"] < 16
                z["within_15_points"] = abs(x["worked"] / x["of"] - x["expected_rate"]) <= predict.MARGIN + 1e-9
                for k, v in dict(objects=1, misses=miss, misses_told_before=miss and x["warned"], told_but_worked=not miss and x["warned"], within_15_points=z["within_15_points"]).items():
                    tally[k] += bool(v)
        rows.append(row)
    return dict(batch=batch, source="mock", simulated=True, tally=tally, rows=rows)


def horns(batch):
    """Hidden arms whose horns were screwed on by hand (arm.calibrate:built): how many the joint check lets through, and what these did afterwards."""
    out = {}
    for r in (g["record"] for g in store.results(batch) if g["status"] == "done"):
        o = out.setdefault(str(r["deg"]), dict(arms=0, passed=0, narrower=0, tries={}, stops={}, refused=[]))
        for x in r["rows"]:
            o["arms"], o["passed"], o["narrower"] = o["arms"] + 1, o["passed"] + x["ok"], o["narrower"] + bool(x["own_range_deg"] and x["ok"])
            if not x["ok"]:
                o["refused"].append({k: x[k] for k in ("seed", "horns_deg", "ends_of_scale", "said")})
            for t in x.get("tries", ()):
                z = o["tries"].setdefault(t["object"], [0, 0])
                z[0], z[1] = z[0] + t["worked"], z[1] + 1
                if t["refusal"] or t["stop"] != "done":
                    why = t["refusal"] or t["detail"]
                    o["stops"][why] = o["stops"].get(why, 0) + 1
    return dict(batch=batch, source="mock", simulated=True, note="By standard deviation of the horns in degrees. narrower: passed with a range of its own for at least one joint. tries: worked, tries.", degrees=dict(sorted(out.items(), key=lambda x: -float(x[0]))))


def replays(batch):
    return dict(batch=batch, source="mock", simulated=True, replays=[x for r in store.results(batch) for x in ({k: v for k, v in x.items() if k != "record"} for x in r["record"]["replays"])])


def feeling(batch):
    """The two ways to feel for the table, and none, on the same tries. The way with more tries that worked without a press above 10 N, over all four mixes of
    load noise and delay, stays; if two are equal, the one with the lower highest force. Fixed before the batch began. The entry that made these runs,
    arm.sweep:feeling, and the way that lost, control/arm.py, are in commit 9a455b2."""
    rows, ways = [], {}
    for r in (r["record"] for r in store.results(batch)):
        force = np.maximum(r["touch_N"], r["table_N"])
        rows.append(dict({k: r[k] for k in ("way", "noise", "delay_ms", "worked", "soft", "clean", "of", "why")}, highest_N=round(float(force.max()), 1), median_N=round(float(np.median(force)), 1), over_10_N=int((force > trial.TOUCH_N).sum())))
        w = ways.setdefault(r["way"], dict(worked=0, soft=0, of=0, over_10_N=0, highest_N=0.))
        for k in ("worked", "soft", "of", "over_10_N"):
            w[k] += rows[-1][k]
        w["highest_N"] = max(w["highest_N"], rows[-1]["highest_N"])
    best = min((w for w in ways if w != "none"), key=lambda w: (-ways[w]["soft"], ways[w]["highest_N"]))
    return dict(batch=batch, source="mock", simulated=True, limit_N=trial.TOUCH_N, ways=ways, keep=best, rows=rows)


def regression(batch):
    """Final states of the simulated home robot, one by one, against the same runs before this track's change."""
    ends = lambda b: {(r["request"]["index"], r["controller"], r["condition"]["name"]): (r["hashes"].get("final"), r["refusal"]) for g in store.results(b) if g["status"] == "done" for r in g["record"]["runs"]}
    old, new = ends(BEFORE), ends(batch)
    return dict(batch=batch, before=BEFORE, simulated=True, equal=sum(new.get(k) == v for k, v in old.items()), of=len(old), refused_in_planning=sum(v[0] is None for v in old.values()), different=sorted(map(list, (k for k, v in old.items() if new.get(k) != v))))


def clip6(mile, fault):
    """What the film track needs for clip 6, picked by CLIPS. final: arm.replay.again repeats that try to this very state. The fault ran on the wall clock,
    which no replay can repeat exactly: its log is played into the same scene, and arm.replay.replay says how far the readings differ."""
    out, runs = {}, [(g["commit"], g["record"]) for g in store.results(mile)]
    for o in ("block", "spoon"):
        commit, r = min(((c, r) for c, r in runs if r["object"] == o), key=lambda x: x[1]["seed"])
        out[f"6-mock-{o}"] = dict(r["first_try"], batch=mile, commit=commit, hidden_arm=r["seed"], options=r["runs"][0]["options"], worked=r["runs"][0]["delivered"], cause=r["runs"][0]["cause"])
    order = list(faults.KINDS)
    commit, r = min(((g["commit"], r) for g in store.results(fault) for r in g["record"]["runs"] if r["metrics"]["fault"]["moment"] == "carrying" and r["metrics"]["fault"]["injected_in"]), key=lambda x: order.index(x[1]["metrics"]["fault"]["kind"]))
    f = r["metrics"]["fault"]
    out["6-mock-fault"] = dict(f["film"], final=None, batch=fault, commit=commit, options=r["options"], fault=f["kind"], moment=f["moment"], stopped_after_ms=f["to_stop_ms"], stop=r["metrics"]["stop"], ok=f["ok"])
    return dict(rule=CLIPS, source="mock", simulated=True, clips=out)


def tell(kind, z):
    if kind == "fault":
        yield f"{z['ok']} of {z['of']} faults stopped the loop as they should"
    elif kind == "replay":
        for x in z["replays"]:
            yield f"{x['test']['object']}: joints differ by at most {max(x['with_its_errors']['rms_mrad'])} mrad rms with the arm's errors, {max(x['without']['rms_mrad'])} without"
    elif kind == "named":
        for k, o in z["objects"].items():
            yield f"{k}: " + ", ".join(f"{n} {c['mock_tries'] or '-'} fits {c['fits']}" for n, c in o["conditions"].items()) + " [worked, clean, tries]"
    elif kind == "cast":
        for k, o in z["objects"].items():
            yield (f"{k}: {o['worked']} of {o['of']} worked, {o['within_10_N']} with no press above 10 N, {o['without_touching_the_table']} without an accidental touch, "
                   f"arms from {min(o['per_arm'])} to {max(o['per_arm'])} of 20, {o['different_places']} different places")
    elif kind in ("sweep", "sweepplain"):
        for k, o in z["objects"].items():
            if o["effect"]:
                yield f"{k}: {o['worked']} of {o['of']} worked over {o['arms']} arms, {o['clean']} clean. By chance an error seems to lose up to {o['chance']:.2f}. More than that: " + (", ".join(f"{e} {o['effect'][e]['loses']:.2f} {o['effect'][e]['loses_95']}" for e in o["matters"]) or "none")
            for e, rows in o["lines"].items():
                if rows:
                    yield f"   {k}, {e} alone [value, worked, clean, tries]: {rows}"
        if kind == "sweep":
            yield from sweep.first_day(z)
    elif kind in ("cal", "calnoise"):
        yield f"intervals held the truth: {z['held_the_truth']}, stopped {z['calibrations_that_stopped']}"
    elif kind in ("day", "dayfirst"):
        for r in z["rows"]:
            yield f"{r['how']}, arm {r['seed']}, joint check {r['joint_check']}, slow motion {r['slow_motion']}: " + ", ".join(f"{o} expected {x['expected_rate']}, worked {x['worked']} of {x['of']}{', told before' if x['warned'] else ''}" for o, x in r["objects"].items())
        yield str(z["tally"])
    elif kind == "horns":
        for d, x in z["degrees"].items():
            yield f"horns {d} degrees off: {x['passed']} of {x['arms']} arms pass the joint check, {x['narrower']} with a narrower range; tries {x['tries']}, stops {x['stops']}"
    elif kind == "watch":
        for k, o in [*((f"good tries, {k}", o) for k, o in z["good"].items()), *((f"good tries at {k} ms per cycle", o) for k, o in z["pace"].items()), (f"good tries on the wall clock, {z.get('clock_cycle_ms')}", z["clock"])]:
            yield f"{k}: " + ", ".join(f"{n} worked {x['worked']} of {x['tries']}, stopped for nothing {x['needless']}, against something {x['hit']} {x['why'] or ''}" for n, x in o.items())
        for k, o in z["rules"].items():
            yield f"rule {k}, {o['does']}: " + ", ".join(f"{m} {x['came']} times, by {x['stopped_by']}, held {x['held']}, sinks {x['holds_mm']} mm, falls {x['falls_mm']} mm" for m, x in o.items() if m != "does")
        for k, o in z["quiet"].items():
            yield f"{k}: " + ", ".join(f"{m} {x['noticed']} of {x['came']} in {x['to_stop_ms']} ms, tip {x['tip_mm']} mm, {x['table_N']} N" for m, x in o.items())
    elif kind == "feel":
        for way, w in z["ways"].items():
            yield f"{way}: {w['soft']} of {w['of']} worked with no press above 10 N, {w['worked']} worked, {w['over_10_N']} pressed harder, at most {w['highest_N']} N"
        for r in z["rows"]:
            yield f"   {r['way']}, load noise {r['noise']}, delay {r['delay_ms']:.0f} ms: {r['soft']} of {r['of']}, worked {r['worked']}, at most {r['highest_N']} N"
        yield f"keep: {z['keep']}"
    elif kind == "reg":
        yield f"{z['equal']} of {z['of']} runs end as in {z['before']}: {z['of'] - z['refused_in_planning']} in the same final state, {z['refused_in_planning']} refused in planning for the same reason" if z["equal"] == z["of"] else f"{z['equal']} of {z['of']} runs end as in {z['before']}; different: {z['different']}"


def main(suffix, save=True, others={}):
    make = dict(fault=("faults", faults.table), replay=("replay", replays), named=("stock_fit", sweep.fits), cast=("forecast", lambda b: predict.gather([b])),
                sweep=("sweep", sweep.table), sweepplain=("sweep_spoon_without_feeling", sweep.table), cal=("calibration", calibration), day=("rehearsal", days),
                dayfirst=("rehearsal_slow_motion_first", days), calnoise=("calibration_load_noise", calibration),
                watch=("watch", lambda b: watch.summary([b, b.replace("watch", "pace")], [*store.results(b), *store.results(b.replace("watch", "pace"))])), horns=("horns", horns), feel=("feeling", feeling), reg=("regression", regression))
    for kind, (name, table) in make.items():
        batch = f"pkg4-{kind}{others.get(kind, suffix)}"
        got = [r["status"] for r in store.results(batch)]
        print(f"{batch}: {got.count('done')} of {JOBS[kind]} jobs done")
        if got.count("done") < JOBS[kind] or kind == "watch" and sum(r["status"] == "done" for r in store.results(batch.replace("watch", "pace"))) < JOBS["pace"]:
            continue
        z = table(batch)
        if save:
            (HERE / "results" / f"{name}.json").write_text(json.dumps(z, indent=1) + "\n")
        for line in tell(kind, z):
            print("  " + line)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    main(sys.argv[1], "--print" not in sys.argv, dict(x.split("=") for x in sys.argv[2:] if "=" in x))
