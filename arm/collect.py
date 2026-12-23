"""Finished queue batches -> the data files in arm/results/ and a short text.

    python -m arm.collect 08            batches pkg4-fault08, pkg4-replay08, ... Unfinished ones are named and leave their file alone.
    python -m arm.collect 08 --print    text only
"""
import json
import sys

from simq import store

from . import faults, predict, sweep
from .kin import HERE

JOBS = dict(fault=3, replay=1, named=1, cast=3, sweep=21, sweepplain=1, cal=4, mile=6)        # how many each batch of the last order has


def calibration(batch):
    """How often the fitted intervals held the truth of hidden mock arms, over all jobs."""
    inside, stops = {}, 0
    for r in store.results(batch):
        for k, (a, b) in r["record"]["inside"].items():
            was = inside.get(k, (0, 0))
            inside[k] = (was[0] + a, was[1] + b)
        stops += sum(x["stop"] not in (None, ["done", "finished"]) for x in r["record"]["rows"])
    return dict(batch=batch, source="mock", simulated=True, held_the_truth=inside, calibrations_that_stopped=stops)


def milestone(batch):
    """Calibrate a hidden mock arm, predict from the fit, play 20 tries, compare."""
    keep = "object seed condition ranges assumed expected_rate per_arm worked tries within_15_points stopped refused".split()
    return dict(batch=batch, source="mock", simulated=True, rows=[{k: r["record"][k] for k in keep if k in r["record"]} for r in store.results(batch)])


def replays(batch):
    return dict(batch=batch, source="mock", simulated=True, replays=[x for r in store.results(batch) for x in ({k: v for k, v in x.items() if k != "record"} for x in r["record"]["replays"])])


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
            yield f"{k}: {o['worked']} of {o['of']} worked, {o['without_touching_the_table']} without an accidental touch, arms from {min(o['per_arm'])} to {max(o['per_arm'])} of 20"
    elif kind in ("sweep", "sweepplain"):
        for k, o in z["objects"].items():
            if o["effect"]:
                yield f"{k}: {o['worked']} of {o['of']} worked over {o['arms']} arms, {o['clean']} clean. Loses most to: " + ", ".join(f"{e} {o['effect'][e]['loses']:.2f} {o['effect'][e]['loses_95']}" for e in o["order"][:5])
            for e, rows in o["lines"].items():
                if rows:
                    yield f"   {k}, {e} alone [value, worked, clean, tries]: {rows}"
    elif kind == "cal":
        yield f"intervals held the truth: {z['held_the_truth']}, stopped {z['calibrations_that_stopped']}"
    elif kind == "mile":
        for r in z["rows"]:
            yield f"{r['object']}, hidden arm {r['seed']}: expected {r.get('expected_rate')}, worked {r.get('worked')} of {r.get('tries')}, within 15 points: {r.get('within_15_points')}"


def main(suffix, save=True):
    make = dict(fault=("faults", faults.table), replay=("replay", replays), named=("stock_fit", sweep.fits), cast=("forecast", lambda b: predict.gather([b])),
                sweep=("sweep", sweep.table), sweepplain=("sweep_spoon_without_feeling", sweep.table), cal=("calibration", calibration), mile=("rehearsal", milestone))
    for kind, (name, table) in make.items():
        batch = f"pkg4-{kind}{suffix}"
        got = [r["status"] for r in store.results(batch)]
        print(f"{batch}: {got.count('done')} of {JOBS[kind]} jobs done")
        if got.count("done") < JOBS[kind]:
            continue
        z = table(batch)
        if save:
            (HERE / "results" / f"{name}.json").write_text(json.dumps(z, indent=1) + "\n")
        for line in tell(kind, z):
            print("  " + line)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    main(sys.argv[1], "--print" not in sys.argv)
