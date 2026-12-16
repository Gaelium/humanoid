"""One public plate request with a controlled series-drive rate comparison."""
import argparse
import csv
from copy import deepcopy
import gc
import json
import sys
import time

from cx import frozen
from robot.ledger import canonical

from . import audit, closure, optics, policy, reactions, study

BATCH = "cxplate01"
OUT = study.SCRATCH/BATCH
METHODS = ("S", "R")
FILES = ("cxsense/plate.py", "cxsense/plate_protocol.md", "cxsense/closure.py", "cxsense/reactions.py",
         "cxsense/tape.py", "cxsense/cxview02.csv",
         "cx/__init__.py", "cx/frozen.py", "cx/reference.py", "scripts/transfer_set.py",
         "scripts/house_trials.py", "scripts/challenges.py", "scenes/sightmove.json", "scenes/sidescan.json")


def jobs():
    return {f"{method}/{mode}": (method, mode) for mode in closure.RATES for method in METHODS}


def metadata(source):
    for name in ("sightmove", "sidescan"):
        key = f"scenes/{name}.json"
        if (study.ROOT/key).read_bytes() != audit.git_file(audit.CHECKPOINT, key):
            raise ValueError("Modified G8 input")
    spec = dict(task="plate", cell="room", choices=list(jobs()), fable=audit.FABLE,
                reviewed_modules_sha256=source)
    return study.identity(BATCH, spec, [study.ROOT/p for p in FILES])


def select(sight, brief, frame, method):
    """This planner boundary excludes the environment, channel seed and scorer."""
    if (set(brief) - {"task", "camera_mount", "design", "load_audit", "dt", "variant", "mode", "seed"}
            or brief["task"] != "plate" or brief["mode"] != "M" or brief["seed"] != 0):
        raise ValueError("Unexpected selection inputs")
    start = time.perf_counter()
    if method == "S":
        room, _ = sight.estimate("plate", frame.camera, frame.image, sides=True)
    else:
        room, _ = policy.estimate("plate", (frame,))
    estimate_s = time.perf_counter()-start
    cpu = time.process_time()
    _, program, info = sight.plan(brief, room, {})
    info.update(plan_cpu_s=round(time.process_time()-cpu, 6), estimation_s=round(estimate_s, 6))
    if not program or not program.feedback or program.feedback.prog is not program:
        raise ValueError("Expected the original wrist-landing program")
    grip = program.segments[program.names.index("Grip")]
    if abs(grip.t1-grip.t0-.005*closure.WINDOW) > 1.e-9 or grip.grip != "ab":
        raise ValueError("Unexpected grip window")
    return room, program, info


class Run:
    def __init__(self):
        from fable import execute, sight
        self.sight, self.execute = sight, execute
        self.plans = {}

    def prepare(self):
        sight = self.sight
        case, = sight.requests(tasks={"plate"}, cells={"room"})
        c = sight.inherited(case, "S")
        self.world = sight.view.environment(c)
        exposure = sight.observe(c, self.world)
        frame = optics.Frame(exposure["camera"], exposure["image"])
        for method in METHODS:
            self.plans[method] = select(sight, sight.brief(c), frame, method)
        self.inputs = dict(task="plate", cell="room", seed=c["seed"],
                           room=study.digest(canonical(self.world).encode()), image_sha256=frame.digest,
                           initial_sha256=exposure["initial_sha256"], frame_assets_sha256=exposure["assets_sha256"])

    def __call__(self, method, mode):
        gc.collect()
        if not self.plans:
            self.prepare()
        room, template, info = self.plans[method]
        trial = deepcopy(template)
        fb = trial.feedback
        if fb.prog is not trial or fb is template.feedback or fb.last != 0.:
            raise ValueError("Feedback state was not reset")
        landing = dict(seed=fb.seed, down=fb.down, release=fb.release, hold=fb.hold)
        rec = dict(self.inputs, **info, method=method, profile=mode, estimate=room, landing=landing,
                   requested_N=trial.effort, gap_m=trial.gap, reach=trial.reach,
                   switch_gap_mm=closure.threshold(room["dims"][0])*1000.)
        name = f"plate-room-{method}-{mode}"
        with reactions.instrument(self.execute, OUT, name, mode, room["dims"][0]) as readings:
            result = self.sight.execute_row(trial, "A", self.inputs["seed"], world=self.world)
        rec.update(result, readings=readings)
        return self.sight.g7.plain(self.sight.stage(rec))


def verify(rows):
    if [r["id"] for r in rows] != list(jobs()):
        raise ValueError("Incomplete plate jobs")
    with (study.ROOT/"cxsense"/"cxview02.csv").open() as stream:
        old = {r["mode"]: r for r in csv.DictReader(stream) if r["task"] == "plate" and r["cell"] == "room"}
    indexed = {}
    for r in rows:
        method, mode = jobs()[r["id"]]
        ref = old[method]
        met, reads = r["metrics"], r["readings"]
        if ((method, mode, "plate", "room") != (r["method"], r["profile"], r["task"], r["cell"])
                or audit.score(r) != r["credited"] or r["seed"] != int(ref["seed"])
                or any(r[key] != ref[key] for key in ("image_sha256", "initial_sha256", "room", "path_sha256"))
                or met["initial_sha256"] != ref["execution_initial_sha256"]
                or reads["steps"] != round(r["duration"]/reactions.DT)
                or reads["phase_offsets"][0]["peak_N"] != r["peak_N"]
                or reads["closing_max_N"] != r["requested_N"]):
            raise ValueError("Unmatched trial or load telemetry")
        if mode == "native":
            if (met["final_sha256"] != ref["execution_final_sha256"]
                    or r["peak_N"] != float(ref["peak_N"]) or r["credited"] != int(ref["credited"])
                    or r["passed"] != int(ref["passed"])):
                raise ValueError("Native replay did not match cxview02")
        else:
            base = indexed[method, "native"]
            if (any(base[k] != r[k] for k in ("assets_sha256", "estimate", "landing", "gap_m", "reach",
                                               "requested_N", "duration", "screen_mm", "frame_assets_sha256"))
                    or any(met[k] != base["metrics"][k] for k in ("delay_ms", "frames_lost"))
                    or any(reads[k] != base["readings"][k] for k in ("prefix_sha256", "close_s"))):
                raise ValueError("Unmatched pre-closure conditions")
        indexed[method, mode] = r
    return indexed


def retain(index, mode):
    for method in METHODS:
        row = index[method, mode]
        base = index[method, "native"]
        if (not row["credited"] or row["readings"]["high"]["peak_N"] > 10.
                or row["readings"]["pad_max_N"] > 1.1*base["readings"]["pad_max_N"]):
            return False
    return True


def report(meta, digest, index):
    rows = list(index.values())
    out = {k: v for k, v in meta["identity"].items() if k != "files"}
    out.update(commit=meta["commit"], start=meta["start"], rows_sha256=digest,
               cpu_s=round(sum(r["cpu_s"] for r in rows), 3), interventions=0,
               wall_s=round(sum(r["elapsed_s"] for r in rows), 3),
               max_rss_kib=max(r["max_rss_kib"] for r in rows), results={},
               retain={m: retain(index, m) for m in closure.RATES if m != "native"})
    for r in rows:
        reactions.validate_local(OUT, r)
        q = r["readings"]
        out["results"][r["id"]] = dict(high=q["high"], offsets_N=[p["peak_N"] for p in q["phase_offsets"]],
                                        events=r["events"], triggers=q["trigger"], pad_N=q["pad_N"],
                                        prefix_sha256=q["prefix_sha256"], landing=r["landing"])
    return out


def export(index, stream):
    top = ("method", "profile", "passed", "credited", "stage", "requested_N", "gap_m", "switch_gap_mm",
           "estimation_s", "plan_s", "plan_cpu_s", "duration", "sim_s", "path_sha256", "assets_sha256")
    measurements = ("grip_s", "take_s", "close_s", "all_pads_s", "pad_max_N", "pad_peak_at_s", "spring_max_N")
    high = ("peak_N", "t_peak", "phase", "over_ms", "above10_Ns", "phases_over")
    metrics = ("delay_ms", "frames_lost", "drift_mm", "acquired_ms", "duty_ratio", "wrist_Nm", "final_sha256")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow((*top, "events", *measurements, "sampled_peak_N", *high, *metrics, "trace_sha256", "tape_sha256"))
    for row in index.values():
        q = row["readings"]
        writer.writerow((*(row[k] for k in top), " ".join(row["events"]), *(q[k] for k in measurements),
                         row["peak_N"], *(q["high"][k] for k in high), *(row["metrics"][k] for k in metrics),
                         q["trace"]["sha256"], q["tape"]["sha256"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv"))
    command = ap.parse_args().command
    if command in ("run", "resume"):
        source = frozen.activate()
        study.checked_log(metadata(source), command == "resume", jobs(), Run())
        return
    meta = json.loads((OUT/"manifest.json").read_text())
    data = (OUT/"rows.jsonl").read_bytes()
    if meta["identity"] != metadata(frozen.digest(frozen.sources())):
        raise ValueError("Incompatible source or protocol")
    index = verify(list(map(json.loads, data.splitlines())))
    if command == "csv":
        export(index, sys.stdout)
    else:
        print(json.dumps(report(meta, study.digest(data), index), sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
