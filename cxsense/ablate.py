"""Registered five-mug ablation. No hardware, sensor IDs or physical truth in planning."""
import argparse
import csv
import gc
import json
from pathlib import Path
import sys
import time

from cx import frozen
from robot import depth_pose
from robot.ledger import canonical

from . import audit, crosscheck, loads, mug, optics, study
from .stats import elapsed, paired, wilson

BATCH = "cxmug01"
OUT = study.SCRATCH/BATCH
CELLS = ("both", "item", "nominal", "same", "room")
FILES = ("cxsense/ablate.py", "cxsense/mug.py", "cxsense/handle.py", "cxsense/loads.py",
         "cxsense/tape.py", "cxsense/mug_protocol.md", "cxsense/cxview02.csv",
         "cx/__init__.py", "cx/frozen.py", "cx/reference.py", "scripts/transfer_set.py",
         "scripts/house_trials.py", "scripts/challenges.py", "scenes/sightmove.json", "scenes/sidescan.json")


def metadata(source):
    for name in ("sightmove", "sidescan"):
        key = f"scenes/{name}.json"
        if (study.ROOT/key).read_bytes() != audit.git_file(audit.CHECKPOINT, key):
            raise ValueError("The G8 inputs differ")
    spec = dict(cells=list(CELLS), choices=list(mug.CHOICES), fable=audit.FABLE, reviewed_modules_sha256=source)
    return study.identity(BATCH, spec, [study.ROOT/p for p in FILES])


def jobs():
    return {f"{cell}/{choice}": (cell, choice) for cell in CELLS for choice in mug.CHOICES}


def brief_for(sight, case):
    result = sight.brief(case)
    if (set(result) - {"task", "camera_mount", "design", "load_audit", "dt", "variant", "mode", "seed"}
            or result["seed"] != 0 or result["mode"] != "M" or result["task"] != "mug"):
        raise ValueError("Unexpected planner input")
    return result


def choose(frame, factor):
    start = time.perf_counter()
    try:
        room, note = mug.estimate("mug", frame, factor)
    except depth_pose.Unseen as exc:
        room, note = None, dict(refusal=str(exc))
    return room, note, round(time.perf_counter()-start, 6)


class Run:
    """Keep one case in memory. A force pair shares its frozen path, never its physics."""
    def __init__(self, source, resume):
        from fable import execute, sight
        self.sight, self.execute, self.source = sight, execute, source
        self.cases = {c["cell"]: c for c in sight.requests(tasks={"mug"})}
        self.cell, self.memo = None, {}
        if resume:
            for line in (OUT/"rows.jsonl").read_text().splitlines():
                row = json.loads(line)
                if row["executed"] and not row.get("reused_from"):
                    self.memo[row["command_sha256"]] = row

    def prepare(self, cell):
        self.plans = {}
        gc.collect()
        sight = self.sight
        c = sight.inherited(self.cases[cell], "S")
        world = sight.view.environment(c)
        observation = sight.observe(c, world)
        frame = optics.Frame(observation["camera"], observation["image"])
        self.inputs = dict(task="mug", cell=cell, seed=c["seed"], source=self.source,
                           room=study.digest(canonical(world).encode()), image_sha256=frame.digest,
                           initial_sha256=observation["initial_sha256"],
                           frame_assets_sha256=observation["assets_sha256"])
        self.brief = brief_for(sight, c)
        self.estimates = {factor: choose(frame, factor) for factor in mug.FACTORS}
        control, _ = sight.estimate("mug", frame.camera, frame.image, sides=True)
        if study.compact(control) != study.compact(self.estimates["S"][0]):
            raise ValueError("Raw control differs from frozen S")
        self.world, self.cell = world, cell

    def __call__(self, cell, choice):
        if cell != self.cell:
            self.prepare(cell)
        factor, level = choice.split("_")
        room, note, seconds = self.estimates[factor]
        rec = dict(self.inputs, choice=choice, factor=factor, level=level, estimate=room,
                   observation=note, estimation_s=seconds, executed=0, passed=0,
                   screen_mm=None, plan_s=0., plan_cpu_s=0.)
        if room is None:
            rec["events"] = ["range_"+note["refusal"]]
            return self.sight.stage(rec)
        key = study.digest(study.compact(room).encode())
        if key not in self.plans:
            cpu = time.process_time()
            _, program, info = self.sight.plan(self.brief, room, {})
            info.update(plan_cpu_s=round(time.process_time()-cpu, 6), planned_by=choice)
            self.plans[key] = program, info
        program, info = self.plans[key]
        rec.update(info)
        # Scoring receives true geometry only after the room and plan are fixed.
        rec["quality"] = study.quality(self.world, room)
        if program is None:
            rec["events"] = ["refused"]
            return self.sight.stage(rec)
        amount = mug.requested_effort(program, level)
        trial = loads.trial(program, amount, self.inputs["seed"])
        binding = dict(self.inputs, estimate_sha256=key)
        fingerprint = loads.command(trial, binding)
        rec.update(native_N=float(program.effort), requested_N=amount, gap_m=trial.gap,
                   reach=trial.reach, primary=trial.primary, command_sha256=fingerprint)
        if fingerprint in self.memo:
            source = self.memo[fingerprint]
            if source["cell"] != cell or study.compact(source["estimate"]) != study.compact(room):
                raise ValueError("Control binding differs")
            rec.update(reused_from=source["choice"], physical=source["physical"], loads=source["loads"])
        else:
            with loads.measure(self.execute, OUT/"tapes", cell+"-"+choice) as readings:
                result = self.sight.execute_row(trial, "A", self.inputs["seed"], world=self.world)
            if loads.command(trial, binding) != fingerprint:
                raise ValueError("Runtime changed a planned command")
            rec.update(physical=result, loads=readings)
        for k in ("executed", "passed", "screen_mm", "events", "duration", "sim_s",
                  "path_sha256", "assets_sha256"):
            rec[k] = rec["physical"][k]
        final = self.sight.g7.plain(self.sight.stage(rec))
        self.memo.setdefault(fingerprint, final)
        return final


def verify(rows, binding):
    if [r["id"] for r in rows] != list(jobs()):
        raise ValueError("Incomplete ablation")
    old = audit.checkpoint()
    indexed = {}
    for r in rows:
        cell, choice = r["cell"], r["choice"]
        before = old["mug", cell, "S"]
        if (r["id"] != f"{cell}/{choice}" or r["source"] != binding or r["task"] != "mug"
                or r["room"] != before["room"] or r["initial_sha256"] != before["state"]
                or r["image_sha256"] != before["image"] or r["seed"] != before["seed"]
                or audit.score(r) != r["credited"]):
            raise ValueError("Mislinked or incorrectly credited trial")
        if r["executed"]:
            metrics = r["physical"]["metrics"]
            if (metrics["initial_sha256"] != before["state"] or not metrics["final_sha256"]
                    or r["loads"]["samples"] != round(200*r["duration"])
                    or abs(metrics["wrist_Nm"] - r["loads"]["wrist_Nm"]) > 1.e-8):
                raise ValueError("Incomplete execution or load sample mismatch")
            expected = r["native_N"] if r["level"] == "native" else 12.
            if r["requested_N"] != expected:
                raise ValueError("Incorrect force assignment")
            if r.get("reused_from"):
                source = indexed[cell, r["reused_from"]]
                if any(source[k] != r[k] for k in ("command_sha256", "physical", "loads", "estimate")):
                    raise ValueError("Mismatched execution copy")
        indexed[cell, choice] = r
    for cell in CELLS:
        for factor in mug.FACTORS:
            a, b = [indexed[cell, f"{factor}_{level}"] for level in mug.EFFORT]
            if any(a.get(k) != b.get(k) for k in
                   ("estimate", "executed", "path_sha256", "native_N", "gap_m", "reach", "primary")):
                raise ValueError("Effort pair changed the path")
            if (a["executed"] and a["requested_N"] != b["requested_N"]
                    and a["command_sha256"] == b["command_sha256"]):
                raise ValueError("Missing grip command in control identity")
    return indexed


def read():
    manifest = json.loads((OUT/"manifest.json").read_text())
    data = (OUT/"rows.jsonl").read_bytes()
    source = frozen.digest(frozen.sources())
    if metadata(source) != manifest["identity"]:
        raise ValueError("Incompatible source or protocol")
    return manifest, study.digest(data), verify(list(map(json.loads, data.splitlines())), source)


def compare_old(index, runs):
    """No old code is executed. Recheck full file hashes and matched optical inputs."""
    result = {}
    for name in ("fxsight07", "fxsight08"):
        data, digest = crosscheck.observations(runs, name)
        ref = {c: data["mug", c, "S"] for c in CELLS}
        for cell, prior in ref.items():
            if any(prior[k] != index[cell, "S_native"][k] for k in
                   ("seed", "room", "initial_sha256", "image_sha256", "frame_assets_sha256")):
                raise ValueError("Incompatible archived control")
        before = {("mug", cell): audit.score(v) for cell, v in ref.items()}
        comparisons = {}
        for choice in mug.CHOICES:
            after = {("mug", c): index[c, choice]["credited"] for c in CELLS}
            comparisons[choice] = paired(after, before)
        result[name] = dict(jsonl_sha256=digest, plan_s=elapsed([r["plan_s"] for r in ref.values()]),
                            controls=comparisons)
    return result


def contrasts(index):
    out = {}
    for name, levels in (("direction", (("S", "D"), ("F", "FD"))),
                         ("filter", (("S", "F"), ("D", "FD")))):
        for first, second in levels:
            for level in mug.EFFORT:
                a, b = f"{first}_{level}", f"{second}_{level}"
                out[f"{name}/{a}->{b}"] = pair(index, a, b)
    for method in mug.FACTORS:
        a, b = f"{method}_native", f"{method}_test12"
        out[f"effort/{a}->{b}"] = pair(index, a, b)
    return out


def pair(index, a, b):
    def credit(k):
        return {("mug", c): index[c, k]["credited"] for c in CELLS}
    return paired(credit(b), credit(a))


def report(manifest, fingerprint, index):
    rows = list(index.values())
    out = {k: v for k, v in manifest["identity"].items() if k != "files"}
    out.update(commit=manifest["commit"], start=manifest["start"], rows_sha256=fingerprint,
               cpu_s=round(sum(r["cpu_s"] for r in rows), 3),
               wall_s=round(sum(r["elapsed_s"] for r in rows), 3),
               max_rss_kib=max(r["max_rss_kib"] for r in rows), contrasts=contrasts(index), outcomes={})
    with (study.ROOT/"cxsense"/"cxview02.csv").open() as f:
        reference = {r["cell"]: r for r in csv.DictReader(f) if r["task"] == "mug" and r["mode"] == "S"}
    out["matches_cxview02_S"] = sum(
        index[c, "S_native"]["path_sha256"] == reference[c]["path_sha256"]
        and index[c, "S_native"]["physical"]["metrics"]["final_sha256"] == reference[c]["execution_final_sha256"]
        for c in CELLS)
    for choice in mug.CHOICES:
        group = [index[c, choice] for c in CELLS]
        active = [r for r in group if r["executed"]]
        count = sum(r["credited"] for r in group)
        stats = dict(credits=count, wilson95=wilson(count, len(group)), n=len(group),
                     vs_S=pair(index, "S_native", choice), refusals=len(group)-len(active),
                     collisions=sum("collision" in r["events"] for r in group),
                     interventions=0, copied=sum(bool(r.get("reused_from")) for r in group),
                     estimate_s=elapsed([r["estimation_s"] for r in group]),
                     plan_s=elapsed([r["plan_s"] for r in group]), plan_cpu_s=elapsed([r["plan_cpu_s"] for r in group]))
        if active:
            stats.update(peak_pad_N=max(r["loads"]["peak_pad_N"] for r in active),
                         max_requested_N=max(r["requested_N"] for r in active),
                         above12_ms=sum(r["loads"]["ms_above"]["12"] for r in active),
                         wrist_Nm=max(r["loads"]["wrist_Nm"] for r in active),
                         drive_requested_Nm=max(r["loads"]["drive"]["requested_Nm"] for r in active),
                         drive_applied_Nm=max(r["loads"]["drive"]["applied_Nm"] for r in active),
                         drift_mm=max(r["physical"]["metrics"]["drift_mm"] for r in active),
                         duration_s=elapsed([r["duration"] for r in active]))
        out["outcomes"][choice] = stats
    return out


def export(index, stream):
    fields = ("cell", "choice", "seed", "credited", "stage", "planned_by", "reused_from", "estimation_s",
              "plan_s", "plan_cpu_s", "sim_s", "duration", "screen_mm", "native_N", "requested_N",
              "gap_m", "reach", "primary", "command_sha256", "path_sha256", "image_sha256")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow((*fields, "events", "direction", "handle_deg", "approach_probe", "peak_pad_N",
                     "peak_pad_phase", "ms_above_9N", "ms_above_12N", "ms_above_18N", "ms_above_22N",
                     "peak_support_excess_N", "drive_request_Nm", "drive_applied_Nm", "wrist_Nm", "wrist_N", "drift_mm", "duty_ratio",
                     "final_state_sha256", "tape_sha256"))
    for r in index.values():
        obs, force = r["observation"], r.get("loads", {})
        metrics = r.get("physical", {}).get("metrics", {})
        writer.writerow((*(r.get(k) for k in fields), " ".join(r["events"]), obs.get("direction"),
                         r.get("quality", {}).get("handle_deg"), obs.get("probe_gate"),
                         force.get("peak_pad_N"), (force.get("peak_at") or {}).get("phase"),
                         *(force.get("ms_above", {}).get(str(k)) for k in loads.Loads.levels),
                         force.get("peak_support_excess_N"), force.get("drive", {}).get("requested_Nm"),
                         force.get("drive", {}).get("applied_Nm"), metrics.get("wrist_Nm"), metrics.get("wrist_N"),
                         metrics.get("drift_mm"), metrics.get("duty_ratio"), metrics.get("final_sha256"),
                         (force.get("tape") or {}).get("sha256")))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv", "archive"))
    ap.add_argument("--runs", type=Path)
    args = ap.parse_args()
    if args.command in ("run", "resume"):
        source = frozen.activate()
        resume = args.command == "resume"
        study.checked_log(metadata(source), resume, jobs(), Run(source, resume))
        return
    manifest, fingerprint, index = read()
    if args.command == "csv":
        export(index, sys.stdout)
        return
    if args.command == "archive" and args.runs is None:
        ap.error("Specify --runs for the optional read-only comparison")
    out = compare_old(index, args.runs) if args.command == "archive" else report(manifest, fingerprint, index)
    print(json.dumps(out, sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
