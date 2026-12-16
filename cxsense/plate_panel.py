"""cxplate02. Complete the public plate S panel with two matched closure limits."""
import argparse
from copy import deepcopy
import csv
import gc
from io import StringIO
import json
from math import degrees
import sys
import time

from cx import frozen
from robot import depth_pose
from robot.ledger import canonical

from . import audit, closure, optics, plate, reactions, sampling, study
from .stats import paired, wilson
from .transfer_checks import channel

BATCH = "cxplate02"
OUT = study.SCRATCH/BATCH
CELLS = ("nominal", "same", "item", "both")
SITES = {"nominal": "studio", "same": "near", "item": "near", "both": "changed"}
PROFILES = ("native", "slow9")


def jobs():
    return {f"{cell}/{profile}": (cell, profile) for cell in CELLS for profile in PROFILES}


def archive():
    text = audit.git_file(audit.FABLE, "fable/evidence/fxsight07.csv").decode()
    table = audit.unique(csv.DictReader(StringIO(text)), ("task", "cell", "mode"))
    return {k: table["plate", k, "S"] for k in CELLS}


def metadata(source):
    for name in ("sightmove", "sidescan"):
        path = f"scenes/{name}.json"
        if (study.ROOT/path).read_bytes() != audit.git_file(audit.CHECKPOINT, path):
            raise ValueError("Changed source requests")
    files = (*plate.FILES, "cxsense/plate_panel.py", "cxsense/plate_panel_protocol.md",
             "cxsense/sampling.py", "cxsense/transfer_checks.py")
    spec = dict(controls=archive(), jobs=list(jobs()), fable=audit.FABLE, source=source,
                rates=list(sampling.HZ), controller="S")
    return study.identity(BATCH, spec, [study.ROOT/file for file in files])


def select(sight, brief, frame):
    """Unchanged S with explicit perception and planning refusals."""
    if (set(brief) - {"task", "camera_mount", "design", "load_audit", "dt", "variant", "mode", "seed"}
            or brief["seed"] != 0 or brief["mode"] != "M" or brief["task"] != "plate" or not brief["load_audit"]):
        raise ValueError("Unsupported planner inputs")
    start = time.perf_counter()
    try:
        room, _ = sight.estimate("plate", frame.camera, frame.image, sides=True)
    except depth_pose.Unseen as exc:
        return None, None, dict(estimation_s=time.perf_counter()-start, plan_s=0., plan_cpu_s=0.,
                                events=["range_"+str(exc)])
    seconds, cpu = time.perf_counter()-start, time.process_time()
    _, plan, info = sight.plan(brief, room, {})
    info.update(plan_cpu_s=round(time.process_time()-cpu, 6), estimation_s=round(seconds, 6))
    if plan is None:
        info["events"] = ["refused"]
    return room, plan, info


def snapshot(sight, trial):
    """Full reference including landing state and trajectory before applying rate assignment."""
    fb = trial.feedback
    grip = trial.segments[trial.names.index("Grip")]
    if fb.prog is not trial or fb.last != 0. or grip.grip != "ab" or abs(grip.t1-grip.t0-.005*closure.WINDOW) > 1.e-8:
        raise ValueError("Unexpected program or feedback state")
    landing = {field: getattr(fb, field) for field in ("seed", "down", "release", "hold", "begin", "drop", "land",
                                                       "NOISE", "STEP", "FILTER", "TARGET", "GAIN", "RATES",
                                                       "UP", "TOUCH", "SOFT", "EASE")}
    raw = dict(c=trial.c, arms={k: vars(v) for k, v in trial.arms.items()}, velocity=trial.velocity,
               initial=trial.path.values, recipe=trial.recipe(), check=trial.check, notes=trial.notes,
               rest=trial.rest, primary=trial.primary, tie=trial.tie, opening=trial.gap, hold=trial.effort,
               reach=trial.reach, screen=trial.screen, landing=landing)
    return sight.g7.plain(raw)


class Run:
    def __init__(self):
        from fable import execute, sight
        self.execute, self.sight = execute, sight
        self.cell = None

    def prepare(self, cell):
        sight = self.sight
        case, = sight.requests(tasks={"plate"}, cells={cell})
        c = sight.inherited(case, "S")
        world = sight.view.environment(c)
        optical = sight.observe(c, world)
        frame = optics.Frame(optical["camera"], optical["image"])
        room, self.plan, info = select(sight, sight.brief(c), frame)
        # Actual article properties are post-choice descriptive fields only.
        a, _, h, mass = world["dims"]
        physical = dict(diameter_mm=a*1000., height_mm=h*1000., mass_kg=mass, mu=world["mu"],
                        base_ratio=world.get("base_fraction", .80 if world.get("shape") == "variant" else .84),
                        yaw_deg=degrees(world["yaw"]), surface_mm=world["z"]*1000.)
        self.inputs = dict(info, task="plate", cell=cell, method="S", seed=c["seed"], estimate=room,
                           room=study.digest(canonical(world).encode()), image_sha256=frame.digest,
                           initial_sha256=optical["initial_sha256"], frame_assets_sha256=optical["assets_sha256"],
                           article=physical, executed=0, passed=0, screen_mm=None)
        self.cell, self.world = cell, world

    def __call__(self, cell, profile):
        gc.collect()
        if cell != self.cell:
            self.prepare(cell)
        row = dict(self.inputs, profile=profile)
        if self.plan is not None:
            trial = deepcopy(self.plan)
            if trial.feedback is self.plan.feedback:
                raise ValueError("Shared feedback state")
            trial.c = dict(trial.c, mode="A", seed=row["seed"])
            cmd = snapshot(self.sight, trial)
            row.update(command=cmd, command_sha256=study.digest(study.compact(cmd).encode()),
                       requested_N=trial.effort, gap_m=trial.gap)
            name = f"plate-{cell}-S-{profile}"
            with reactions.instrument(self.execute, OUT, name, profile, row["estimate"]["dims"][0]) as readings:
                result = self.sight.execute_row(trial, "A", row["seed"], world=self.world)
            row.update(result, readings=readings)
            row["sampled"] = sampling.extract(OUT, row)
        return self.sight.g7.plain(self.sight.stage(row))


def agreement(row, ref):
    if int(ref["executed"]) != row["executed"] or int(ref["credited"]) != row["credited"]:
        return False
    if not row["executed"]:
        return True
    return (row["passed"] == int(ref["passed"]) and
            all(abs(float(ref[field])-row[field]) <= .00050001 for field in ("screen_mm", "peak_N")))


def verify(rows, *, artifacts=False):
    if [r["id"] for r in rows] != list(jobs()):
        raise ValueError("Incomplete panel")
    index, old, baseline = {}, archive(), audit.checkpoint()
    for r, (cell, profile) in zip(rows, jobs().values(), strict=True):
        ref, base = old[cell], baseline["plate", cell, "S"]
        if ((r["cell"], r["profile"], r["method"], r["task"]) != (cell, profile, "S", "plate")
                or r["image_sha256"] != ref["image"] or r["room"] != ref["room"]
                or r["initial_sha256"] != base["state"] or r["seed"] != int(ref["seed"])
                or ref["old_run"] != base["run"] or int(ref["old_credited"]) != base["credited"]
                or ref["room"] != base["room"] or ref["image"] != base["image"] or r["seed"] != base["seed"]
                or audit.score(r) != r["credited"]):
            raise ValueError("Unmatched scene, control or credit")
        if r["executed"]:
            q, m = r["readings"], r["metrics"]
            expected = channel(r["seed"], r["duration"])
            if (r["assets_sha256"] != r["frame_assets_sha256"] or r["initial_sha256"] != m["initial_sha256"]
                    or study.digest(study.compact(r["command"]).encode()) != r["command_sha256"]
                    or q["steps"] != expected["frames"]*reactions.STRIDE or q["closing_max_N"] != r["requested_N"]
                    or r["peak_N"] != q["phase_offsets"][0]["peak_N"]
                    or any(m[k] != expected[k] for k in ("delay_ms", "frames_lost"))):
                raise ValueError("Unexpected channel or action")
            if artifacts:
                reactions.validate_local(OUT, r)
                if r["sampled"] != sampling.extract(OUT, r):
                    raise ValueError("Postprocessing mismatch")
        if profile == "slow9":
            a = index[cell]["native"]
            if (any(a.get(k) != r.get(k) for k in ("executed", "assets_sha256", "frame_assets_sha256", "estimate",
                    "command_sha256", "path_sha256", "duration", "screen_mm", "article", "initial_sha256")) or
                    (r["executed"] and any(a["readings"][k] != r["readings"][k] for k in ("prefix_sha256", "close_s")))):
                raise ValueError("Unmatched inputs before rate change")
        index.setdefault(cell, {})[profile] = r
    return index


def deltas(group):
    a, b = (group[p]["sampled"] for p in PROFILES)
    base, current = a["support"]["peak_N"], b["support"]["peak_N"]
    pads = {}
    for name in reactions.PAD:
        x, y = a["pads"][name]["peak_N"], b["pads"][name]["peak_N"]
        pads[name] = dict(change_N=y-x, percent_change=100*(y-x)/x if x else None, exceeds10pct=y > 1.1*x)
    return dict(peak_change_N=current-base, pads=pads)


def decision(index):
    reasons, improved = [], 0
    full = {k: [] for k in PROFILES}
    for name, group in index.items():
        if not all(r["executed"] for r in group.values()):
            reasons.append(name+"/refusal")
            continue
        if not group["slow9"]["credited"]:
            reasons.append(name+"/lost_task")
        for k in PROFILES:
            full[k].append(group[k]["sampled"]["support"]["peak_N"])
        if full["slow9"][-1] > 10.:
            reasons.append(name+"/load")
        change = deltas(group)
        improved += int(change["peak_change_N"] < 0.)
        reasons.extend(name+"/pad_"+pad for pad, vals in change["pads"].items() if vals["exceeds10pct"])
    reduction = None
    if len(full["native"]) == len(index):
        reduction = max(full["native"])-max(full["slow9"])
        if reduction < 1.:
            reasons.append("peak_reduction_under_1N")
    if improved < 2:
        reasons.append("fewer_than_two_peak_reductions")
    return dict(retain=not reasons, failures=reasons, improved=improved, worst_drop_N=reduction)


def report(meta, digest, data):
    old = archive()
    rows = [r for g in data.values() for r in g.values()]
    credit = {p: {(SITES[k], k): g[p]["credited"] for k, g in data.items()} for p in PROFILES}
    pair = paired(credit["slow9"], credit["native"])
    pair["layout_mix95_pp"] = pair.pop("task_mix95_pp")
    pair["before_wilson95"] = wilson(pair["before"], pair["n"])
    out = {k: v for k, v in meta["identity"].items() if k != "files"}
    out.update(commit=meta["commit"], start=meta["start"], rows_sha256=digest,
               wall_s=round(sum(r["elapsed_s"] for r in rows), 3), cpu_s=round(sum(r["cpu_s"] for r in rows), 3),
               max_rss_kib=max(r["max_rss_kib"] for r in rows), interventions=0, decision=decision(data),
               credits=pair, native_agreement={k: agreement(g["native"], old[k]) for k, g in data.items()},
               changes={k: deltas(g) for k, g in data.items() if g["native"]["executed"]},
               conditions={k: g["native"]["article"] for k, g in data.items()})
    return out


def export(data, mode, stream):
    header = ("cell", "profile", "passed", "credited", "stage")
    writer = csv.writer(stream, lineterminator="\n")
    if mode == "rates":
        detail = ("min_N", "median_N", "max_N", "over10", "within90")
        writer.writerow((*header, "Hz", "phases", "filter", *detail))
    elif mode == "pads":
        detail = ("peak_N", "peak_s", "at_peak_mm", "first_ms", "at_first_mm", "over12_ms")
        writer.writerow((*header, "pad", *detail, "change_N", "percent_change", "exceeds10pct"))
    else:
        core = ("seed", "estimation_s", "plan_s", "plan_cpu_s", "duration", "sim_s", "requested_N", "gap_m",
                "peak_N", "screen_mm", "command_sha256", "path_sha256")
        metrics = ("delay_ms", "frames_lost", "acquired_ms", "drift_mm", "duty_ratio", "wrist_Nm", "final_sha256")
        detail = ("half_width_ms", "gap_a_mm", "gap_b_mm", "paired_a_ms", "paired_b_ms", "lead_ms")
        writer.writerow((*header, "events", *core, *metrics, "hold", "branches", "down_m", "release_s",
                         "solver_peak_N", "t_peak", "phase", "above10_Ns", "over10_ms", "longest_ms",
                         *detail, "trace_sha256", "tape_sha256"))
    for group in data.values():
        for r in group.values():
            prefix = tuple(r[k] for k in header)
            z = r.get("sampled", {})
            if mode == "rates":
                for rate in (sampling.HZ if r["executed"] else ()):
                    values = z["rates"][str(rate)]
                    for kind in ("direct", "mean"):
                        writer.writerow((*prefix, rate, values["phases"], kind, *(values[kind][k] for k in detail)))
            elif mode == "pads":
                for pad, vals in z.get("pads", {}).items():
                    delta = deltas(group)["pads"][pad] if r["profile"] == "slow9" else {}
                    writer.writerow((*prefix, pad, *(vals[k] for k in detail), delta.get("change_N"),
                                     delta.get("percent_change"), delta.get("exceeds10pct")))
            else:
                audit_data, support = r.get("readings", {}), z.get("support", {})
                labels, landing = r.get("notes", {}), r.get("command", {}).get("landing", {})
                high = audit_data.get("high", {})
                writer.writerow((*prefix, " ".join(r["events"]), *(r.get(k) for k in core),
                                 *(r.get("metrics", {}).get(k) for k in metrics), labels.get("holds"),
                                 labels.get("branches"), landing.get("down"), landing.get("release"),
                                 *(high.get(k) for k in ("peak_N", "t_peak", "phase", "above10_Ns")),
                                 support.get("over10", {}).get("total_ms"), support.get("over10", {}).get("longest_ms"),
                                 *(support.get(k) for k in detail), audit_data.get("trace", {}).get("sha256"),
                                 audit_data.get("tape", {}).get("sha256")))


def pilot():
    """Optional read-only analysis of the recorded pilot, never a new physical execution."""
    data = (plate.OUT/"rows.jsonl").read_bytes()
    rows = plate.verify(list(map(json.loads, data.splitlines())))
    results = {}
    for r in rows.values():
        reactions.validate_local(plate.OUT, r)
        results[r["id"]] = sampling.extract(plate.OUT, r)
    return dict(source=plate.BATCH, rows_sha256=study.digest(data), results=results)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "pads", "rates", "csv", "pilot"))
    command = ap.parse_args().command
    if command == "pilot":
        print(json.dumps(pilot(), sort_keys=True, indent=2, allow_nan=False))
        return
    if command in ("run", "resume"):
        source = frozen.activate()
        study.checked_log(metadata(source), command == "resume", jobs(), Run())
        return
    meta = json.loads((OUT/"manifest.json").read_text())
    raw = (OUT/"rows.jsonl").read_bytes()
    if meta["identity"] != metadata(frozen.digest(frozen.sources())):
        raise ValueError("Incompatible source or protocol")
    data = verify(list(map(json.loads, raw.splitlines())), artifacts=command == "report")
    if command == "report":
        print(json.dumps(report(meta, study.digest(raw), data), sort_keys=True, indent=2, allow_nan=False))
    else:
        export(data, command, sys.stdout)


if __name__ == "__main__":
    main()
