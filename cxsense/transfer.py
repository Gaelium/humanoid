"""cxmug02. Paired execution on eight fixed optical requests with a two-post plant."""
import argparse
from collections import Counter
import csv
import gc
import json
import sys
import time

from cx import frozen
from robot import home, home_view
from robot.ledger import canonical

from . import angles, audit, axis, loads, optics, study, transfer_checks as checks
from .stats import elapsed, paired, wilson

BATCH = "cxmug02"
OUT = study.SCRATCH/BATCH
METHODS = ("S", "B", "U")
OFFSETS = (-90, -45)
FILES = ("cxsense/transfer.py", "cxsense/transfer_checks.py", "cxsense/transfer_protocol.md",
         "cxsense/loads.py", "cxsense/tape.py", "cx/__init__.py", "cx/frozen.py", "cx/reference.py",
         "scripts/transfer_set.py", "scripts/house_trials.py", "scripts/challenges.py")


def jobs():
    return {f"{name}/{offset}/{method}": (name, offset, method)
            for offset in OFFSETS for name in angles.LAYOUTS for method in METHODS}


def metadata(source):
    prior = axis.metadata()
    spec = dict(requests=list(jobs()), source=source, fable=audit.FABLE, poses=prior["cases_sha256"])
    inputs = [study.ROOT/p for p in FILES] + [study.ROOT/"cxsense"/p for p in axis.FILES]
    result = study.identity(BATCH, spec, inputs)
    result["cases_sha256"] = study.digest(study.compact(spec["requests"]).encode())
    return result


def options(sight, case):
    brief = sight.brief(dict(case, load_audit=True))
    if brief != dict(task="mug", camera_mount="right", mode="M", seed=0, load_audit=True):
        raise ValueError("Unrecognized planner information")
    return brief


def observe(frame):
    frames = {"R": frame}
    choices = {k: angles.choose(frames, k) for k in ("S", "B")}
    choices["U"], _ = axis.treatment(frames, "U")
    if any(stats["second"] for _, stats in choices.values()):
        raise ValueError("Unexpected second view")
    return choices


def finalize(sight, record):
    row = sight.g7.plain(sight.stage(record))
    if audit.score(row) != row["credited"]:
        raise ValueError("Independent G8 check failed")
    row["conservative"] = checks.conservative(row)
    if row["executed"]:
        checks.verify_action(row)
    return row


class Run:
    def __init__(self, source):
        from fable import execute, sight
        self.source = source
        self.execute, self.sight = execute, sight
        self.current = None

    def prepare(self, name, offset):
        self.plans, self.memo = {}, {}
        gc.collect()
        case, world = angles.scene(name, offset)
        _, model, data, xml = home_view.initial(case, world)
        state = home.state_hash(data)
        frame = optics.observe(model, data, case["seed"], "R", "nominal")
        if state != home.state_hash(data):
            raise ValueError("Camera changed reset state")
        self.choices = observe(frame)
        self.scored = axis.score(world, self.choices)
        self.inputs = dict(task="mug", layout=name, offset=offset, seed=case["seed"], source=self.source,
                           room=study.digest(canonical(world).encode()), image_sha256=frame.digest,
                           initial_sha256=state, frame_assets_sha256=study.digest(xml.encode()),
                           robot_sha256=checks.robot_xml(xml))
        self.brief, self.world, self.current = options(self.sight, case), world, (name, offset)
        old = axis.archived()
        for k in METHODS:
            checks.old_control(dict(self.inputs, method=k, observation=self.scored[k]), old)
        # On an explicit resume preserve matching completed runs within this case.
        for line in (OUT/"rows.jsonl").read_text().splitlines():
            row = json.loads(line)
            if ((row["layout"], row["offset"]) == self.current and row["executed"]
                    and not row.get("reused_from")):
                self.memo[row["command_sha256"]] = row

    def __call__(self, name, offset, method):
        if (name, offset) != self.current:
            self.prepare(name, offset)
        room, observation = self.choices[method][0], self.scored[method]
        rec = dict(self.inputs, method=method, estimate=room, observation=observation,
                   executed=0, passed=0, screen_mm=None, plan_s=0., plan_cpu_s=0.)
        if room is None:
            rec.update(events=["range_"+observation["refusal"]])
            return finalize(self.sight, rec)
        key = study.compact(room)
        if key not in self.plans:
            start = time.process_time()
            skill, program, info = self.sight.plan(self.brief, room, {})
            info.update(plan_cpu_s=round(time.process_time()-start, 6), planned_by=method,
                        planner_robot_sha256=checks.robot_xml(skill.w.xml))
            if info["planner_robot_sha256"] != rec["robot_sha256"]:
                raise ValueError("Camera mounting differs in planning")
            self.plans[key] = program, info
        program, info = self.plans[key]
        rec.update(info)
        if program is None:
            rec.update(events=["refused"])
            return finalize(self.sight, rec)

        trial = loads.trial(program, program.effort, rec["seed"])
        binding = dict(self.inputs, estimate_sha256=study.digest(key.encode()))
        raw = checks.command(trial, binding)
        fingerprint = study.digest(raw.encode())
        rec.update(command=raw, command_sha256=fingerprint, requested_N=trial.effort,
                   gap_m=trial.gap, reach=trial.reach, primary=trial.primary)
        if fingerprint in self.memo:
            previous = self.memo[fingerprint]
            if raw != previous["command"] or key != study.compact(previous["estimate"]):
                raise ValueError("Inconsistent command reuse")
            rec.update(reused_from=previous["method"], physical=previous["physical"],
                       loads=previous["loads"], clearance=previous["clearance"])
        else:
            # The true scene is used only for scoring and dynamics after the action is fixed.
            rec["clearance"] = self.sight.true_clearance(trial, self.world)
            label = f"{name}-{abs(offset)}-{method}"
            with loads.measure(self.execute, OUT/"tapes", label) as measured:
                result = self.sight.execute_row(trial, "A", rec["seed"], world=self.world)
            if checks.command(trial, binding) != raw:
                raise ValueError("Program mutated during execution")
            rec.update(physical=result, loads=measured)
        for k in ("events", "executed", "passed", "screen_mm", "peak_N", "duration", "sim_s"):
            rec[k] = rec["physical"][k]
        row = finalize(self.sight, rec)
        self.memo.setdefault(fingerprint, row)
        return row


def verify(rows, source, *, tapes=False):
    if [r["id"] for r in rows] != list(jobs()):
        raise ValueError("Incomplete or reordered run")
    index, old = {}, axis.archived()
    for r, (name, offset, method) in zip(rows, jobs().values(), strict=True):
        _, world = angles.scene(name, offset)
        if ((r["layout"], r["offset"], r["method"]) != (name, offset, method)
                or r["source"] != source or r["room"] != study.digest(canonical(world).encode())
                or audit.score(r) != r["credited"] or r["conservative"] != checks.conservative(r)):
            raise ValueError("Incorrect linkage or credit")
        checks.old_control(r, old)
        case = name, offset
        if method != "S":
            keys = ("image_sha256", "frame_assets_sha256", "initial_sha256", "robot_sha256", "seed")
            if any(r[k] != index[case]["S"][k] for k in keys):
                raise ValueError("Different initial conditions")
        if r.get("planned_by") and r["planned_by"] != method:
            if r["estimate"] != index[case][r["planned_by"]]["estimate"]:
                raise ValueError("Plan sharing across estimates")
        if r["executed"]:
            checks.verify_action(r)
            if r.get("reused_from"):
                prior = index[case][r["reused_from"]]
                if any(r[k] != prior[k] for k in ("command", "estimate", "physical", "clearance", "loads")):
                    raise ValueError("Nonidentical command reuse")
            elif tapes:
                checks.verify_tape(OUT/"tapes", r)
        index.setdefault(case, {})[method] = r
    return index


def pairs(index, field):
    by_method = {m: {k: v[m][field] for k, v in index.items()} for m in METHODS}
    result = {}
    for old in ("S", "B"):
        pair = paired(by_method["U"], by_method[old])
        pair["layout_mix95_pp"] = pair.pop("task_mix95_pp")
        result[old+"->U"] = pair
    return result


def retain(index):
    problems = []
    for base in ("S", "B"):
        recovered = 0
        for (layout, offset), group in index.items():
            old, new = group[base], group["U"]
            label = f"{base}/{layout}/{offset}"
            if new["credited"] and not old["credited"]:
                recovered += int(offset == -90)
                if not new["conservative"]:
                    problems.append(label+"/additional_gate")
            if offset == -45 and old["credited"] and not new["credited"]:
                problems.append(label+"/regression")
            if checks.mechanical(new)-checks.mechanical(old):
                problems.append(label+"/mechanical")
        if recovered < 2:
            problems.append(base+"/too_few_recoveries")
    if any(v["U"]["plan_cpu_s"] > 60. for v in index.values()):
        problems.append("planner_cpu")
    return dict(retain=not problems, failures=problems)


def outcomes(rows):
    actions = [r for r in rows if r["executed"]]
    n = len(rows)
    count = sum(r["credited"] for r in rows)
    result = dict(n=n, raw=sum(r["passed"] for r in rows), credits=count, wilson95=wilson(count, n),
                  conservative=sum(r["conservative"] for r in rows),
                  copied=sum(bool(r.get("reused_from")) for r in rows), refusals=n-len(actions),
                  events=dict(Counter(e for r in rows for e in r["events"])),
                  estimate_cpu_s=elapsed([r["observation"]["cpu_s"] for r in rows]),
                  plan_s=elapsed([r["plan_s"] for r in rows]), plan_cpu_s=elapsed([r["plan_cpu_s"] for r in rows]))
    if actions:
        result.update(duration=elapsed([r["duration"] for r in actions]),
                      sim_s=elapsed([r["sim_s"] for r in actions]),
                      pad_N=max(r["loads"]["peak_pad_N"] for r in actions),
                      above12_ms=sum(r["loads"]["ms_above"]["12"] for r in actions),
                      support_N=max(r["peak_N"] for r in actions),
                      drive_Nm=max(r["loads"]["drive"]["applied_Nm"] for r in actions))
    return result


def report(meta, digest, index):
    rows = [g[m] for g in index.values() for m in METHODS]
    result = {k: v for k, v in meta["identity"].items() if k != "files"}
    result.update(commit=meta["commit"], start=meta["start"], rows_sha256=digest,
                  wall_s=round(sum(r["elapsed_s"] for r in rows), 3),
                  cpu_s=round(sum(r["cpu_s"] for r in rows), 3),
                  max_rss_kib=max(r["max_rss_kib"] for r in rows),
                  unique_actions=sum(r["executed"] and not r.get("reused_from") for r in rows),
                  interventions=0, decision=retain(index),
                  outcomes={m: outcomes([group[m] for group in index.values()]) for m in METHODS})
    for name, offset in (("all", None), ("challenge", -90), ("regression", -45)):
        sample = {k: group for k, group in index.items() if offset is None or k[1] == offset}
        result[name] = {field: pairs(sample, field) for field in ("credited", "conservative")}
    return result


def export(index, stream):
    keys = ("layout", "offset", "method", "seed", "stage", "executed", "passed", "credited", "conservative",
            "planned_by", "reused_from", "plan_cpu_s", "plan_s", "duration", "sim_s", "screen_mm", "peak_N",
            "primary", "gap_m", "requested_N", "reach", "initial_sha256", "image_sha256", "command_sha256")
    obs = ("cpu_s", "wall_s", "refusal", "target", "error_deg")
    metrics = ("delay_ms", "frames_lost", "acquired_ms", "drift_mm", "supported_s", "heading_deg",
               "end_mm", "duty_ratio", "wrist_Nm", "final_sha256")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow((*keys, *("obs_"+k for k in obs), "events", "clearance_mm", "peak_pad_N",
                     "over12_ms", "support_including_start_N", "drive_Nm", *metrics, "path_sha256", "tape_sha256"))
    for group in index.values():
        for r in group.values():
            physical, load = r.get("physical", {}), r.get("loads", {})
            writer.writerow((*(r.get(k) for k in keys), *(r["observation"].get(k) for k in obs),
                             " ".join(r["events"]), r.get("clearance", {}).get("all", {}).get("mm"),
                             load.get("peak_pad_N"), load.get("ms_above", {}).get("12"),
                             load.get("peak_support_excess_N"), load.get("drive", {}).get("applied_Nm"),
                             *(physical.get("metrics", {}).get(k) for k in metrics),
                             physical.get("path_sha256"), load.get("tape", {}).get("sha256")))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv"))
    command = ap.parse_args().command
    if command in ("run", "resume"):
        source = frozen.activate()
        with optics.rig("pair"):
            study.checked_log(metadata(source), command == "resume", jobs(), Run(source))
        return
    source = frozen.digest(frozen.sources())
    meta = json.loads((OUT/"manifest.json").read_text())
    data = (OUT/"rows.jsonl").read_bytes()
    if meta["identity"] != metadata(source):
        raise ValueError("Incompatible source or protocol")
    index = verify(list(map(json.loads, data.splitlines())), source, tapes=command == "report")
    if command == "report":
        print(json.dumps(report(meta, study.digest(data), index), sort_keys=True, indent=2, allow_nan=False))
    else:
        export(index, sys.stdout)


if __name__ == "__main__":
    main()
