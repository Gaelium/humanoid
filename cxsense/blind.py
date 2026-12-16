"""cxblind01. Matched depth ambiguity with a separate frozen-engine grip check."""
import argparse
import csv
import json
import os
import sys

import mujoco as mj

from cx import frozen

from . import angles, blind_grip as grip, blind_scene as scene, depthbench, optics, raygeometry, study

BATCH = "cxblind01"
PIXELS = BATCH+"pixels"
ARCHIVE = study.SCRATCH/PIXELS/"frames"
FILES = ("angles.py", "mug.py", "handle.py", "axis.py", "rim.py", "transfer_checks.py",
         "blind_scene.py", "blind_grip.py", "blind.py", "blind_protocol.md", "raygeometry.py",
         "raybench.py", "raykernels.py", "depthbench.py")


def jobs():
    return {f"{p}/{k}": (k, p) for p in scene.PROFILES for k in angles.LAYOUTS}


def metadata(batch, source):
    spec = dict(cases=list(jobs()), signs=list(scene.SIGNS), methods=list(grip.METHODS), source=source,
                fable=frozen.FABLE, tolerance_m=scene.EPS)
    paths = [study.ROOT/"cxsense"/p for p in FILES]+[study.ROOT/"cx"/p for p in ("reference.py", "frozen.py")]
    result = study.identity(batch, spec, paths)
    result["cases_sha256"] = study.digest(study.compact(spec["cases"]).encode())
    return result


def read(batch, engine, source=None):
    path = study.SCRATCH/batch
    record = json.loads((path/"manifest.json").read_text())
    raw = (path/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, raw.splitlines()))
    old = record["identity"]
    expected = metadata(batch, old["spec"]["source"] if source is None else source)
    if (old["packages"]["mujoco"] != engine or depthbench.comparable(old) != depthbench.comparable(expected)
            or [r["id"] for r in rows] != list(jobs())
            or [(r["layout"], r["profile"]) for r in rows] != list(jobs().values())):
        raise ValueError("Mismatched engine, inputs or source")
    info = {k: v for k, v in old.items() if k != "files"}
    info.update(commit=record["commit"], start=record["start"], rows_sha256=study.digest(raw),
                wall_s=round(sum(r["elapsed_s"] for r in rows), 5),
                cpu_s=round(sum(r["cpu_s"] for r in rows), 5), peak_kib=max(r["max_rss_kib"] for r in rows))
    return info, rows


def validate_pixels(row):
    case, _ = angles.scene(row["layout"], 0)
    a, b = row["cases"]
    if (row["seed"] != case["seed"] or [a["sign"], b["sign"]] != list(scene.SIGNS)
            or any(a[k] != b[k] for k in ("robot", "shell", "state")) or a["model"] == b["model"]):
        raise ValueError("Unmatched physical scenes")
    aliases = {k: a["images"][k] == b["images"][k] for k in scene.POSTS}
    if aliases != row["aliases"]:
        raise ValueError("Alias check changed")
    for key, post in (("R", "right"), ("L", "left")):
        d = row[post]
        hits = [r["views"][key]["hits"] for r in (a, b)]
        if hits != d["hits"] or (not any(hits) and d["different"] == 0 and d["max_m"] <= scene.EPS) != d["occluded"]:
            raise ValueError("Unverified occlusion")
        for rec in (a, b):
            v = rec["views"][key]
            if (not v["matched"] or not all(v["exact"].values()) or v["different_mask"]
                    or v["max_m"] > scene.EPS or v["different_article"]):
                raise ValueError("CPU/CUDA parity failed. Preserve pixels and withhold inference")
    if (row["right"]["occluded"] and aliases["R"] and aliases["R2"]) != row["hidden"]:
        raise ValueError("Ambiguous-pair label changed")


def score(row):
    return grip.score(row, scene.load(ARCHIVE, row))


def validate_score(row, ref):
    if (row["parent"] != study.digest(study.compact(ref).encode()) or row["hidden"] != ref["hidden"]
            or len(row["decisions"]) != 2):
        raise ValueError("Different optical pair")
    grip.consistent(row["decisions"], ref["aliases"])
    for i, answers in enumerate(row["decisions"]):
        if set(answers) != set(grip.METHODS):
            raise ValueError("Missing comparison")
        for method, r in answers.items():
            cmd, checks = r["plan"]["command"], r["checks"]
            digest = study.digest(study.compact(cmd).encode()) if cmd else None
            if ((cmd is None) != (checks is None) or digest != r["command_sha256"]
                    or (cmd is not None and not r["accepted"])
                    or r["second"] not in (None, {"UT": "R2", "UV": "L"}.get(method))):
                raise ValueError("Invalid command identity or exposure")
            if checks is not None and (len(checks) != 2 or any(
                    (v["stow"]["clear"] and v["grip"]["clear"]) != v["clear"] for v in checks)):
                raise ValueError("Inconsistent keyframe result")
            if (r["clear"] != (checks is not None and checks[i]["clear"])
                    or r["other_clear"] != (checks is not None and checks[1-i]["clear"])):
                raise ValueError("Mismatched sign")


def contrast(pairs):
    rows = [d for p in pairs for d in p["decisions"]]
    summaries = {}
    for method in grip.METHODS:
        values = [d[method] for d in rows]
        summaries[method] = dict(accepted=sum(r["accepted"] for r in values),
                                 target=sum(r["target"] for r in values),
                                 wrong=sum(r["accepted"] and not r["target"] for r in values),
                                 assumed=sum(r.get("direction") == "assumed_bearing" for r in values),
                                 extra=sum(bool(r.get("second")) for r in values),
                                 proposed=sum(bool(r["command_sha256"]) for r in values),
                                 clear=sum(r["clear"] for r in values),
                                 blocked=sum(bool(r["command_sha256"]) and not r["clear"] for r in values),
                                 both=sum(r["clear"] and r["other_clear"] for r in values),
                                 common_pairs=sum(a[method]["command_sha256"] == b[method]["command_sha256"]
                                                  and a[method]["clear"] and b[method]["clear"]
                                                  for a, b in (p["decisions"] for p in pairs)))
    changes = {}
    for control in ("UT", "C"):
        gains, losses, substitutions, blocked = 0, 0, 0, 0
        for d in rows:
            ref, uv = d[control], d["UV"]
            gains += uv["clear"] and not ref["clear"]
            losses += ref["clear"] and not uv["clear"]
            blocked += bool(uv["command_sha256"]) and not uv["clear"] and (
                not ref["command_sha256"] or ref["clear"])
            substitutions += uv["command_sha256"] != ref["command_sha256"]
        changes[control] = dict(gains=gains, losses=losses, changed=substitutions, new_blocked=blocked)
    opportunities = sum(d["UV"]["clear"] and d["UV"]["correct"] and not d["UT"]["clear"]
                        and not d["C"]["clear"] for d in rows)
    return dict(pairs=len(pairs), signs=len(rows), methods=summaries, vs=changes, qualifying_signs=opportunities)


def report(photos, records):
    hidden = [p for p in records if p["hidden"]]
    gate = contrast(hidden)
    advance = gate["qualifying_signs"] > 0 and all(
        not t["losses"] and not t["new_blocked"] for t in gate["vs"].values())
    lights = [dict(id=p["id"], right=p["right"], left=p["left"], aliases=p["aliases"], hidden=p["hidden"])
              for p in photos]
    optics_checks = [v for p in photos for r in p["cases"] for v in r["views"].values()]
    return dict(optical=lights, casts=len(optics_checks), max_m=max(v["max_m"] for v in optics_checks),
                cpu_cast_ms=sum(v["cpu_ns"] for v in optics_checks)/1.e6,
                gpu_cast_ms=sum(v["gpu_ns"] for v in optics_checks)/1.e6,
                all=contrast(records), hidden=gate, dynamics_trigger=advance,
                profile={k: contrast([p for p in records if p["profile"] == k]) for k in scene.PROFILES})


def export(photos, records):
    writer = csv.writer(sys.stdout, lineterminator="\n")
    fields = ("accepted", "direction", "refusal", "second", "pose", "target", "correct", "estimate_deg",
              "error_deg", "command_sha256", "clear", "other_clear")
    writer.writerow(("layout", "profile", "sign_deg", "hidden", "hits_R", "hits_L", "measured_R",
                     "measured_R2", "measured_L", "method", *fields, "base_m", "arm", "branch",
                     "yaw_rad", "gap_m", "effort_N", "rejected", "stow_mm", "grip_room_mm", "self_mm",
                     "adjusted_hand_mm", "housing_mm", "witness", "R_digest16", "R2_digest16", "L_digest16"))
    for img, row in zip(photos, records, strict=True):
        for i, answers in enumerate(row["decisions"]):
            case = img["cases"][i]
            a, b = (case["views"][k] for k in ("R", "L"))
            measured = {**a["measured"], **b["measured"]}
            for method in grip.METHODS:
                r = answers[method]
                proposal = r["plan"]
                cmd = proposal["command"] or {}
                check = r["checks"][i] if r["checks"] else {}
                stow, held = check.get("stow", {}), check.get("grip", {})
                line = (row["layout"], row["profile"], case["sign"], row["hidden"], a["hits"], b["hits"],
                        *(measured[k] for k in scene.POSTS), method, *(r.get(k) for k in fields),
                        cmd.get("base"), cmd.get("tag"), cmd.get("branch"), cmd["tcp"][3] if cmd else None,
                        cmd.get("gap"), cmd.get("effort_N"), study.compact(proposal["failures"]),
                        stow.get("room_mm"), held.get("room_mm"), held.get("own_mm"),
                        held.get("grip_adjusted_mm"), held.get("housing_mm"),
                        stow.get("witness") or held.get("witness"), *(case["images"][k][:16] for k in scene.POSTS))
                writer.writerow([int(x) if isinstance(x, bool) else x for x in line])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "score", "score-resume", "report", "csv"))
    cmd = ap.parse_args().command
    if cmd in ("run", "resume"):
        if mj.__version__ != "4.1.0" or os.environ.get("CX_GPU_GUARDED") != "1":
            raise RuntimeError("Use the supervised CUDA worker")
        renderer = raygeometry.device()
        with optics.rig("pair"):
            study.checked_log(metadata(PIXELS, renderer.info), cmd == "resume", jobs(),
                              lambda k, p: scene.render(renderer, ARCHIVE, k, p))
        return
    photo_meta, photos = read(PIXELS, "4.1.0")
    for row in photos:
        validate_pixels(row)
    inputs = dict(images=photo_meta["rows_sha256"])
    if cmd in ("score", "score-resume"):
        if mj.__version__ != "3.3.7" or os.environ.get("CUDA_VISIBLE_DEVICES") != "":
            raise RuntimeError("Use the original CPU interpreter")
        inputs["frozen"] = frozen.activate()
        with optics.rig("pair"):
            study.checked_log(metadata(BATCH, inputs), cmd == "score-resume",
                              {row["id"]: (row,) for row in photos}, score)
        return
    inputs["frozen"] = frozen.digest(frozen.sources())
    meta, records = read(BATCH, "3.3.7", inputs)
    for row, ref in zip(records, photos, strict=True):
        scene.load(ARCHIVE, ref)
        validate_score(row, ref)
    if cmd == "csv":
        export(photos, records)
        return
    result = dict(render=photo_meta, score=meta, **report(photos, records))
    print(json.dumps(result, allow_nan=False, sort_keys=True, indent=2))


if __name__ == "__main__":
    main()
