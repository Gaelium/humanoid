"""cxoptic01. Cross first-hit visibility with compact noise assignment in matched depth images."""
import argparse
import csv
import io
import json
from math import atan2, cos, degrees, sin
import os
import sys
from tempfile import NamedTemporaryFile
from unittest.mock import patch

import mujoco as mj
import numpy as np

from robot import home_view
from . import depthbench, fresh, optics, policy, raybench, raycross, raygeometry, raysmoke, refresh, study
from .stats import elapsed, paired, wilson

BATCH = "cxoptic01"
EXPORT = study.SCRATCH/(BATCH+"legacy")
OUT = study.SCRATCH/BATCH
FILES = (*raycross.FILES, "cxray02.json", "cxview01.csv", "visibility.py", "visibility_protocol.md")
METHODS = ("S", "R")
SLOTS = ("R", "R2")
CELLS = ("00", "10", "01", "11")
PAIRS = (("00", "11"), ("00", "10"), ("01", "11"), ("00", "01"), ("10", "11"))
METRICS = ("accepted", "target", "scene")
TYPES = ("legacy", "run")


def metadata(control, mode, prior=None, gpu=None):
    spec = dict(control=control, mode=mode, prior=prior, gpu=gpu, methods=list(METHODS), exposures=list(SLOTS),
                cells=list(CELLS), cases=list(refresh.jobs()))
    return study.identity(BATCH+("legacy" if mode == "legacy" else ""), spec,
                          [study.ROOT/"cxsense"/p for p in FILES])


def assigned(draws, valid):
    """Each measured return consumes its archived standard-normal sample in scan order."""
    if valid.dtype != bool or valid.shape != draws.shape or valid.ndim != 1:
        raise ValueError("Expected one raster of normal draws and a matching mask")
    count = int(valid.sum())
    result = np.empty_like(draws)
    result[valid] = draws[:count]
    result[~valid] = draws[count:]
    return result


def factorial(sensor, old, new, seed, slot):
    if slot not in SLOTS:
        raise ValueError("Unregistered exposure")
    rng = np.random.default_rng([seed, 153 if slot == "R" else 12361])
    if slot == "R":
        rng.random(6)
    n = len(sensor.cos)
    good = rng.random(n) > sensor.drop
    standard = rng.normal(size=n)
    depth = (old*sensor.cos, new*sensor.cos)
    survived = tuple((z > .28) & (z < 3.) & good for z in depth)
    fields = tuple(assigned(standard, mask) for mask in survived)
    frames = {}
    for key in CELLS:
        i, j = map(int, key)
        mask = survived[i]
        z = depth[i][mask]
        noisy = z+fields[j][mask]*sensor.noise*(.5+.5*z*z)
        image = np.zeros((sensor.cam.height, sensor.cam.width), np.uint16)
        image.ravel()[mask] = np.rint(1000.*noisy)
        frames[key] = optics.Frame(sensor.cam, image)
    a, b = survived
    info = dict(lost=int(np.count_nonzero(a & ~b)), added=int(np.count_nonzero(~a & b)),
                shared=int(np.count_nonzero(a & b)),
                reassigned=int(np.count_nonzero(a & b & (fields[0] != fields[1]))),
                pixel_changes={x+"-"+y: int(np.count_nonzero(frames[x].image != frames[y].image))
                               for x, y in PAIRS})
    return frames, info


def calibration(sensor, rays):
    return study.digest(b"".join(x.astype("<f8").tobytes() for x in (sensor.origin, rays, sensor.cos)))


def legacy(case, old):
    m, v, scene = raybench.setup(case, home_view.environment(case), old)
    sensor, rays = raygeometry.source(case["seed"])
    raw = raybench.cpu_cast(m, v, sensor.origin, rays)
    raw.check(len(rays), m.ngeom)
    expected = {"R": old["image"], "R2": old["scenarios"]["repeat"]["frame"]}
    photos = {s: raygeometry.exposure(sensor, raw.distance, case["seed"], s, "nominal").digest for s in SLOTS}
    if (not scene["state_match"] or not scene["model_match"] or expected != photos):
        raise ValueError("Original camera inputs failed to reproduce")
    with NamedTemporaryFile(dir=EXPORT, prefix="first-hit-", suffix=".npz", delete=False) as out:
        np.savez(out, distance=raw.distance, geometry=raw.geometry)
    file = EXPORT/os.path.basename(out.name)
    return dict(images=photos, file=file.name, size=file.stat().st_size, sha256=study.digest(file.read_bytes()),
                calibration=calibration(sensor, rays), state=scene["state"], model=scene["model"])


def load_raw(note):
    file = EXPORT/note["file"]
    if file.parent != EXPORT or file.resolve() != file or file.suffix != ".npz":
        raise ValueError("Unexpected raw ray file")
    data = file.read_bytes()
    if len(data) != note["size"] or study.digest(data) != note["sha256"]:
        raise ValueError("Modified legacy rays")
    with np.load(io.BytesIO(data), allow_pickle=False) as inp:
        return raygeometry.Cast(inp["distance"], inp["geometry"])


def archived_endpoints():
    with (study.ROOT/"cxsense/cxview01.csv").open() as f:
        rows = [r for r in csv.DictReader(f) if r["profile"] == "nominal" and r["method"] in METHODS]
    return {(r["task"], r["cell"], r["method"]): r for r in rows}


def infer(task, frame, device):
    """Expose only task name and measured frame. The optional GPU routine receives pixels only."""
    checked = []
    original = policy.clean
    def clean(pixels):
        out = device.clean(pixels).copy()
        checked.append(np.array_equal(out, original(pixels)))
        return out
    inputs = {"R": frame}
    s = study.choose(task, inputs, "S")
    with patch.object(policy, "clean", clean):
        r = study.choose(task, inputs, "R")
    if len(checked) != 1:
        raise ValueError("Unexpected cleaning call count")
    return {"S": s, "R": r}, checked[0]


def score(world, choice):
    room, note, time_s = choice
    out = dict(accepted=room is not None, pose=False, target=False, scene=False, refusal=note.get("refusal"),
               estimate=None, estimate_s=time_s, levelled=any(v["levelled"] for v in note.get("calibration", ())))
    if room is not None:
        out.update(study.quality(world, room), estimate=study.digest(study.compact(room).encode()),
                   center=[room["x"]+room["drive"], room["y"], room["z"]], dims=room["dims"][:3], yaw=room["yaw"])
    return out


def compare(first, second):
    delta = fresh.difference(first, second)
    if first is None or second is None:
        return dict(delta, sensitivity=(first is None) != (second is None))
    shift = 1000.*np.hypot((first["x"]+first["drive"])-(second["x"]+second["drive"]), first["y"]-second["y"])
    height = 1000.*abs(first["z"]-second["z"])
    size = 1000.*np.abs(np.subtract(first["dims"][:3], second["dims"][:3]))
    angle = first["yaw"]-second["yaw"]
    directed = abs(degrees(atan2(sin(angle), cos(angle))))
    risk = bool(shift > .25 or height > .10 or size.max() > .25 or (first["item"] == "mug" and directed > 6.))
    return dict(delta, xy_mm=float(shift), support_mm=height, size_mm=size.tolist(), yaw_deg=directed,
                sensitivity=risk)


def record(x, y, endpoint, expected):
    ref = x["00"]
    prefix = (ref["estimate"] or "")[:16]
    same = all(bool(int(endpoint[k])) == ref[k] for k in (*METRICS, "pose"))
    same &= endpoint["refusal"] == (ref["refusal"] or "")
    digests = endpoint["estimate_digest16"] == prefix
    return dict(scores=x, contrasts={a+"-"+b: compare(y[a], y[b]) for a, b in PAIRS},
                archive=dict(endpoint=same, hash=digests, first=expected == ref["estimate"]))


class Run:
    def __init__(self):
        self.renderer = raygeometry.device()
        raysmoke.check(self.renderer)
        self.device = depthbench.guarded_device()
        depthbench.warm(self.device)
        self.history = archived_endpoints()

    def __call__(self, case, legacy_row, ref, archive):
        world = home_view.environment(case)
        m, v, scene = raybench.setup(case, world, ref)
        sensor, rays = raygeometry.source(case["seed"])
        if (scene["state"] != legacy_row["state"] or scene["model"] != legacy_row["model"] or
                calibration(sensor, rays) != legacy_row["calibration"]):
            raise ValueError("Version-dependent model, state or sensor changed")
        a = load_raw(legacy_row)
        b = self.renderer.cast(m, v, sensor.origin, rays)
        for stream in (a, b):
            stream.check(len(rays), m.ngeom)
        task = case["task"]
        answers, choices = {}, {}
        for slot in SLOTS:
            images, stats = factorial(sensor, a.distance, b.distance, case["seed"], slot)
            outputs = {k: infer(task, image, self.device) for k, image in images.items()}
            choices[slot] = {method: {k: r[0][method] for k, r in outputs.items()} for method in METHODS}
            key = "initial" if slot == "R" else "repeat"
            provenance = archive["casts"]["original"]["images"][key]
            stats.update(images={k: r.digest for k, r in images.items()}, clean=sum(r[1] for r in outputs.values()),
                         legacy=images["00"].digest == provenance["original"] == legacy_row["images"][slot],
                         current=images["11"].digest == provenance["gpu"] == provenance["cpu"])
            answers[slot] = dict(optics=stats, estimates={})
        # Scores and ray IDs remain on the evaluation side of the optical interface.
        for slot, decisions in choices.items():
            for method, states in decisions.items():
                x = {k: score(world, item) for k, item in states.items()}
                y = {k: item[0] for k, item in states.items()}
                if slot == "R":
                    prior = self.history[task, case["cell"], method]
                    answers[slot]["estimates"][method] = record(x, y, prior, ref["estimate"] if method == "S" else None)
                    if method == "R":
                        del answers[slot]["estimates"][method]["archive"]["first"]
                else:
                    answers[slot]["estimates"][method] = dict(scores=x, contrasts={
                        i+"-"+j: compare(y[i], y[j]) for i, j in PAIRS})
        repeats = {m: {k: fresh.difference(choices["R"][m][k][0], choices["R2"][m][k][0]) for k in CELLS}
                   for m in METHODS}
        repeat_matches = raycross.endpoint(repeats["S"]["00"], ref["scenarios"]["repeat"]["F"])
        occlusion, _ = raycross.difference(sensor, m, a, b)
        return dict(task=task, cell=case["cell"], seed=case["seed"], legacy=legacy_row["sha256"],
                    cases=answers, repeated=repeats, original_refit=repeat_matches, raw=occlusion)


def read(control, mode, prior=None):
    folder = EXPORT if mode == "legacy" else OUT
    manifest = json.loads((folder/"manifest.json").read_bytes())
    identity = manifest["identity"]
    expected = metadata(control, mode, prior, identity["spec"]["gpu"])
    data = (folder/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, data.splitlines()))
    if (depthbench.comparable(identity) != depthbench.comparable(expected)
            or [r["id"] for r in rows] != list(refresh.jobs())
            or identity["packages"]["mujoco"] != ("3.3.7" if mode == "legacy" else "4.1.0")):
        raise ValueError("Incomplete study or changed dependencies")
    return manifest, study.digest(data), rows


def validate(rows, source):
    links = dict(original=0, current=0, cleaned=0, endpoints=0, hashes=0, first_S=0, repeated_S=0)
    for row, reference in zip(rows, source, strict=True):
        if (row["id"] != reference["id"] or row["id"] != row["task"]+"/"+row["cell"]
                or row["legacy"] != reference["sha256"] or set(row["cases"]) != set(SLOTS)):
            raise ValueError("Unexpected raw source or case")
        links["repeated_S"] += row["original_refit"]
        for slot in SLOTS:
            inputs = row["cases"][slot]
            q = inputs["optics"]
            if set(q["images"]) != set(CELLS) or not 0 <= q["clean"] <= 4:
                raise ValueError("Incomplete factorial images")
            links["original"] += q["legacy"]
            links["current"] += q["current"]
            links["cleaned"] += q["clean"]
            for method in METHODS:
                rec = inputs["estimates"][method]
                if (set(rec["scores"]) != set(CELLS) or set(rec["contrasts"]) != {x+"-"+y for x, y in PAIRS}
                        or set(row["repeated"][method]) != set(CELLS)):
                    raise ValueError("Incomplete contrasts")
                if slot == "R":
                    link = rec["archive"]
                    links["endpoints"] += link["endpoint"]
                    links["hashes"] += link["hash"]
                    if method == "S":
                        links["first_S"] += link["first"]
    n = len(rows)
    links["eligible"] = bool(links["original"] == links["current"] == links["endpoints"] == n*2
                             and links["first_S"] == links["repeated_S"] == n and links["cleaned"] == n*8)
    return links


def effects(totals, n):
    old, visible, noise, current = (totals[k] for k in CELLS)
    return dict(geometry_pp=round(50.*(visible-old+current-noise)/n, 5),
                noise_pp=round(50.*(noise-old+current-visible)/n, 5),
                interaction_pp=round(100.*(current-noise-visible+old)/n, 5),
                total_pp=round(100.*(current-old)/n, 5))


def descriptions(observations):
    common = [t for t in observations if "xy_mm" in t]
    result = dict(both=len(common), trigger=sum(r["sensitivity"] for r in observations),
                  changed=sum(t["result"] == "changed" for t in observations))
    if common:
        for k in ("xy_mm", "support_mm", "yaw_deg"):
            result[k] = elapsed([t[k] for t in common])
        result["size_mm"] = [elapsed([t["size_mm"][i] for t in common]) for i in range(3)]
    return result


def summarize(rows, slot, method):
    table = {(r["task"], r["cell"]): r["cases"][slot]["estimates"][method] for r in rows}
    n = len(rows)
    cells, differences, attribution = {}, {}, {}
    for metric in METRICS:
        scores = {cell: {k: r["scores"][cell][metric] for k, r in table.items()} for cell in CELLS}
        totals = {k: sum(d.values()) for k, d in scores.items()}
        attribution[metric] = effects(totals, n)
        for cell in CELLS:
            rec = cells.setdefault(cell, {})
            rec[metric] = totals[cell]
            rec[metric+"_wilson95"] = wilson(totals[cell], n)
        for x, y in PAIRS:
            key = x+"-"+y
            data = differences.setdefault(key, {})
            a, b = scores[x], scores[y]
            if (x, y) == PAIRS[0]:
                data[metric] = paired(b, a)
            else:
                data[metric] = {"gains": sum(b[k] and not a[k] for k in table),
                                "losses": sum(a[k] and not b[k] for k in table)}
    for cell, entry in cells.items():
        entry.update(wrong_target=entry["accepted"]-entry["target"], wrong_scene=entry["accepted"]-entry["scene"],
                     repeated_change=sum(r["repeated"][method][cell]["result"] == "changed" for r in rows),
                     repeated_unknown=sum(r["repeated"][method][cell]["result"] == "unknown" for r in rows))
    for key in differences:
        differences[key]["estimates"] = descriptions([r["contrasts"][key] for r in table.values()])
    return dict(n=n, cells=cells, deltas=differences, effects=attribution)


def conditions(rows, slot):
    optics_rows = [r["cases"][slot]["optics"] for r in rows]
    result = {key: sum(o[key] for o in optics_rows) for key in ("lost", "added", "shared", "reassigned")}
    result.update(pixel_changes={a+"-"+b: sum(o["pixel_changes"][a+"-"+b] for o in optics_rows) for a, b in PAIRS})
    return result


def note(context):
    meta, digest, rows = context
    identity = meta["identity"]
    return dict(commit=meta["commit"], start=meta["start"], rows_sha256=digest, source=identity["files_sha256"],
                python=identity["python"], versions=identity["packages"], device=identity["spec"]["gpu"],
                cpu_s=round(sum(r["cpu_s"] for r in rows), 4), wall_s=round(sum(r["elapsed_s"] for r in rows), 4),
                peak_kib=max(r["max_rss_kib"] for r in rows))


def report(control, legacy_rows, current, links):
    rows = current[2]
    data = dict(batch=BATCH, source=control, legacy=note(legacy_rows), current=note(current), checks=links,
                local_bytes=sum(r["size"] for r in legacy_rows[2]),
                raw={key: sum(r["raw"][key] for r in rows) for key in ("rays", "lost", "gained", "outside",
                                                                         "changed", "different_article")},
                results={slot: {method: summarize(rows, slot, method) for method in METHODS} for slot in SLOTS},
                optics={slot: conditions(rows, slot) for slot in SLOTS})
    print(json.dumps(data, sort_keys=True, indent=2, allow_nan=False))


def export(rows):
    out = csv.writer(sys.stdout, lineterminator="\n")
    fields = ("accepted", "pose", "target", "scene", "refusal", "levelled", "xy_mm", "dz_mm", "width_mm",
              "height_mm", "handle_deg", "neighbors", "sides")
    out.writerow(("task", "cell", "slot", "method", "geometry", "noise", *fields,
                  "cx", "cy", "cz", "a", "b", "h", "yaw", "repeat", "repeat_reason",
                  "image_sha16", "estimate_sha16", "lost", "added", "reassigned", "legacy_to_current_trigger"))
    for row in rows:
        for slot in SLOTS:
            observations = row["cases"][slot]
            photos = observations["optics"]
            for method in METHODS:
                data = observations["estimates"][method]
                for k in CELLS:
                    x = data["scores"][k]
                    repeat = row["repeated"][method][k]
                    out.writerow((row["task"], row["cell"], slot, method, *k,
                                  *(x.get(f) for f in fields), *x.get("center", ("",)*3), *x.get("dims", ("",)*3),
                                  x.get("yaw"), repeat["result"], repeat["reason"], photos["images"][k][:16],
                                  (x["estimate"] or "")[:16], photos["lost"], photos["added"], photos["reassigned"],
                                  data["contrasts"]["00-11"]["sensitivity"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=(*TYPES, "resume", "report", "csv"))
    arg = ap.parse_args().command
    control, previous = raycross.origin()
    cases = refresh.jobs()
    if arg == "legacy":
        if mj.__version__ != "3.3.7" or os.environ.get("CUDA_VISIBLE_DEVICES") != "":
            raise RuntimeError("Expected legacy CPU interpreter")
        jobs = {k: (v[0], previous[k][0]) for k, v in cases.items()}
        study.checked_log(metadata(control, arg), False, jobs, legacy)
        return
    archived = read(control, "legacy")
    if arg in ("run", "resume"):
        if mj.__version__ != "4.1.0" or os.environ.get("CX_GPU_GUARDED") != "1":
            raise RuntimeError("Use cx.device with the registered GPU interpreter")
        worker = Run()
        jobs = {r["id"]: (cases[r["id"]][0], r, *previous[r["id"]]) for r in archived[2]}
        study.checked_log(metadata(control, "run", archived[1], worker.renderer.info), arg == "resume", jobs, worker)
        return
    current = read(control, "run", archived[1])
    links = validate(current[2], archived[2])
    if arg == "report":
        for row in archived[2]:
            load_raw(row)
        report(control, archived, current, links)
    else:
        export(current[2])


if __name__ == "__main__":
    main()
