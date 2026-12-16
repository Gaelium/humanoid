"""cxray01. Matched CUDA primitive depth and CPU multiRay, with archive crossover."""
import argparse
import csv
import json
import sys
import time

import numpy as np

from robot import home, home_view
from robot.ledger import canonical

from . import depthbench, fixture_store, optics, raygeometry as geometry, raysmoke, refresh, study
from .stats import elapsed, wilson

BATCH = "cxray01"
OUT = study.SCRATCH/BATCH
CASTS = {"original": ("initial", "repeat", "dusk", "glare"), "forward": ("forward",),
         "lateral": ("lateral",), "can": ("can",), "drift": ("drift",)}
SECOND = tuple(name for name in refresh.EXPOSURES if name != "outage")
FILES = (*depthbench.FILES, "raygeometry.py", "raykernels.py", "raysmoke.py", "raybench.py", "ray_protocol.md")
EPS = 1.e-8


def metadata(control, info):
    spec = dict(control=control, gpu=info, casts={k: list(v) for k, v in CASTS.items()},
                types=geometry.TYPES, padding=geometry.PADDING, tolerance_m=EPS)
    return study.identity(BATCH, spec, [study.ROOT/"cxsense"/p for p in FILES])


def cpu_cast(m, v, eye, rays):
    return geometry.Cast(*optics._cast(m, v, eye, rays))


def compare(sensor, target, cpu, gpu):
    a, b = (z.distance*sensor.cos for z in (cpu, gpu))
    valid, observed = ((z > .28) & (z < 3.) for z in (a, b))
    both = valid & observed
    delta = abs(a[both]-b[both])
    x, y = cpu.geometry[both], gpu.geometry[both]
    return dict(rays=len(a), cpu_valid=int(valid.sum()), gpu_valid=int(observed.sum()),
                different_mask=int(np.count_nonzero(valid != observed)),
                max_m=float(delta.max(initial=0.)), outside=int(np.count_nonzero(delta > EPS)),
                different_label=int(np.count_nonzero(x != y)),
                different_article=int(np.count_nonzero(target[x] != target[y])))


def images(first, second, old):
    def count(frame):
        return int(np.count_nonzero(frame.image != old.image))
    return dict(cpu=first.digest, gpu=second.digest, original=old.digest,
                different=int(np.count_nonzero(first.image != second.image)),
                validity=int(np.count_nonzero((first.image == 0) != (second.image == 0))),
                cpu_original=count(first), gpu_original=count(second))


def timed(call, *args):
    start = time.perf_counter_ns()
    result = call(*args)
    return result, time.perf_counter_ns()-start


def matched(renderer, m, v, sensor, rays, gpu_first):
    args = m, v, sensor.origin, rays
    if gpu_first:
        gpu, g = timed(renderer.cast, *args)
        cpu, c = timed(cpu_cast, *args)
    else:
        cpu, c = timed(cpu_cast, *args)
        gpu, g = timed(renderer.cast, *args)
    for item in (cpu, gpu):
        item.check(len(rays), m.ngeom)
    return cpu, gpu, dict(cpu_ns=c, gpu_ns=g, gpu_first=gpu_first)


def setup(case, scene, old):
    start = time.perf_counter_ns()
    _, m, v, xml = home_view.initial(case, scene)
    elapsed_ns = time.perf_counter_ns()-start
    out = dict(room=study.digest(canonical(scene).encode()), state=home.state_hash(v),
               model=study.digest(xml.encode()), build_ns=elapsed_ns)
    if out["room"] != old["room"]:
        raise ValueError("Different physical request")
    out.update(model_match=old["model"] == out["model"], state_match=old["state"] == out["state"])
    return m, v, out


def decisions(engine, captures, archive):
    """No scene or optical profile reaches the two-image controller."""
    records = {}
    for name in SECOND:
        raw, duration = timed(engine.compare, captures["initial"], captures[name])
        result = depthbench.classify(*raw)
        expected = {k: v for k, v in archive["scenarios"][name]["D"].items() if k not in ("cpu_s", "wall_s")}
        records[name] = dict(depthbench.direct_record(expected, result), compare_ns=duration)
    return records


class Run:
    def __init__(self):
        start = time.perf_counter()
        self.renderer = geometry.device()
        self.smoke = raysmoke.check(self.renderer)
        self.depth = depthbench.guarded_device()
        depthbench.warm(self.depth)
        if self.depth.info["device"] != self.renderer.info["device"]:
            raise ValueError("Multiple devices")
        self.setup_s = round(time.perf_counter()-start, 6)

    def __call__(self, index, case, row):
        first, archive = fixture_store.load(refresh.OUT/"frames", row, refresh.EXPOSURES)
        archive["initial"] = first
        world = home_view.environment(case)
        base, pose, start = setup(case, world, row)
        records, captures = {}, {}
        for j, (name, keys) in enumerate(CASTS.items()):
            if name in refresh.VISIBLE:
                scene = refresh.perturb(world, name)
                m, v, info = setup(case, scene, row["changes"][name])
            else:
                m, v, info = base, pose, dict(start)
                if name == "drift":
                    info["build_ns"] = 0
            (sensor, rays), build = timed(geometry.source, case["seed"], name == "drift")
            cpu, gpu, timing = matched(self.renderer, m, v, sensor, rays, bool((index+j) % 2))
            repeat = None
            if name == "original":
                again = self.renderer.cast(m, v, sensor.origin, rays)
                repeat = bool(again.distance.tobytes() == gpu.distance.tobytes() and
                              again.geometry.tobytes() == gpu.geometry.tobytes())
            if home.state_hash(v) != info["state"]:
                raise ValueError("Rendering modified the simulated state")
            target = m.body_rootid[m.geom_bodyid] == m.body("article").id
            raw = compare(sensor, target, cpu, gpu)
            outputs = {}
            for key in keys:
                slot = "R" if key == "initial" else "R2"
                profile = key if key in ("dusk", "glare", "drift") else "nominal"
                a, host = timed(geometry.exposure, sensor, cpu.distance, case["seed"], slot, profile)
                b, cuda = timed(geometry.exposure, sensor, gpu.distance, case["seed"], slot, profile)
                outputs[key] = dict(images(a, b, archive[key]), cpu_post_ns=host, gpu_post_ns=cuda)
                captures[key] = b
            records[name] = dict(info, **raw, **timing, rays_ns=build, repeat=repeat, images=outputs)
        checks = decisions(self.depth, captures, row)
        record = dict(task=case["task"], cell=case["cell"], seed=case["seed"], checks=checks, casts=records,
                      setup_s=self.setup_s, smoke=self.smoke)
        self.setup_s = 0.
        return record


def verify(row, source, i):
    if (any(row[k] != source[k] for k in ("task", "cell", "seed")) or set(row["casts"]) != set(CASTS)
            or set(row["checks"]) != set(SECOND)):
        raise ValueError("Incomplete camera comparison")
    for j, (name, keys) in enumerate(CASTS.items()):
        result = row["casts"][name]
        old = source["changes"][name] if name in refresh.VISIBLE else source
        if (result["room"] != old["room"] or result["model_match"] != (result["model"] == old["model"])
                or result["state_match"] != (result["state"] == old["state"])
                or set(result["images"]) != set(keys) or result["gpu_first"] != bool((i+j) % 2)
                or result["rays"] != 512*384 or min(result["cpu_ns"], result["gpu_ns"]) <= 0
                or (result["repeat"] is not None) != (name == "original")):
            raise ValueError("Inconsistent physical scene or observation timing")
        for key in keys:
            image = result["images"][key]
            ref = source["image"] if key == "initial" else source["scenarios"][key]["frame"]
            if (image["original"] != ref or (image["different"] == 0) != (image["cpu"] == image["gpu"])
                    or any((image[b+"_original"] == 0) != (image[b] == ref) for b in ("cpu", "gpu"))):
                raise ValueError("Archive or optical digest mismatch")
    for key, check in row["checks"].items():
        expected = {k: v for k, v in source["scenarios"][key]["D"].items() if k not in ("cpu_s", "wall_s")}
        if check != dict(depthbench.direct_record(expected, check["gpu"]), compare_ns=check["compare_ns"]):
            raise ValueError("Inconsistent GPU recheck")


def read(control, source):
    meta = json.loads((OUT/"manifest.json").read_text())
    raw = (OUT/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, raw.splitlines()))
    expected = metadata(control, meta["identity"]["spec"]["gpu"])
    if (depthbench.comparable(expected) != depthbench.comparable(meta["identity"])
            or [r["id"] for r in rows] != [s["id"] for s in source]):
        raise ValueError("Incomplete or incompatible cxray01")
    for i, (row, old) in enumerate(zip(rows, source, strict=True)):
        verify(row, old, i)
    return meta, study.digest(raw), rows


def timing(rows):
    tensor = np.asarray([[[[r["casts"][k][e+"_ns"] for e in ("cpu", "gpu")] for k in CASTS]
                          for r in rows if r["task"] == task] for task in refresh.TASKS], float)*1.e-6
    c, g = tensor.reshape(-1, 2).T
    task = np.median(tensor, axis=(1, 2))
    delta = task[:, 0]-task[:, 1]
    rng = np.random.default_rng(393)
    means = delta[rng.integers(len(delta), size=(10_000, len(delta)))].mean(axis=1)
    return dict(cpu_ms=elapsed(c), cuda_ms=elapsed(g),
                ratio=float(np.median(c)/np.median(g)), cuda_faster=int(np.count_nonzero(g < c)),
                latency_gate=bool(np.median(c) >= 2.*np.median(g) and np.quantile(g, .95) <= 15.),
                mean_task_saving_ms=float(delta.mean()), task_mix95_ms=np.quantile(means, [.025, .975]).tolist())


def summarize(casts, checks, latency_gate):
    images = [i for c in casts for i in c["images"].values()]
    repeated = [c for c in casts if c["repeat"] is not None]
    total = lambda key: sum(r[key] for r in casts)
    count = len(images)
    same = sum(i["different"] == 0 for i in images)
    n = len(repeated)
    scene = [z for z in casts if z["build_ns"]]
    within = (total("different_mask") == 0 and total("outside") == 0 and total("different_article") == 0
              and count == same and bool(repeated) and all(c["repeat"] for c in repeated))
    cross = all(i["cpu_original"] == i["gpu_original"] == 0 for i in images) and all(c["same"] for c in checks)
    return dict(casts=len(casts), rays=total("rays"), cpu_valid=total("cpu_valid"), gpu_valid=total("gpu_valid"),
                validity_errors=total("different_mask"), largest_error_m=max(c["max_m"] for c in casts),
                over_tolerance=total("outside"), label_errors=total("different_label"),
                article_errors=total("different_article"), archive_models=len(scene),
                matching_models=sum(r["model_match"] for r in scene),
                matching_states=sum(r["state_match"] for r in scene),
                images=count, equal_images=same, equal_wilson95=wilson(same, count),
                pixel_differences=sum(i["different"] for i in images),
                missing_mask_differences=sum(i["validity"] for i in images),
                same_archive_cpu=sum(i["cpu_original"] == 0 for i in images),
                same_archive_gpu=sum(i["gpu_original"] == 0 for i in images),
                checks=len(checks), same_D=sum(c["same"] for c in checks),
                repeats=n, stable=sum(c["repeat"] for c in repeated),
                same_version=within, same_archive=cross, retain=bool(within and cross and latency_gate))


def report(meta, digest, rows):
    casts = [z for r in rows for z in r["casts"].values()]
    checks = [z for r in rows for z in r["checks"].values()]
    images = [i for c in casts for i in c["images"].values()]
    speed = timing(rows)
    accounts = dict(shared_model_s=sum(c["build_ns"] for c in casts)*1.e-9,
                    shared_rays_s=sum(c["rays_ns"] for c in casts)*1.e-9,
                    cpu_cast_s=sum(c["cpu_ns"] for c in casts)*1.e-9,
                    cuda_cast_s=sum(c["gpu_ns"] for c in casts)*1.e-9,
                    noise_cpu_frames_s=sum(i["cpu_post_ns"] for i in images)*1.e-9,
                    noise_cuda_frames_s=sum(i["gpu_post_ns"] for i in images)*1.e-9,
                    gpu_D_s=sum(c["compare_ns"] for c in checks)*1.e-9)
    info = {k: v for k, v in meta["identity"].items() if k != "files"}
    info.update(commit=meta["commit"], start=meta["start"], rows_sha256=digest,
                setup_s=sum(r["setup_s"] for r in rows), smoke=rows[0]["smoke"],
                cpu_s=round(sum(r["cpu_s"] for r in rows), 3), wall_s=round(sum(r["elapsed_s"] for r in rows), 3),
                max_rss_kib=max(r["max_rss_kib"] for r in rows), timings=speed, components=accounts,
                results=summarize(casts, checks, speed["latency_gate"]))
    return info


def export(rows, stream):
    w = csv.writer(stream, lineterminator="\n")
    fields = ("gpu_first", "cpu_ns", "gpu_ns", "cpu_valid", "gpu_valid", "different_mask", "max_m", "outside",
              "different_label", "different_article", "repeat", "model_match", "state_match")
    w.writerow(("task", "cell", "cast", *fields, "exposures", "pixel_diff", "mask_diff", "old_cpu_diff",
                "old_gpu_diff", "D_checks", "D_matched", "cpu_images_sha16", "gpu_images_sha16"))
    for row in rows:
        for name, keys in CASTS.items():
            r = row["casts"][name]
            image = [r["images"][k] for k in keys]
            labels = [row["checks"][k] for k in keys if k in SECOND]
            w.writerow((row["task"], row["cell"], name, *(r[k] for k in fields), " ".join(keys),
                        *(sum(i[k] for i in image) for k in ("different", "validity", "cpu_original", "gpu_original")),
                        len(labels), sum(c["same"] for c in labels),
                        *(" ".join(i[k][:16] for i in image) for k in ("cpu", "gpu"))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("run", "resume", "report", "csv"))
    command = parser.parse_args().command
    control, source = depthbench.origin()
    if command in ("run", "resume"):
        runner = Run()
        cases = refresh.jobs()
        jobs = {r["id"]: (i, cases[r["id"]][0], r) for i, r in enumerate(source)}
        study.checked_log(metadata(control, runner.renderer.info), command == "resume", jobs, runner)
        return
    meta, raw, rows = read(control, source)
    if command == "report":
        print(json.dumps(report(meta, raw, rows), indent=2, sort_keys=True, allow_nan=False))
    else:
        export(rows, sys.stdout)


if __name__ == "__main__":
    main()
