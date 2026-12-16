"""cxray02. Isolate the failed cxray01 archive comparison on two public scenes."""
import argparse
from contextlib import contextmanager
import io
import json
import os
from tempfile import NamedTemporaryFile

import mujoco as mj
import numpy as np

from robot import home, home_view
from . import depthbench, fresh, optics, raybench, raygeometry as geometry, raysmoke, refresh, study

BATCH = "cxray02"
PANEL = ("cup/nominal", "plate/room")
SETS = ("original", "drift")
FILES = (*raybench.FILES, "cxray01.json", "raycross.py", "raycross_protocol.md")
MODES = ("legacy", "A", "B", "AB", "open")
CONFIG = {"legacy": "3.3.7", "modern": "4.1.0"}
EPS = raybench.EPS
LEGACY = study.SCRATCH/(BATCH+"legacy")
MODERN = study.SCRATCH/(BATCH+"modern")
FEATURES = ("ids", "types", "size", "position", "rotation")
STATE = ("qpos", "qvel", "act", "ctrl")


def origin():
    info, archive = depthbench.origin()
    meta, digest, rays = raybench.read(info, archive)
    summary = json.loads((study.ROOT/"cxsense/cxray01.json").read_bytes())
    if digest != summary["rows_sha256"] or meta["commit"] != summary["commit"]:
        raise ValueError("Earlier ray comparison changed")
    return dict(archive=info, rays=digest, commit=meta["commit"]), {a["id"]: (a, b) for a, b in zip(archive, rays)}


def metadata(control, mode, inputs=None, device=None):
    spec = dict(control=control, cases=list(PANEL), casts=list(SETS), interventions=list(MODES), inputs=inputs,
                device=device, tolerance_m=EPS)
    return study.identity(BATCH+mode, spec, [study.ROOT/"cxsense"/p for p in FILES])


def exposure(sensor, distance, seed, key):
    slot = "R" if key == "initial" else "R2"
    profile = "nominal" if key in ("initial", "repeat") else key
    return geometry.exposure(sensor, distance, seed, slot, profile)


def features(m, v):
    arrays = geometry.upload_geometry(m, v)
    return dict(zip(FEATURES, arrays[:5], strict=True))


def visible_match(stored, m, v):
    now = features(m, v)
    if any(not np.array_equal(stored[k], now[k]) for k in ("ids", "types")):
        raise ValueError("Different visible primitives or index order")
    return {k: float(abs(now[k]-stored[k]).max(initial=0.)) for k in FEATURES[2:]}


def difference(sensor, m, first, second):
    """Differences on the sensor domain including new near occluders."""
    article = m.body_rootid[m.geom_bodyid] == m.body("article").id
    delta = raybench.compare(sensor, article, first, second)
    a, b = (c.distance*sensor.cos for c in (first, second))
    valid, other = ((z > .28) & (z < 3.) for z in (a, b))
    changed = (valid != other) | (valid & other & (abs(a-b) > EPS))
    def parts(c):
        ids, counts = np.unique(c.geometry[changed], return_counts=True)
        return {str(i)+":"+(m.geom(int(i)).name if i >= 0 else "miss"): int(n) for i, n in zip(ids, counts)}
    delta.update(lost=int(np.count_nonzero(valid & ~other)), gained=int(np.count_nonzero(~valid & other)),
                 changed=int(changed.sum()), first_parts=parts(first), second_parts=parts(second))
    return delta, np.flatnonzero(changed)


def matches(diff):
    return diff["different_mask"] == diff["outside"] == diff["different_article"] == 0


@contextmanager
def prune(m, v, mode):
    """Isolated, temporary interventions on legacy broad-phase candidate bounds only."""
    if mode not in MODES:
        raise ValueError("Unknown intervention")
    if mode == "legacy":
        yield
        return
    original = {k: getattr(m, k).copy() for k in ("geom_aabb", "bvh_aabb", "body_bvhadr")}
    try:
        if mode in ("A", "AB"):
            # point_in_box() disables angular pruning when the origin is inside this box.
            m.geom_aabb[:, 3:] = 48.
        if mode in ("B", "AB"):
            valid = m.body_bvhadr >= 0
            roots = m.body_bvhadr[valid]
            m.bvh_aabb[roots, :3] = np.einsum("nij,nj->ni", v.ximat[valid].reshape(-1, 3, 3),
                                               m.bvh_aabb[roots, :3])
        if mode == "open":
            # Public multiRay skips bounding-volume pruning on bodies without a tree.
            m.body_bvhadr[:] = -1
        yield
    finally:
        for key, data in original.items():
            getattr(m, key)[:] = data


def scalar(m, v, eye, rays, changed, reference):
    pick = np.linspace(0, len(changed)-1, min(64, len(changed)), dtype=int)
    ids = np.empty(1, np.int32)
    error, labels = 0., 0
    for i in changed[pick]:
        actual = mj.mj_ray(m, v, eye, rays[i], None, 1, -1, ids)
        error = max(error, abs(float(reference.distance[i])-actual))
        labels += int(ids[0] != reference.geometry[i])
    return dict(n=len(pick), max_m=error, labels=labels)


def save(arrays):
    with NamedTemporaryFile(dir=LEGACY, prefix="rays-", suffix=".npz", delete=False) as out:
        np.savez(out, **arrays)
    path = LEGACY/os.path.basename(out.name)
    return dict(name=path.name, sha256=study.digest(path.read_bytes()), size=path.stat().st_size)


def load(note):
    path = LEGACY/note["name"]
    if path.parent != LEGACY or path.resolve() != path or path.suffix != ".npz":
        raise ValueError("Unexpected snapshot path")
    data = path.read_bytes()
    if len(data) != note["size"] or study.digest(data) != note["sha256"]:
        raise ValueError("Different serialized optical inputs")
    with np.load(io.BytesIO(data), allow_pickle=False) as source:
        return dict(source)


def legacy(case, archive):
    _, m, v, xml = home_view.initial(case, home_view.environment(case))
    if (study.digest(xml.encode()) != archive["model"] or home.state_hash(v) != archive["state"] or
            m.nmocap or v.time != 0.):
        raise ValueError("Expected the original stowed state")
    payload = dict(xml=np.frombuffer(xml.encode(), np.uint8), **features(m, v))
    payload.update({k: getattr(v, k).copy() for k in STATE})
    casts = {}
    for name in SETS:
        sensor, rays = geometry.source(case["seed"], name == "drift")
        payload.update({name+"_origin": sensor.origin, name+"_rays": rays, name+"_cos": sensor.cos})
        versions = {}
        for mode in MODES:
            with prune(m, v, mode):
                item = raybench.cpu_cast(m, v, sensor.origin, rays)
            item.check(len(rays), m.ngeom)
            versions[mode] = item
        old, full = versions["legacy"], versions["open"]
        repeat = raybench.cpu_cast(m, v, sensor.origin, rays)
        if (not np.array_equal(repeat.distance, old.distance) or not np.array_equal(repeat.geometry, old.geometry)
                or home.state_hash(v) != archive["state"] or any(visible_match(payload, m, v).values())):
            raise ValueError("Legacy control changed during pruning test")
        for mode in ("legacy", "open"):
            item = versions[mode]
            payload[name+"_"+mode+"_z"] = item.distance
            payload[name+"_"+mode+"_g"] = item.geometry
        residuals = {key: difference(sensor, m, versions[key], full)[0] for key in MODES[:-1]}
        _, changed = difference(sensor, m, old, full)
        check = scalar(m, v, sensor.origin, rays, changed, full)
        photos = {}
        for key in raybench.CASTS[name]:
            expected = archive["image"] if key == "initial" else archive["scenarios"][key]["frame"]
            rec = {k: exposure(sensor, versions[k].distance, case["seed"], key).digest for k in ("legacy", "open")}
            photos[key] = dict(rec, archive=expected)
        casts[name] = dict(residuals=residuals, scalar=check, images=photos)
    return dict(model=archive["model"], state=archive["state"], seed=case["seed"],
                casts=casts, payload=save(payload))


def load_scene(stored, old):
    content = stored["xml"].tobytes()
    if study.digest(content) != old["model"]:
        raise ValueError("Different physical scene")
    m = mj.MjModel.from_xml_string(content.decode())
    v = mj.MjData(m)
    for key in STATE:
        getattr(v, key)[:] = stored[key]
    mj.mj_forward(m, v)
    if home.state_hash(v) != old["state"]:
        raise ValueError("Different initial state")
    return m, v, visible_match(stored, m, v)


def endpoint(first, second):
    return all(first[k] == second[k] for k in ("result", "reason"))


def direct(engine, photos, record):
    out = {}
    for name, frame in photos.items():
        if name == "initial":
            continue
        original = photos["initial"]
        result = depthbench.classify(*engine.compare(original, frame))
        cpu = fresh.direct(original, frame)
        out[name] = dict(host=depthbench.direct_record(cpu, result)["same"],
                         source=depthbench.direct_record(record[name], result)["same"],
                         result=result["result"], reason=result["reason"])
    return out


class Modern:
    def __init__(self):
        self.renderer = geometry.device()
        raysmoke.check(self.renderer)
        self.engine = depthbench.guarded_device()
        depthbench.warm(self.engine)

    def __call__(self, old, record):
        stored = load(old["payload"])
        m, v, diff = load_scene(stored, old)
        casts, prior, latest = {}, {}, {}
        for name in SETS:
            seed = old["seed"]
            sensor, generated = geometry.source(seed, name == "drift")
            x, rays, cos = (stored[name+"_"+k] for k in ("origin", "rays", "cos"))
            calibration = dict(origin=float(abs(sensor.origin-x).max()), vectors=float(abs(generated-rays).max()),
                               projection=float(abs(sensor.cos-cos).max()))
            sensor.cos = cos
            sources = {key: geometry.Cast(stored[name+"_"+key+"_z"], stored[name+"_"+key+"_g"])
                       for key in ("legacy", "open")}
            sources["modern"] = raybench.cpu_cast(m, v, x, rays)
            sources["cuda"] = self.renderer.cast(m, v, x, rays)
            for cast in sources.values():
                cast.check(len(rays), m.ngeom)
            comparison = {key: difference(sensor, m, sources["open"], sources[key])[0]
                          for key in ("modern", "cuda")}
            images = {}
            for key in raybench.CASTS[name]:
                frames = {k: exposure(sensor, item.distance, seed, key) for k, item in sources.items()}
                slot = "R" if key == "initial" else "R2"
                profile = "nominal" if key in ("initial", "repeat") else key
                frames["native"] = optics.observe(m, v, seed, slot, profile)
                prior[key], latest[key] = frames["legacy"], frames["cuda"]
                expected = old["casts"][name]["images"][key]
                target = record["casts"][name]["images"][key]
                expected_old = (expected["archive"], expected["legacy"], frames["legacy"].digest, target["original"])
                expected_new = (expected["open"], frames["open"].digest, frames["modern"].digest,
                                frames["native"].digest, frames["cuda"].digest, target["gpu"], target["cpu"])
                a, b = prior[key].image, latest[key].image
                images[key] = dict(old=len(set(expected_old)) == 1, new=len(set(expected_new)) == 1,
                                   pixels=int(np.count_nonzero(a != b)),
                                   validity=int(np.count_nonzero((a > 0) != (b > 0))))
            casts[name] = dict(calibration=calibration, comparisons=comparison, images=images)
        previous = {k: v["cpu"] for k, v in record["checks"].items()}
        current = {k: v["gpu"] for k, v in record["checks"].items()}
        return dict(scene=diff, casts=casts, historical=direct(self.engine, prior, previous),
                    current=direct(self.engine, latest, current))


def read(control, mode, inputs=None):
    path = LEGACY if mode == "legacy" else MODERN
    meta = json.loads((path/"manifest.json").read_text())
    raw = (path/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, raw.splitlines()))
    origin = meta["identity"]
    expected = metadata(control, mode, inputs, origin["spec"]["device"])
    if (depthbench.comparable(origin) != depthbench.comparable(expected)
            or origin["packages"]["mujoco"] != CONFIG[mode] or [r["id"] for r in rows] != list(PANEL)
            or any(set(r["casts"]) != set(SETS) for r in rows)):
        raise ValueError("Incomplete or incompatible crossover")
    return meta, study.digest(raw), {r["id"]: r for r in rows}


def historical(records):
    checks = [r for _, row in records.values() for r in row["checks"].values()]
    return dict(n=len(checks), complete=sum(r["same"] for r in checks),
                outcome=sum(r["cpu"]["result"] == r["gpu"]["result"] for r in checks),
                reason_and_outcome=sum(endpoint(r["cpu"], r["gpu"]) for r in checks),
                coverage=sum(all(r["cpu"][k] == r["gpu"][k] for k in ("before", "pairs", "most_lost"))
                             for r in checks))


def evidence(old, new):
    out = []
    valid = all(max(row["scene"].values()) <= 1.e-12 for row in new.values())
    seen = 0
    for key in PANEL:
        for name in SETS:
            a = old[key]["casts"][name]
            b = new[key]["casts"][name]
            diff = a["residuals"]["legacy"]
            if set(b["images"]) != set(raybench.CASTS[name]) or set(a["residuals"]) != set(MODES[:-1]):
                raise ValueError("Incomplete crossover observations")
            links = all(i["old"] and i["new"] and i["pixels"] > 0 for i in b["images"].values())
            rays = all(matches(d) for d in b["comparisons"].values())
            sample = a["scalar"]
            check = (sample["n"] == min(64, diff["changed"]) and sample["n"] > 0 and sample["max_m"] <= EPS)
            valid &= links and rays and check and max(b["calibration"].values()) <= 1.e-12
            seen += len(b["images"])
            out.append(dict(case=key, cast=name, scalar=sample, calibration=b["calibration"], images=b["images"],
                            residuals={m: r["changed"] for m, r in a["residuals"].items()},
                            added=diff["gained"], lost=diff["lost"], changed_valid=diff["outside"],
                            prior=diff["first_parts"], open=diff["second_parts"],
                            open_to_cpu=b["comparisons"]["modern"], open_to_cuda=b["comparisons"]["cuda"]))
        for label in ("historical", "current"):
            checks = new[key][label]
            keys = {k for name in SETS for k in raybench.CASTS[name] if k != "initial"}
            if set(checks) != keys:
                raise ValueError("Missing direct check")
            valid &= all(z["host"] and z["source"] for z in checks.values())
    if seen != 10:
        raise ValueError("Incomplete crossover")
    attribution = {m: sum(r["residuals"][m] for r in out) for m in MODES[:-1]}
    return dict(supported=bool(valid), casts=out, observed_images=seen, residuals=attribution,
                scenes={k: r["scene"] for k, r in new.items()},
                checks={k: {label: r[label] for label in ("historical", "current")} for k, r in new.items()})


def note(meta, digest, data):
    x = meta["identity"]
    return dict(start=meta["start"], commit=meta["commit"], sha256=digest,
                sources=x["files_sha256"], python=x["python"], packages=x["packages"],
                device=x["spec"]["device"], cpu_s=round(sum(r["cpu_s"] for r in data.values()), 5),
                wall_s=round(sum(r["elapsed_s"] for r in data.values()), 5),
                peak_kib=max(r["max_rss_kib"] for r in data.values()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=(*CONFIG, "report"))
    mode = ap.parse_args().command
    if mode in CONFIG and (mj.__version__ != CONFIG[mode] or
                           os.environ.get("CUDA_VISIBLE_DEVICES") != ("" if mode == "legacy" else "0")):
        raise RuntimeError("Use the registered interpreter and supervisor")
    control, history = origin()
    if mode == "legacy":
        jobs = {k: (refresh.jobs()[k][0], history[k][0]) for k in PANEL}
        study.checked_log(metadata(control, mode), False, jobs, legacy)
        return
    a = read(control, "legacy")
    if mode == "modern":
        job = Modern()
        jobs = {k: (a[2][k], history[k][1]) for k in PANEL}
        study.checked_log(metadata(control, mode, a[1], job.renderer.info), False, jobs, job)
        return
    for r in a[2].values():
        load(r["payload"])
    b = read(control, "modern", a[1])
    result = evidence(a[2], b[2])
    result.update(batch=BATCH, source=control, legacy=note(*a), modern=note(*b),
                  all_prior_D=historical(history), snapshots={k: r["payload"]["sha256"] for k, r in a[2].items()},
                  snapshot_bytes=sum(r["payload"]["size"] for r in a[2].values()))
    print(json.dumps(result, sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
