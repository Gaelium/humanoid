"""Is the data of study 18 what the controller had? Everything against what the lists and the stored runs say. Simulated.

    python -m study18.proof frames               every stored frame through control.sight.find once more: the stored fit has to come out bit for bit, on the stored model and on the planner's model built anew, whose boxes have to stand where
                                                 the stored ones stand; and the form of today, played over the looks, has to believe the same looks and end with the same corrections
    python -m study18.proof runs BATCH ...       every run against the stored one of the same request and condition, field by field (plant/same7.py), and the true offsets of each look against metrics.sight
    python -m study18.proof clean                no home path, name or true offset in what a study may read
"""
import json
import sys
import time

import numpy as np

from . import lists, looks


def same(a, b):
    return a is b if a is None or b is None else a.keys() == b.keys() and all(np.array_equal(a[k], b[k]) for k in a)


def frames(home=looks.HOME, half=None):
    """-> number of looks that are not the same"""
    n, bad, spent, stands, moved, built = 0, [], 0., 0, 0, {}
    for run in looks.load(half, home=home):
        key = run.program
        if key not in built:
            built.clear()
            with run.world() as w:
                built[key] = w
        w = built[key]
        for i, look in enumerate(run.looks):
            t = time.perf_counter()
            cloud = look.cloud()
            fits = {k: looks.find(cloud, look.model, k, run.settings["bulk"]) for k in look.arms}
            spent += time.perf_counter() - t
            w.set(look.q["a"], look.q["b"], base=(look.base, 0., 0.), gaps=(look.open["a"], look.open["b"]))
            there = w.names == run.names and np.array_equal(w.m.geom_size, look.model.size) and np.array_equal(w.m.geom_type, look.model.type) and np.array_equal(w.v.geom_xpos, look.model.xpos) and np.array_equal(w.v.geom_xmat, look.model.xmat)
            real = {k: looks.find(cloud, w, k, run.settings["bulk"]) for k in look.arms}
            n, stands = n + 1, stands + there
            if fits.keys() != look.fits.keys() or not all(same(fits[k], look.fits[k]) and same(real[k], look.fits[k]) for k in fits):
                bad.append((run.id, i))
        z = looks.play(run, looks.stored)
        used = [sorted(x["hand"] for x in look.notes if x["used"]) for look in run.looks]
        last = run.phases[-1]["goals"]
        if used != [sorted(x) for x in z["found"]] or z["goals"].keys() != last.keys() or any(not np.array_equal(z["goals"][k], np.array(last[k])[:3]) for k in last):
            moved += 1
    print(f"{n - len(bad)} of {n} looks give the stored fit bit for bit, on the stored model and on the one built anew; {stands} of {n} models stand box for box where the stored one stands. {bad[:5] or ''}")
    print(f"The form of today played over the stored fits: {moved} runs believe other looks or end with other corrections. {spent / max(n, 1):.2f} s for a look")
    return len(bad) + (n - stands) + moved


def runs(*batches):
    from plant import same7
    from . import looks as here
    kept, new, equal, total, alone, sights, off = {}, {}, 0, 0, 0, 0, 0
    for batch in batches:
        for x in here.rows(batch):
            for r in x["record"]["runs"] if x["status"] == "done" else ():
                new[json.dumps([x["params"]["keep"], x["params"]["set"], x["params"]["index"], x["params"].get("draw", 0), r["condition"]["name"]], sort_keys=True)] = x["params"], r
    for text, (p, r) in new.items():
        z, name = r.get("study18"), p["keep"]["stored"]
        if z:                                                       # the record rounds the true offset to .01 mm
            for mine, his in zip(z["true"]["looks"], r["metrics"]["sight"], strict=True):
                sights += 1
                off += any(np.abs(np.subtract(mine["hands"][k]["true_mm"], his["true_mm"][k])).max() > .005 + 1e-9 for k in "ab") or abs(mine["t"] - his["t"]) > .0005 + 1e-9
        if name not in kept and name:
            kept[name] = {}
            for x in here.rows(name):
                q = x["params"]
                if x["status"] == "done" and (q.get("options") or {}).get("sight"):
                    kept[name].update({json.dumps([{k: v for k, v in q.items() if k not in ("conditions", "study")}, c["condition"]["name"]], sort_keys=True): c for c in x["record"]["runs"]})
        q = {k: v for k, v in p.items() if k not in ("conditions", "study", "keep", "entry")}
        was = kept.get(name, {}).get(json.dumps([q, r["condition"]["name"]], sort_keys=True))
        if was is None:
            alone += 1
            continue
        total += 1
        a, b = same7.leaves(was), same7.leaves({k: v for k, v in r.items() if k != "study18"})
        odd = same7.differing(a, b, ("request.study", "metrics.order"))
        equal += not odd
        if odd:
            print(p["set"], p["index"], r["condition"]["name"], name, f"same final state: {was['hashes'].get('final') == r['hashes'].get('final')};", "; ".join(f"{k} {a.get(k, 'none')!r} -> {b.get(k, 'none')!r}"[:160] for k in odd[:5]))
    print(f"{equal} of {total} runs equal the stored one in every field but clocks, the word study and the order of the runs; {alone} runs have no stored one to be held against")
    print(f"True offsets: {sights - off} of {sights} looks agree with metrics.sight to its last digit")
    return total - equal + off


def numbers(x):
    if isinstance(x, dict):
        for v in x.values():
            yield from numbers(v)
    elif isinstance(x, (list, tuple)):
        for v in x:
            yield from numbers(v)
    elif isinstance(x, float):
        yield x


def clean(home=looks.HOME):
    import getpass
    from pathlib import Path
    words, bad, true = [b"/home/", b"/tmp/", str(Path.home().name).encode() + b"/", b"/" + getpass.getuser().encode()], [], looks.truth(home)
    secret = lambda x: {round(v, 9) for v in numbers(x) if abs(v) > 1e-6}
    n = 0
    files = [home / "index.json", home / "truth" / "truth.json", *sorted((home / "programs").glob("*.pkl")), *sorted((home / "runs").glob("*.npz"))]
    for path in files:
        data = path.read_bytes()
        if path.suffix == ".npz":
            with np.load(path) as f:
                data = f["meta"].tobytes()
                if set(f.files) != {"images", "xpos", "xmat", "type", "size", "meta"}:
                    bad.append((path.name, "another field"))
            meta = json.loads(data)
            if hit := secret(meta) & secret([[h[k][x] for x in ("true_mm", "turn_mrad")] for z in ("looks", "phases") for q in true[path.stem]["true"][z] for h in [q["hands"]] for k in "ab"]):
                bad.append((path.name, f"true offsets {sorted(hit)[:3]}"))
            if any(f'"{c}"'.encode() in data for c in lists.SIX if c != "none"):
                bad.append((path.name, "the name of a condition"))
        n += 1
        bad += [(path.name, w.decode()) for w in words if w in data]
    size = sum(p.stat().st_size for p in home.rglob("*") if p.is_file())
    print(f"{n - len({b[0] for b in bad})} of {n} files hold no home path and no name, and of the {len(true)} runs none holds a true offset or the name of a condition. {size / 1e6:.0f} MB in all. {bad[:5] or ''}")
    return len(bad)


if __name__ == "__main__":
    what, *more = sys.argv[1:] or ["help"]
    sys.exit(dict(frames=lambda: frames(half=more[0] if more else None), runs=lambda: runs(*more), clean=clean).get(what, lambda: print(__doc__))() and 1 or 0)
