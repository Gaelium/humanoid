"""Resumable named batches and single-attempt replay for synthetic experiments."""
import argparse
import concurrent.futures
import fcntl
import importlib
import itertools
import multiprocessing
import json
from pathlib import Path
import time
import uuid

import numpy as np

from . import ledger
from .storage import Budget, ROOT, GB


def expand(settings):
    grid = settings.get("grid", {})
    cases = []
    for values in itertools.product(*grid.values()):
        for case in settings.get("cases", [{}]):
            c = dict(seed=0, mode="M")
            c.update(settings["common"])
            c.update(zip(grid, values))
            c.update(case)
            cases.append(c)
    return cases


def cpu_rigid(settings,cases):
    """The separate Python stack includes native MuJoCo as well as Warp."""
    if not settings.get("cpu_rigid"):
        return False
    if any(c.get("device","cpu")!="cpu" or c.get("model") not in
            ("endcheck","sink","counter","cycle","stand","pin_bench","tilt_slide") for c in cases):
        raise ValueError("Only native CPU scenes may enter the rigid worker pool")
    return True


def clean(value):
    if isinstance(value, (float, np.floating)):
        return round(float(value), 6)
    if isinstance(value, (np.bool_, np.integer)):
        return value.item()
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [clean(v) for v in value]
    return value


def exact_case(row,directory=ROOT/"evidence"):
    """Resolve a case from immutable config bytes, never the rounded display copy."""
    path=directory/"configs"/(row["batch"]+".json")
    if ledger.hash_file(path)!=row["config_sha256"]:
        raise ValueError("Configuration digest mismatch")
    obj=json.loads(path.read_text())
    if obj["revision"]!=row["revision"] or obj["code_sha256"]!=row["code_sha256"]:
        raise ValueError("Revision mismatch")
    settings=obj["settings"]
    if "grid" in settings:
        if "grid_order" in obj:
            if set(settings["grid"])!=set(obj["grid_order"]):
                raise ValueError("Grid keys differ")
            settings["grid"]={k:settings["grid"][k] for k in obj["grid_order"]}
        else:
            # Schema 1 lacks grid order. Verify the unsorted, versioned input.
            scene=json.loads((ROOT/"scenes"/path.name).read_text())
            if scene!=settings:
                raise ValueError("Original grid not available")
            settings=scene
    case=expand(settings)[row["case"]]
    check_initial(row,case,obj["schema"])
    return case


def check_initial(row,case,schema):
    if row["initial"]==case:
        return
    # The legacy worker rounded all floats in the row. Restrict that
    # compatibility to the audited batches, never to future configurations.
    if (schema==2 and row["batch"] in {"scan","staticview","floorview","feelswitch",
            "routepilot","nohandle","localjaw","tripjaw","stickeval","leveleval","beveleval"}
            and row["initial"]==clean(case)):
        return
    raise ValueError(f"Initial conditions differ for {row['id']}")


def media_source(row):
    """A resumed batch is a new original. Only the replay command cites a finished take."""
    replay=row["batch"].startswith("replay-") and row.get("parent") is not None
    return (row["parent"] if replay else row["id"]),replay


def worker(job, package="robot",nvidia=False):
    directory, ctx, i, case, parent, capture_path = job
    if case.get("device")=="cuda:0":
        # Release unreachable graphs from the *previous* job before probing VRAM.
        import gc
        gc.collect()
    with ledger.attempt(directory, ctx, i, case, parent) as row:
        module = importlib.import_module(f".{case['model']}", package)
        if capture_path:
            Capture = importlib.import_module(".film", package).Capture
            ident,replay=media_source(row)
            with Capture(capture_path,ident,case,replay) as recorder:
                if nvidia:
                    from .egl_guard import Render
                    display=Render(recorder)
                    try:
                        module.solve(case,row,display)
                        row["graphics"]=display.finish()
                    finally:
                        display.close()
                else:
                    module.solve(case, row, recorder)
        else:
            module.solve(case, row)
        converted=clean(row)
        converted["initial"]=case
        row.update(converted)
    return row


def replace_interrupted(directory,settings):
    """A corrected implementation must preserve every requested case in order."""
    name=settings["replaces"]
    config=json.loads((directory/"configs"/(name+".json")).read_text())
    prior=config["settings"]
    if "grid" in prior:
        grid=prior["grid"]
        prior["grid"]={k:grid[k] for k in config["grid_order"]}
    if expand(settings)!=expand(prior):
        raise ValueError("Replacement cases differ")
    if prior.get("replaces") or any((directory/"pending"/name).glob("*.json")):
        raise ValueError("Original batch must be packed and have no predecessor")
    rows=list(ledger.records(directory,name))
    done=[r["case"] for r in rows if r["outcome"]!="interrupted"]
    if done and settings.get("retain")!=sorted(set(done)):
        raise ValueError("Explicitly retain every completed case")
    if len(done)!=len(set(done)) or not done and settings.get("retain"):
        raise ValueError("Conflicting completed cases")
    parents={r["case"]:r["id"] for r in rows if r["case"] not in done}
    if not parents:
        raise ValueError("Only interrupted batches can be replaced")
    return parents


def successor(directory,name):
    for p in (directory/"configs").glob("*.json"):
        if json.loads(p.read_text())["settings"].get("replaces")==name:
            return p.stem
    return name


def batch(args):
    name = args.batch
    directory = ROOT / (".local/development" if args.dev else "evidence")
    settings = json.loads((ROOT/"scenes"/(name+".json")).read_text())
    accelerated = settings.get("runtime") == "accelerated"
    graphics=getattr(args,"nvidia",False)
    cases = expand(settings)
    isolated_cpu=cpu_rigid(settings,cases)
    if graphics and ((accelerated and not isolated_cpu) or not args.capture or args.workers>2):
        raise ValueError("NVIDIA EGL requires CPU rigid capture with one or two workers")
    if accelerated and not isolated_cpu and args.workers != 1:
        raise ValueError("One device process per batch. Specify parallel worlds in the scene.")
    work = ROOT/".local"
    budget = Budget()
    with (work/(name+".lock")).open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if not args.dev:
            import subprocess
            new=successor(directory,name)
            if new!=name:
                raise ValueError(f"Superseded incomplete batch. Use {new}.")
            dirty = subprocess.check_output(["git", "status", "--porcelain", "--",
                                             "robot", "native", "requirements.lock",
                                             "accelerated/requirements.lock"], text=True)
            if dirty:
                raise ValueError("Commit input code first or use --dev")
        if args.dev:
            name += "-" + uuid.uuid4().hex[:8]
        # Includes interrupted markers, packed shards and temp copies.
        size = .05*GB + 30_000*len(cases) + (.04*GB*len(cases) if args.capture else 0)
        # Native flex wrist histories grow to 24 MB each. Keep room for the
        # previous state and atomic replacement per active three-layer solver.
        size+=.060*GB*sum(c.get("model")=="laundry_contact" and c.get("task")=="pile" for c in cases)
        if graphics:
            size+=.3*GB  # private EGL shader cache
        if accelerated and not isolated_cpu:
            size += 2*GB  # Warp JIT, driver cache, temporary module builds
        with budget.reserve(size, "optional" if args.capture else "bulk") as check:
            # Freeze the source before forking. Long jobs can outlast edits to the checkout.
            package = "robot"
            def freeze(revision, digest):
                nonlocal package
                from .snapshot import snapshot
                package = snapshot(revision,digest)
            ctx = ledger.context(name, settings, directory, frozen=not args.dev,
                                 verify_source=None if args.dev else freeze)
            old = ledger.pack(directory, name)
            done = {r["case"] for r in old if r["outcome"] != "interrupted"}
            retries = replace_interrupted(directory,settings) if not args.dev and "replaces" in settings else {}
            if "retain" in settings and not args.dev:
                if "replaces" not in settings or done.intersection(settings["retain"]):
                    raise ValueError("Invalid retained cases")
                done.update(settings["retain"])
            retries.update({r["case"]: r["id"] for r in old if r["outcome"] == "interrupted"})
            jobs = [(directory, ctx, i, c, retries.get(i),
                    work/"clips"/f"{name}-{i:04d}" if args.capture else None)
                    for i, c in enumerate(cases) if i not in done]
            print(name, len(jobs), "pending", len(done), "finished", flush=True)
            start = last_check = time.monotonic()
            try:
                with concurrent.futures.ProcessPoolExecutor(args.workers,
                        mp_context=multiprocessing.get_context("fork")) as pool:
                    it = iter(jobs)
                    active = {pool.submit(worker,job,package,graphics) for job in itertools.islice(it, args.workers)}
                    while active:
                        ready, active = concurrent.futures.wait(active, timeout=20,
                              return_when=concurrent.futures.FIRST_COMPLETED)
                        if time.monotonic()-last_check >= 20:
                            check()
                            last_check = time.monotonic()
                        for future in ready:
                            result = future.result()
                            if args.verbose:
                                print(json.dumps(result, indent=2), flush=True)
                            elif len(cases) < 80:
                                print(result["id"], result["outcome"], result["events"], flush=True)
                            job = next(it, None)
                            if job:
                                active.add(pool.submit(worker,job,package,graphics))
            finally:
                rows = ledger.pack(directory, name)
            elapsed = time.monotonic()-start
            incomplete = sum(r["outcome"]=="interrupted" for r in rows)
            print(f"{sum(r['outcome']=='pass' for r in rows)}/{len(rows)-incomplete} passed, {incomplete} interrupted,"
                  f" {elapsed:.2f} s, {len(jobs)/max(elapsed, .001):.2f} new attempts/s")
            if rows:
                print(f"Worker peak {max(r.get('worker_peak_kib',0) for r in rows)/1024:.1f} MiB")
            print(f"Usage {check()['actual']/GB:.4f} GB")


def replay(args):
    directory = ROOT / "evidence"
    original = next((row for row in ledger.records(directory, args.id.rsplit("-", 2)[0])
                     if row["id"] == args.id), None)
    if not original:
        raise ValueError("Unknown ID. Run from a checkout containing the evidence.")
    if original["outcome"]=="interrupted":
        new=successor(directory,original["batch"])
        successor_settings=json.loads((directory/"configs"/(new+".json")).read_text())["settings"]
        if original["case"] in successor_settings.get("retain",[]):
            new=original["batch"]
        replacement = next((row for row in ledger.records(directory,new)
                            if row["case"]==original["case"] and row["outcome"]!="interrupted"),None)
        if replacement is None:
            raise ValueError("No completed reference for interrupted case. Resume the named batch.")
        print("Interrupted attempt. Verifying completed retry",replacement["id"])
        original = replacement
    config_file = directory / "configs" / (original["batch"] + ".json")
    if ledger.hash_file(config_file) != original["config_sha256"]:
        raise ValueError("Input digest mismatch")
    config = json.loads(config_file.read_text())
    accelerated = config["settings"].get("runtime") == "accelerated"
    env = ledger.environment(config["settings"])
    if config["environment"]["lock"] != env["lock"] or (accelerated and config["environment"]!=env):
        raise RuntimeError("Use the dependency lock at "+original["revision"])
    with Budget().reserve((2.12 if accelerated else .12)*GB, "optional" if args.capture else "bulk"):
        package = "robot"
        if ledger.code_hash() != original["code_sha256"]:
            from .snapshot import snapshot
            package = snapshot(original["revision"], original["code_sha256"])
            print("Loaded verified sources from", original["revision"], flush=True)
        name = "replay-"+uuid.uuid4().hex[:8]
        store = ROOT/".local/replays"
        ledger.atomic(store/"configs"/(name+".json"),config_file.read_text())
        ctx = {k: original[k] for k in ("code_sha256","revision","environment","config_sha256")}
        ctx["batch"] = name
        path = ROOT/".local/clips"/args.id if args.capture else None
        result = worker((store, ctx, original["case"], exact_case(original), args.id, path), package)
        ledger.pack(store, ctx["batch"])
        print(json.dumps(result, indent=2))
        for key in ("assets_sha256", "outcome", "events", "metrics"):
            if key == "metrics":
                if any(result[key].get(k) != val for k, val in original[key].items()):
                    raise ValueError(f"Replay mismatch: {key}")
                continue
            if result[key] != original[key]:
                raise ValueError(f"Replay mismatch: {key}")
        print("Replay matches assets, outcome, events and metrics.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(required=True)
    p = sub.add_parser("batch")
    p.add_argument("batch")
    p.add_argument("--dev", action="store_true")
    p.add_argument("--workers", type=int, default=1, choices=range(1, 33))
    p.add_argument("--capture", action="store_true")
    p.add_argument("--verbose", action="store_true")
    p.add_argument("--nvidia",action="store_true",help="Monitor NVIDIA EGL for CPU rigid captures")
    p.set_defaults(handle=batch)
    p = sub.add_parser("replay")
    p.add_argument("id")
    p.add_argument("--capture", action="store_true")
    p.set_defaults(handle=replay)
    args = ap.parse_args()
    args.handle(args)
