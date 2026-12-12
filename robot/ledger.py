"""Compact attempt ledger. Each batch has immutable shared inputs.

Before simulation, persist an interrupted marker. Atomic replace on completion.
Fragments are independently resumable and are packed at batch boundaries.
"""
import contextlib
import datetime
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import re
import resource
import subprocess
import time
import uuid

from .storage import ROOT


def canonical(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def hash_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(2**20), b""):
            h.update(block)
    return h.hexdigest()


def atomic(path, value):
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix("." + uuid.uuid4().hex + ".tmp")
    tmp.write_text(value)
    tmp.replace(path)


def revision():
    return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()


def source_files():
    return sorted(p for folder in ("robot", "native") for p in (ROOT / folder).rglob("*")
                  if p.suffix in {".py", ".cpp", ".h", ".hpp"})


def code_hash():
    return digest(canonical({str(p.relative_to(ROOT)): hash_file(p)
                             for p in source_files()}).encode())


def environment(settings):
    runtime = settings.get("runtime", "classic")
    env = dict(python=platform.python_version(), platform=platform.machine())
    if runtime == "classic":
        return dict(env, lock=hash_file(ROOT/"requirements.lock"),
                    **{pkg: importlib.metadata.version(pkg) for pkg in ("mujoco", "numpy")})
    if runtime != "accelerated":
        raise ValueError("Unknown simulation runtime")
    packages = ("mujoco-core", "mujoco-warp", "warp-lang", "newton",
                "nvidia-ml-py", "numpy", "scipy")
    for package in packages:
        try:
            env[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError as exc:
            raise RuntimeError("Run bash scripts/gpu-setup.sh then bash scripts/gpu-run.sh") from exc
    return dict(env, mujoco=env["mujoco-core"], lock=hash_file(ROOT/"accelerated/requirements.lock"))


def replay_command(ident, accelerated):
    runner = "bash scripts/gpu-run.sh" if accelerated else "python -m robot.run"
    return f"{runner} replay {ident}"


def context(name, settings, directory=ROOT / "evidence", *, frozen=False, verify_source=None):
    if not re.fullmatch("[a-z][a-z0-9_-]*", name):
        raise ValueError("invalid batch name")
    env = environment(settings)
    path = directory / "configs" / f"{name}.json"
    config = dict(schema=3, batch=name, settings=settings, environment=env,
                  grid_order=list(settings.get("grid", {})),
                  code_sha256=code_hash(), revision=revision())
    existing = path.exists()
    if existing:
        old = json.loads(path.read_text())
        # Only the named runner immediately loading a verified Git snapshot may
        # resume a previous source version. Environment and inputs stay frozen.
        if frozen:
            if old["schema"] in (1,2):
                config["schema"]=old["schema"]
            if old["schema"]==1:
                config.pop("grid_order",None)
            config["code_sha256"] = old["code_sha256"]
        if dict(config, revision=old["revision"]) != old:
            raise ValueError(f"frozen batch {name} differs, use a new name")
        config = old
    # If the checkout changes between the clean-tree test and hashing,
    # never publish an unusable config that would prevent a clean retry.
    if verify_source is not None:
        verify_source(config["revision"], config["code_sha256"])
    if not existing:
        atomic(path, json.dumps(config, sort_keys=True, indent=2) + "\n")
    version=f"CPython-{env['python']}/MuJoCo-{env['mujoco']}"
    if "warp-lang" in env:
        version+=f"/Warp-{env['warp-lang']}/Newton-{env['newton']}"
    return dict(batch=name, config_sha256=hash_file(path), environment=version,
                revision=config["revision"], code_sha256=config["code_sha256"])


def records(directory=ROOT / "evidence", batch="*"):
    for shard in sorted((directory / "runs").glob(batch + ".*.jsonl")):
        for line in shard.read_text().splitlines():
            yield json.loads(line)


def pack(directory, batch):
    """Single writer, after all workers finish. Keep unique interrupted attempts."""
    existing = {r["id"]: r for r in records(directory, batch)}
    for marker in sorted((directory / "pending" / batch).glob("*.json")):
        row = json.loads(marker.read_text())
        existing[row["id"]] = row
    rows = sorted(existing.values(), key=lambda r: (r["case"], r["utc"]))
    blocks=[]
    size=0
    for row in rows:
        line=canonical(row)+"\n"
        length=len(line.encode())
        if not blocks or len(blocks[-1])==100 or size+length>950_000:
            blocks.append([])
            size=0
        blocks[-1].append(line)
        size+=length
    # New attempts only insert rows. Persist shifted tails first so an
    # interruption can duplicate, but never erase, an existing attempt.
    for i in reversed(range(len(blocks))):
        path = directory / "runs" / f"{batch}.{i:04d}.jsonl"
        atomic(path, "".join(blocks[i]))
    for marker in (directory / "pending" / batch).glob("*.json"):
        if marker.stem in existing:
            marker.unlink()  # serialized above
    return rows


@contextlib.contextmanager
def attempt(directory, shared, case, conditions, parent=None):
    now = datetime.datetime.now(datetime.timezone.utc)
    ident = f"{shared['batch']}-{case:04d}-{uuid.uuid4().hex[:8]}"
    row = dict(shared, id=ident, utc=now.isoformat(timespec="milliseconds"),
               case=case, initial=conditions, seed=conditions["seed"],
               mode=conditions["mode"], design=conditions["design"],
               assets_sha256=shared["config_sha256"], outcome="interrupted",
               interventions=0, retries=0, parent=parent, metrics={}, events=[],
               replay=replay_command(ident, "/Warp-" in shared["environment"]))
    marker = directory / "pending" / shared["batch"] / f"{ident}.json"
    atomic(marker, canonical(row))
    start = time.monotonic()
    try:
        yield row
        if row["outcome"] not in {"pass", "fail", "excluded", "aborted"}:
            raise ValueError("Missing terminal outcome")
        canonical(row)
    except BaseException as err:
        row.update(outcome="interrupted", events=[type(err).__name__], metrics={})
        raise
    finally:
        row["wall_s"] = round(time.monotonic()-start, 5)
        row["worker_peak_kib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        atomic(marker, canonical(row))
