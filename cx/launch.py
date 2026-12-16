"""Materialize a committed, isolated source and launch or resume a registered CPU panel."""
import argparse
import fcntl
from hashlib import sha256
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile

from .studies import STUDIES
from .reference import ROOT, CHECKPOINT, FABLE, git, verify_history

COMMANDS = ("cxsense/__init__.py", "cxsense/loads.py", "cxsense/tape.py")
FIXTURES = ("cxbench/__init__.py", "cxbench/homes.py")


def export(revision, path):
    """Use regular files only and verify every byte, including on resume."""
    if git("diff", "--name-only", CHECKPOINT, revision, "--", "robot", "scripts", "scenes"):
        raise ValueError("The registered studies require unchanged inherited modules and scenes")
    extra = COMMANDS if git("ls-tree", "--name-only", revision, "--", "cx/plan_bench.py") else ()
    if git("ls-tree", "--name-only", revision, "--", "cx/rooms.py"):
        extra += FIXTURES
    data = git("archive", "--format=tar", revision, "--", "robot", "scripts", "cx", *extra)
    content = {}
    with tarfile.open(mode="r:", fileobj=io.BytesIO(data)) as t:
        for info in t:
            if info.isdir():
                continue
            name = Path(info.name)
            if not info.isfile() or name.is_absolute() or ".." in name.parts:
                raise ValueError("Expected ordinary source files only")
            content[name] = t.extractfile(info).read()
    if not path.exists():
        path.mkdir()
        for name, data in content.items():
            f = path/name
            f.parent.mkdir(exist_ok=True, parents=True)
            with f.open("xb") as handle:
                handle.write(data)
    unexpected = set()
    for top in ("cx", "robot", "scripts", "cxsense", "cxbench"):
        for f in (path/top).rglob("*"):
            if f.is_symlink() or (f.is_file() and f.relative_to(path) not in content):
                unexpected.add(f.relative_to(path))
    if path.resolve() != path or unexpected or any((path/n).read_bytes() != x for n,x in content.items()):
        raise ValueError("Source snapshot changed")
    h = sha256()
    for name, data in sorted(content.items()):
        h.update(str(name).encode()+b"\0"+data+b"\0")
    return h.hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch", choices=STUDIES)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--panel", choices=("diagnostic", "full"), default="diagnostic")
    p.add_argument("--resume", action="store_true")
    p.add_argument("--limit", type=int, default=0, help="Run at most this many pending jobs")
    args = p.parse_args()
    if args.limit < 0 or not 1 <= args.workers <= (os.cpu_count() or 1):
        p.error("Invalid worker count or limit")
    verify_history()
    budget = ROOT/".local"/"cxjobs"
    if budget.resolve() != budget:
        raise ValueError("Redirected job path")
    budget.mkdir(exist_ok=True, parents=True)
    target = budget/args.batch
    with (budget/"scheduler.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        ref = target/"source.json"
        if args.resume:
            if target.is_symlink() or ref.is_symlink():
                raise ValueError("Unexpected symlink")
            old = json.loads(ref.read_text())
            revision = old["revision"]
            if len(revision) != 40 or any(c not in "0123456789abcdef" for c in revision):
                raise ValueError("Invalid revision")
        else:
            revision = git("rev-parse", "HEAD").decode().strip()
            if git("status", "--porcelain", "--", "cx", "robot", "scripts", *COMMANDS, *FIXTURES):
                raise ValueError("Commit and verify all controller sources first")
            target.mkdir()
        signature = export(revision, target/"source")
        identity = dict(batch=args.batch, revision=revision, source_sha256=signature, fable=FABLE)
        if args.resume:
            if old != identity:
                raise ValueError("Different inputs on resume")
        else:
            with ref.open("x") as handle:
                json.dump(identity, handle, sort_keys=True)
        env = dict(os.environ, CUDA_VISIBLE_DEVICES="", OPENBLAS_NUM_THREADS="1",
                   OMP_NUM_THREADS="1", MKL_NUM_THREADS="1", NUMEXPR_NUM_THREADS="1",
                   PYTHONNOUSERSITE="1", PYTHONDONTWRITEBYTECODE="1")
        for name in ("PYTHONPATH", "PYTHONHOME", "FABLE_SOURCE", "FABLE_ROOT"):
            env.pop(name, None)
        cmd = [sys.executable, "-B", "-s", "-m", "cx.worker", args.panel,
               str(args.workers), str(args.limit)]
        raise SystemExit(subprocess.call(cmd, cwd=target/"source", env=env, pass_fds=(lock.fileno(),)))


if __name__ == "__main__":
    main()
