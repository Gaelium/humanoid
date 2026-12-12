"""Decimal GB budget for this checkout and declared external project-only paths."""

import argparse
import contextlib
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import time
import uuid

GB = 10**9
ROOT = Path(__file__).resolve().parents[1]


def policy(total):
    if total >= 100 * GB:
        return "pause"
    if total >= 90 * GB:
        return "essential-only"
    if total >= 80 * GB:
        return "reduce"
    return "normal"


def permitted(total, kind):
    return kind in {
        "normal": {"bulk", "optional", "essential"},
        "reduce": {"bulk", "essential"},
        "essential-only": {"essential"},
        "pause": set(),
    }[policy(total)]


def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


class Budget:
    """One flock across processes. Reserve full remaining peak until job exit.

    Counts allocated blocks (including .git), never follows symlinks. Avoid
    underestimating concurrent writers even at the cost of double-counting
    partial outputs. External paths must be disjoint project-only directories.
    """

    def __init__(self, root=ROOT):
        self.root = Path(root).resolve()
        self.local = self.root / ".local"
        self.local.mkdir(exist_ok=True)
        listing = self.local / "external.json"
        self.roots = [self.root]
        for p in (json.loads(listing.read_text()) if listing.exists() else []):
            path = Path(p).resolve(strict=True)
            if not path.is_dir() or any(
                path == a or a in path.parents or path in a.parents for a in self.roots
            ):
                raise ValueError("Declare disjoint directories")
            self.roots.append(path)

    def measure(self):
        categories = {}
        free = {}
        for idx, path in enumerate(self.roots):
            device = str(path.stat().st_dev)
            free[device] = shutil.disk_usage(path).free
            output = subprocess.run(
                ["du", "-B1", "--max-depth=1", "--null", str(path)],
                capture_output=True, check=True,
            ).stdout
            total = subtotal = 0
            for line in output.split(b"\0"):
                if not line:
                    continue
                size, name = line.split(b"\t", 1)
                entry = Path(os.fsdecode(name))
                if entry == path:
                    total = int(size)
                else:
                    subtotal += int(size)
                    label = entry.name if not idx else f"external-{idx}"
                    categories[label] = categories.get(label, 0) + int(size)
            categories[f"files-{idx}"] = total - subtotal
        return categories, free

    def update(self, token=None, amount=0, kind="bulk", target=0, done=False):
        state = self.local / "budget.json"
        with (self.local / "budget.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            data = json.loads(state.read_text()) if state.exists() else {}
            jobs = {k: v for k, v in data.get("jobs", {}).items()
                    if alive(v["pid"]) and not (done and k == token)}
            categories, free = self.measure()
            used = sum(categories.values())
            pending = sum(j["bytes"] for j in jobs.values())
            device = str(self.roots[target].stat().st_dev)
            if amount < 0:
                raise ValueError("negative reservation")
            projected = used + pending + amount
            remaining = free[device] - amount - sum(
                j["bytes"] for j in jobs.values() if j["device"] == device
            )
            allowed = permitted(projected, kind) and remaining >= GB
            if token and not done and allowed and token not in jobs:
                jobs[token] = dict(bytes=amount, device=device, pid=os.getpid(), kind=kind)
            data = dict(
                actual=used, peak=max(data.get("peak", 0), used), projected=projected,
                remaining=100*GB-used, normal_remaining=80*GB-used, jobs=jobs,
                policy=policy(projected), free=free, allowed=allowed,
                categories=dict(sorted(categories.items(), key=lambda x: -x[1])),
            )
            temp = state.with_suffix(".tmp")
            temp.write_text(json.dumps(data, indent=2))
            temp.replace(state)
            return data

    @contextlib.contextmanager
    def reserve(self, amount, kind="bulk", target=0):
        token = uuid.uuid4().hex
        data = self.update(token, int(amount), kind, target)
        if not data["allowed"]:
            raise OSError(f"Storage guard refused {kind} job: {data}")
        try:
            def check():
                current = self.update(kind=kind, target=target)
                if not current["allowed"]:
                    raise OSError(f"Storage guard paused job: {current}")
                return current
            yield check
        finally:
            self.update(token, done=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gb", type=float, default=0)
    ap.add_argument("--kind", choices=["bulk", "essential", "optional"], default="bulk")
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    args = ap.parse_args()
    budget = Budget()
    if not args.cmd:
        print(json.dumps(budget.update(amount=int(args.gb * GB), kind=args.kind), indent=2))
        return
    if args.gb <= 0:
        ap.error("reserve estimated peak with --gb")
    with budget.reserve(args.gb * GB, args.kind) as check:
        process = subprocess.Popen(args.cmd)
        try:
            while True:
                try:
                    raise SystemExit(process.wait(timeout=30))
                except subprocess.TimeoutExpired:
                    check()
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == "__main__":
    main()
