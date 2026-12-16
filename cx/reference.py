"""Read only the explicitly listed development evidence from the two histories."""
import csv
from hashlib import sha256
import io
import json
from pathlib import Path
import subprocess

CHECKPOINT = "0db3004dc9689f8f8f0aa4af2199df5ce8d044ee"
FABLE = "9824e719022a6a34198d291a9e92998af14a4aaa"
G7 = ("fxdev06", "fxbimanual03", "fxhandoff03", "fxwipe03")
HARDWARE = "fxhwctl-flatmixed-01"
HEADING = "fxturn-probe-01"
RECOVERY = ("fxrecover07", "fxrecover08")
LOCAL = G7 + RECOVERY + (HARDWARE, HEADING)
ROOT = Path(__file__).resolve().parents[1]


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def verify_history():
    """Require both exact commit objects. Never use a moving branch as a source."""
    for ref in CHECKPOINT, FABLE:
        if git("rev-parse", ref + "^{commit}").decode().strip() != ref:
            raise ValueError("Commit mismatch")
    if git("merge-base", FABLE, CHECKPOINT).decode().strip() != CHECKPOINT:
        raise ValueError("Different ancestry")
    if git("diff", "--name-only", CHECKPOINT, FABLE, "--", "robot", "scripts", "scenes"):
        raise ValueError("Re-audit inherited dynamics, code and scenes")


def sha(data):
    return sha256(data).hexdigest()


def records(data):
    reader = csv.DictReader(io.StringIO(data.decode("utf-8"), newline=""))
    if not reader.fieldnames or len(set(reader.fieldnames)) != len(reader.fieldnames):
        raise ValueError("Missing or duplicate CSV header")
    for row in reader:
        if None in row or None in row.values():
            raise ValueError("Malformed CSV")
        yield row


def committed(name, ext, hashes):
    if name not in G7 + ("fxrecover07",) or ext not in ("csv", "json"):
        raise ValueError("Unknown development reference")
    filename = f"fable/evidence/{name}.{ext}"
    data = git("show", FABLE + ":" + filename)
    hashes[filename] = sha(data)
    return list(records(data)) if ext == "csv" else json.loads(data)


def saved(directory, name, hashes):
    """Read only the fixed observations. Do not execute or copy local code."""
    if name not in LOCAL:
        raise ValueError("Only registered development observations may be read")
    path = Path(directory) / name / "runs.jsonl"
    if path.is_symlink() or path.parent.is_symlink() or path.stat().st_size > 32_000_000:
        raise ValueError("Expected a local batch of regular, compact records")
    data = path.read_bytes()
    hashes[name + "/runs.jsonl"] = sha(data)
    rows = [json.loads(line) for line in data.splitlines()]
    if not rows or any(r.get("batch") != name or "error" in r for r in rows):
        raise ValueError(f"Missing rows, batch mismatch or error in {name}")
    return rows
