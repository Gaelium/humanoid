"""Compare the encoder veto against rigid camera displacement on frozen tapes."""
import csv
from hashlib import sha256
import json
import tempfile

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from cx import reference, replay
from .standstill import COUNT, LIMIT, PAIRS, RADIUS, TRACK, anchors, veto

ROOT = reference.ROOT
SOURCE = ROOT/".local/cxsense/cxview02"
FILES = ("cxsense/standstill.py", "cxsense/wheels.py", "cxsense/wheels_protocol.md",
         "cxsense/cxview02.csv", "cxsense/cxview02.json", "cx/replay.py",
         "robot/depth.py", "robot/home_view.py", "robot/instruments.py", "robot/machine.py")
POLICIES = ("C", "O", "P", "late")
N_DRAW = 10000


def ledger():
    prior = json.loads((ROOT/"cxsense/cxview02.json").read_bytes())
    raw = (SOURCE/"rows.jsonl").read_bytes()
    if (sha256(raw).hexdigest() != prior["rows_sha256"] or prior["batch"] != "cxview02"
            or len(raw.splitlines()) != 9 or prior["packages"]["mujoco"] != mj.__version__):
        raise ValueError("Run with the full cxview02 recording and its exact MuJoCo")
    with (ROOT/"cxsense/cxview02.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    index = {(r["task"], r["cell"], r["mode"]): r for r in rows}
    if len(index) != 36 or len(rows) != 36:
        raise ValueError("Ambiguous published tape references")
    unique = {}
    reused = {}
    for group in map(json.loads, raw.splitlines()):
        for mode, record in group["methods"].items():
            row = index.pop((group["task"], group["cell"], mode))
            digest = record.get("tape", {}).get("sha256", "")
            if (digest != row["tape_sha256"] or bool(digest) != bool(record["executed"])
                    or record["run"] in reused):
                raise ValueError("Different stored execution")
            if not digest:
                continue
            if record.get("reused_from"):
                reused[record["run"]] = (record["reused_from"], digest)
                continue
            if digest in unique:
                raise ValueError("Repeated independent tape")
            unique[digest] = record
    if (index or len(unique) != 20
            or any(unique[h]["run"] != name for name, h in reused.values())):
        raise ValueError("Incomplete or unmatched recordings")
    return prior["rows_sha256"], unique, sorted(reused)


def target_motion(root):
    """Score full 3D movement of a virtual rigid target grid without scene labels."""
    q = np.asarray(root)
    if (q.ndim != 2 or q.shape[1] != 7 or len(q) < 3 or not np.isfinite(q).all()
            or not np.allclose(np.linalg.norm(q[:, 3:], axis=1), 1., rtol=0., atol=1.e-6)):
        raise ValueError("Invalid chassis pose")
    rot = Rotation.from_quat(q[:, [4, 5, 6, 3]]).as_matrix()
    pts = q[:, None, :3] + anchors() @ rot.transpose(0, 2, 1)
    n = len(q)-2
    return np.maximum.reduce([np.linalg.norm(pts[i:i+n]-pts[j:j+n], axis=2).max(axis=1)
                              for i, j in PAIRS])


def score(hold, t, motion):
    moving = motion >= LIMIT
    miss = moving & ~hold
    return dict(missed=int(miss.sum()), quiet_holds=int((~moving & hold).sum()),
                worst_mm=round(float(motion[miss].max(initial=0.)*1000), 5),
                first_s=round(float(t[miss][0]), 3) if miss.any() else None,
                last_s=round(float(t[miss][-1]), 3) if miss.any() else None)


def analyze(record):
    z = replay.unpack(SOURCE, record)
    with tempfile.NamedTemporaryFile(dir=SOURCE.parent, suffix=".mjb") as scratch:
        scratch.write(z["model"].tobytes())
        scratch.flush()
        m = mj.MjModel.from_binary_path(scratch.name)
    if m.nq != z["qpos"].shape[1] or m.nu != z["ctrl"].shape[1]:
        raise ValueError("Different model dimensions")
    names = ("left", "right")
    for sign, name in zip((1, -1), names):
        if (m.actuator(name).trnid[0] != m.joint(name).id
                or not np.isclose(m.body(name).pos[1], sign*TRACK/2)
                or not np.isclose(m.geom(name+"tire").size[0], RADIUS)
                or m.joint(name).type[0] != mj.mjtJoint.mjJNT_HINGE):
            raise ValueError("Incompatible drive")
    joint = m.joint("chassis")
    if joint.type[0] != mj.mjtJoint.mjJNT_FREE:
        raise ValueError("Require a free chassis")
    base = int(joint.qposadr[0])
    angles = z["qpos"][:, [m.joint(k).qposadr[0] for k in names]]
    commands = z["ctrl"][:, [m.actuator(k).id for k in names]]
    t = z["t"][2:]
    gate = veto(z["t"], np.rint(angles*(1./COUNT)), commands, t)
    if not gate.valid.all():
        raise ValueError("Gaps in wheel measurements")
    prediction = (gate.command, gate.encoders, gate.combined, np.r_[True, gate.combined[:-1]])
    motion = target_motion(z["qpos"][:, base:base+7])
    return dict(task=record["task"], cell=record["cell"], mode=record["mode"],
                sha256=record["tape"]["sha256"], windows=len(t), moving=int((motion >= LIMIT).sum()),
                max_mm=round(float(motion.max()*1000), 4),
                policies={k: score(p, t, motion) for k, p in zip(POLICIES, prediction)})


def summarize(records):
    requests = sorted({(r["task"], r["cell"]) for r in records})
    windows = sum(r["windows"] for r in records)
    moving = sum(r["moving"] for r in records)
    if not 0 < moving < windows:
        raise ValueError("Need both moving and quiet reference windows")
    out = {}
    for name in POLICIES:
        vals = [r["policies"][name] for r in records]
        out[name] = dict(missed=sum(v["missed"] for v in vals),
                         quiet_holds=sum(v["quiet_holds"] for v in vals),
                         tapes_missed=sum(v["missed"] > 0 for v in vals),
                         worst_mm=max(v["worst_mm"] for v in vals))

    ids = np.random.default_rng(9464).integers(len(requests), size=(N_DRAW, len(requests)))
    deltas = {}
    for feature in ("missed", "quiet_holds"):
        group = []
        for req in requests:
            rows = [r for r in records if (r["task"], r["cell"]) == req]
            count = sum(r["moving"] if feature == "missed" else r["windows"]-r["moving"] for r in rows)
            group.append([count]+[sum(r["policies"][p][feature] for r in rows) for p in POLICIES])
        totals = np.asarray(group, dtype=float)
        sampled = totals[ids].sum(axis=1)
        good = sampled[sampled[:, 0] > 0]
        endpoint = totals.sum(axis=0)
        deltas[feature] = {}
        for j, name in enumerate(POLICIES, 1):
            if name == "P":
                continue
            diff = 100*(good[:, 3]-good[:, j])/good[:, 0]
            deltas[feature]["P-"+name] = dict(
                delta_pp=round(100*(endpoint[3]-endpoint[j])/endpoint[0], 4),
                mix95_pp=np.quantile(diff, [.025, .975]).round(4).tolist(), draws=len(good))
    advance = out["P"]["missed"] == 0 and 10*out["P"]["quiet_holds"] <= windows-moving
    return dict(windows=windows, moving=moving, quiet=windows-moving, requests=len(requests),
                policies=out, deltas=deltas, advance=advance)


def report():
    commit = reference.git("rev-parse", "HEAD").decode().strip()
    files = {}
    for path in FILES:
        data = (ROOT/path).read_bytes()
        if data != reference.git("show", commit+":"+path):
            raise ValueError("Freeze before evaluation")
        files[path] = sha256(data).hexdigest()
    digest, records, aliases = ledger()
    rows = [analyze(row) for row in records.values()]
    return dict(batch="cxwheel01", source=commit, files=files, rows_sha256=digest,
                aliases=aliases, recordings=rows, **summarize(rows))


if __name__ == "__main__":
    print(json.dumps(report(), sort_keys=True, indent=2, allow_nan=False))
