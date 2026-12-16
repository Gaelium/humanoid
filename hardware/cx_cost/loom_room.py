"""cxloom03. Passive room and article check for a proposed protected body.

Reads the 26 archived execution paths used by loom_motion. No stepping,
replanning, contact solver calls, frame synthesis or changes to source XML.
"""
from dataclasses import dataclass
from pathlib import Path
import csv
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from . import harness_fit as fit, loom_guard as guard, loom_motion as motion


@dataclass
class Solid:
    name: str
    center: np.ndarray
    axes: np.ndarray  # rows, transformed local basis
    half: np.ndarray
    pad: np.ndarray  # per interval, isotropic chord allowance
    exact: bool = True

    def __post_init__(self):
        ext = np.abs(self.axes.transpose(0, 2, 1)) @ self.half
        self.bounds = np.column_stack((self.center-ext, self.center+ext))


def pose(q):
    r = Rotation.from_quat(q[:, [4, 5, 6, 3]])
    return q[:, :3]*1000, r.as_matrix(), (r[:-1].inv()*r[1:]).magnitude()


def room(mj, model, q):
    """All collidable nonrobot shapes in the two registered experiments."""
    n = len(q)
    base = model.body("base").id
    obj = model.body("article").id
    joint = model.joint("object").id
    if model.jnt_type[joint] != mj.mjtJoint.mjJNT_FREE or model.jnt_bodyid[joint] != obj:
        raise ValueError("Only archived rigid article cases")
    poses = {0: (np.zeros((n, 3)), np.broadcast_to(np.eye(3), (n, 3, 3)), np.zeros(n-1)),
             obj: pose(q[:, model.jnt_qposadr[joint]:])}
    floor = False
    for i, body in enumerate(model.geom_bodyid):
        if model.body_rootid[body] == base or not (model.geom_contype[i] or model.geom_conaffinity[i]):
            continue
        typ = model.geom_type[i]
        name = model.geom(i).name
        if typ == mj.mjtGeom.mjGEOM_PLANE:
            if name != "floor" or np.any(model.geom_pos[i]) or model.geom_quat[i, 0] != 1:
                raise ValueError("Unexpected plane")
            floor = True
            continue
        translation, orient, turn = poses[body]
        axes = Rotation.from_quat(model.geom_quat[i, [1, 2, 3, 0]]).as_matrix()
        center = 1000*(model.geom_pos[i] + axes @ model.geom_aabb[i, :3])
        half = 1000*model.geom_aabb[i, 3:]
        dep = (np.linalg.norm(center)+np.linalg.norm(half))*turn**2/8
        yield Solid(name, translation + orient @ center, (orient @ axes).transpose(0, 2, 1),
                    half, dep, typ == mj.mjtGeom.mjGEOM_BOX)
    if not floor:
        raise ValueError("Missing floor")


def packages(model, q):
    """World boxes attached to the chassis, lifts and upper arms."""
    tr, rotation, turn = pose(q)
    n = len(q)
    origin = np.zeros((n, 3))
    zero = np.zeros(n)
    def solid(name, box, mount=origin, joint=zero):
        lo, hi = np.array(box[:3]), np.array(box[3:])
        half, mid = (hi-lo)/2, (lo+hi)/2
        base = np.linalg.norm(mount, axis=1).max()
        lever = np.linalg.norm(np.abs(mid)+half)
        travel = np.abs(np.diff(mount[:, 2]))
        sweep = turn + np.abs(np.diff(joint))
        dep = (base*turn**2 + 2*turn*travel + lever*sweep**2)/8
        r = rotation @ Rotation.from_euler("z", joint).as_matrix()
        center = tr + (rotation @ mount[..., None])[..., 0] + r @ mid
        return Solid(name, center, r.transpose(0, 2, 1), half, dep)
    for name, box in motion.LAPTOP.items():
        yield name, solid(name, box)
    for tag, sign in (("a", 1), ("b", -1)):
        lift = 1000*q[:, model.joint(tag+"lift").qposadr[0]]
        yaw = q[:, model.joint(tag+"shoulder").qposadr[0]]
        slide = np.column_stack((zero, zero, lift))
        pivot = slide + [40., 235.*sign, 0.]
        for key, b in guard.GUARDS.items():
            yield "guards", solid(tag+key, motion.mirrored(b, sign))
        free = dict(slot=guard.SLOT, beam=[-43, 178, 80, -12, 198, 100],
                    foot=[-28, 186, 62, -12, 207, 100], **motion.SHOULDER)
        for key, b in free.items():
            yield "shoulder", solid(tag+key, motion.mirrored(b, sign), slide)
        for key, b in motion.ELBOW.items():
            box = np.asarray(b, dtype=float)
            box[[2, 5]] = -box[[5, 2]]
            yield "under_"+key, solid(tag+key, box, pivot, yaw)
        # Nominal rectangular motor envelope before guard and connector relief.
        yield "motor_body", solid(tag+"bare", [171.5, -28.5, -150, 228.5, 28.5, -74], pivot, yaw)


def sat(a, b, intervals):
    """Refine only ambiguous rows with OBB face and edge cross-product axes."""
    def axes(idx):
        x, y = a.axes[idx], b.axes[idx]
        cross = np.cross(x[:, :, None, :], y[:, None, :, :]).reshape((-1, 9, 3))
        norm = np.linalg.norm(cross, axis=-1, keepdims=True)
        cross = np.divide(cross, norm, out=np.zeros_like(cross), where=norm > 1.e-10)
        return np.concatenate((x, y, cross), axis=1)
    def projected(axis, idx):
        diff = a.center[idx]-b.center[idx]
        offset = (axis @ diff[..., None])[..., 0]
        size = (np.abs(axis @ a.axes[idx].transpose(0, 2, 1)) @ a.half
                + np.abs(axis @ b.axes[idx].transpose(0, 2, 1)) @ b.half)
        signed = np.concatenate((offset-size, -offset-size), axis=1)
        missing = (axis*axis).sum(axis=-1) < .5
        signed[np.concatenate((missing, missing), axis=1)] = -np.inf
        return signed
    i, j = intervals, intervals+1
    ax, bx = axes(i), axes(j)
    exact0, exact1 = projected(ax, i), projected(bx, j)
    along0 = np.minimum(exact0, projected(ax, j)).max(axis=1)
    along1 = np.minimum(exact1, projected(bx, i)).max(axis=1)
    span = np.maximum(along0, along1)-a.pad[i]-b.pad[i]
    samples = np.stack((exact0.max(axis=1), exact1.max(axis=1)), axis=1)
    return span, samples


def analyze(mj, model, q, name, credit):
    other = list(room(mj, model, q))
    data = {}
    for group, stock in packages(model, q):
        row = data.setdefault(group, dict(row=name, credited=credit, category=group,
                                         min_mm=np.inf, worst="", interval=-1,
                                         sampled_hit_mm=0., pair="", frame=-1))
        bottom = stock.bounds[:, 2]
        floor = np.minimum(bottom[1:], bottom[:-1])-stock.pad
        def note(values, obstacle):
            i = int(values.argmin())
            if values[i] < row["min_mm"]:
                row.update(min_mm=float(values[i]), worst=stock.name+"/"+obstacle, interval=i)
        note(floor, "floor")
        if bottom.min() < row["sampled_hit_mm"]:
            row.update(sampled_hit_mm=float(bottom.min()), pair=stock.name+"/floor",
                       frame=int(bottom.argmin()))
        for body in other:
            bound = fit.synchronized(stock.bounds, body.bounds, (stock.pad+body.pad)[:, None])
            if bound.min() > max(0., row["min_mm"]):
                continue
            ambiguous = np.flatnonzero(bound <= 0)
            if len(ambiguous):
                span, samples = sat(stock, body, ambiguous)
                bound[ambiguous] = np.maximum(bound[ambiguous], span)
                if body.exact and samples.min() < row["sampled_hit_mm"]:
                    u, v = np.unravel_index(samples.argmin(), samples.shape)
                    row.update(sampled_hit_mm=float(samples[u, v]), pair=stock.name+"/"+body.name,
                               frame=int(ambiguous[u]+v))
            note(bound, body.name)
    for row in data.values():
        for k in ("min_mm", "sampled_hit_mm"):
            row[k] = round(row[k], 3)
    return list(data.values())


def replay():
    import mujoco as mj
    from robot import home_view
    if mj.__version__ != "3.3.7":
        raise ValueError("Use original runtime")
    with Path(__file__).with_name("harness_evidence.csv").open() as f:
        unique = {r["row"]: r for r in csv.DictReader(f) if not r["same_as"]}
    records, assets, ranges = [], {}, {}
    for name, key, q, case, xml, credit in fit.controls():
        if name not in unique:
            continue
        ref = unique.pop(name)
        if (ref["tape_sha256"] != key or ref["trajectory_sha256"] != fit.digest(xml.encode()+q.tobytes())
                or int(ref["credited"]) != int(credit)):
            raise ValueError("Changed trajectory")
        if xml not in assets:
            c = dict(case, mode="A", camera_mount="right")
            _, m, _, source = home_view.initial(c, home_view.environment(c))
            if fit.digest(source.encode()) != xml:
                raise ValueError("Changed model")
            assets[xml] = m
        m = assets[xml]
        for side in "ab":
            for key in ("lift", "shoulder", "elbow", "yaw", "pitch", "roll"):
                col = q[:, m.joint(side+key).qposadr[0]]
                previous = ranges.setdefault(side+key, [np.inf, -np.inf])
                ranges[side+key] = [min(previous[0], float(col.min())), max(previous[1], float(col.max()))]
        records.extend(analyze(mj, m, q, name, credit))
    if unique:
        raise ValueError("Missing trajectories")
    return records, ranges


if __name__ == "__main__":
    records, ranges = replay()
    for name, span in ranges.items():
        print(name, span, file=sys.stderr)
    for key in sorted({r["category"] for r in records}):
        group = [r for r in records if r["category"] == key]
        hit = [r for r in group if r["pair"]]
        flagged = [r for r in group if r["min_mm"] <= 0]
        print(key, len(flagged), sum(r["credited"] for r in flagged), len(hit),
              sum(r["credited"] for r in hit), min(group, key=lambda r: r["min_mm"]), file=sys.stderr)
    writer = csv.DictWriter(sys.stdout, fieldnames=list(records[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(records)
