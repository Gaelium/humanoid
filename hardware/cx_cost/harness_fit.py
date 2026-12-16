"""cxloom01. Replay only prior joint samples for a rear cable-carrier screen.

No integration, trajectory generation, rendering, hardware I/O or output files.
Input states are local, hash-pinned cxplate01 and cxview02. Use the original 3.3.7 runtime.
"""
import csv
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
VIEW = "5d77d6970394f57cd31e1242d3b8cc674cb66d47f64279987ec65ab3b2eca999"
ROWS = "fcc5f25943aaabe87b3b8df78d850e011923e76ca80e9bde570dd86e072c00a7"
XML = "7493f230c889e0e800a2d7dc17d03a535d6119e02a1a4f63949ddeb9f27cafc2"
RADIUS, PITCH, LINKS = 100., 30.5, 31
STROKE = 1130.
MOUNT = 100.   # mm above the carriage center
FIXED = 735. + MOUNT
X = -215.
SWAY = 5.


def digest(value):
    return sha256(value).hexdigest()


def read_tape(data, info):
    path = data / "tapes" / info["file"]
    if (path.parent != data / "tapes" or path.resolve() != path or info["fps"] != 20
            or digest(path.read_bytes()) != info["sha256"]):
        raise ValueError("Different execution")
    with np.load(path, allow_pickle=False) as src:
        q, t = src["qpos"], src["t"]
        if (len(q) < 2 or len(q) != info["frames"] or not np.isfinite(q).all() or
                not np.allclose(t, np.arange(len(q))/20, rtol=0, atol=1.e-6)):
            raise ValueError("Invalid joint tape")
        return q


def views():
    data = ROOT / ".local/cxsense/cxview02"
    stream = (data / "rows.jsonl").read_bytes()
    if digest(stream) != VIEW:
        raise ValueError("Different cxview02")
    with (ROOT / "cxsense/cxview02.csv").open() as f:
        table = {(r["task"], r["cell"], r["mode"]): r for r in csv.DictReader(f)}
    for row in map(json.loads, stream.splitlines()):
        for mode, r in row["methods"].items():
            ref = table.pop((r["task"], r["cell"], mode))
            if int(ref["executed"]) != r["executed"] or int(ref["credited"]) != r["credited"]:
                raise ValueError("Different labels")
            if not r["executed"]:
                continue
            tape = r["tape"]
            if r["assets_sha256"] != r["frame_assets_sha256"] or ref["tape_sha256"] != tape["sha256"]:
                raise ValueError("Different view execution")
            case = dict(task=r["task"], cell=r["cell"], seed=r["seed"])
            yield (f'cxview02/{row["id"]}/{mode}', tape["sha256"], read_tape(data, tape),
                   case, r["assets_sha256"], r["credited"])
    if table:
        raise ValueError("Missing view records")


def controls():
    data = ROOT / ".local/cxsense/cxplate01"
    stream = (data / "rows.jsonl").read_bytes()
    if digest(stream) != ROWS:
        raise ValueError("Different cxplate01")
    with (ROOT / "cxsense/cxplate01.csv").open() as f:
        public = {r["method"] + "/" + r["profile"]: r for r in csv.DictReader(f)}
    rows = list(map(json.loads, stream.splitlines()))
    if len(public) != len(rows) or len({r["id"] for r in rows}) != 8:
        raise ValueError("Expected all eight executions")
    for row in rows:
        ref, tape = public[row["id"]], row["readings"]["tape"]
        if (tape["sha256"] != ref["tape_sha256"] or row["assets_sha256"] != XML or
                ref["assets_sha256"] != XML or int(ref["credited"]) != row["credited"]):
            raise ValueError("Different plate execution")
        case = dict(task="plate", cell="room", seed=610420)
        yield (f'cxplate01/{row["id"]}', tape["sha256"], read_tape(data, tape),
               case, XML, row["credited"])
    yield from views()


def envelopes(z, outer_fixed):
    """Each row contains [min x,y,z,max x,y,z] in mm. The elbow of this
    inverted U is enclosed by one rectangle plus the two vertical runs.
    The 5 mm dynamic allowance is a scenario, without a measured guarantee.
    """
    lo, hi = z + MOUNT, FIXED
    straight = LINKS * PITCH - np.pi * RADIUS
    if np.any(straight < np.abs(lo - hi)):
        raise ValueError("No semicircle fits")
    tangent = (straight + lo + hi)/2
    dx, dy = 61/2 + SWAY, 23/2 + SWAY
    fixed, moving = ((235., 35.) if outer_fixed else (35., 235.))

    def box(x0, y0, z0, x1, y1, z1):
        return np.stack(np.broadcast_arrays(x0, y0, z0, x1, y1, z1, np.zeros_like(z))[:6], -1)

    return {
        "fixed_leg": box(X-dx, fixed-dy, hi-SWAY, X+dx, fixed+dy, tangent+dy),
        "moving_leg": box(X-dx, moving-dy, lo-SWAY, X+dx, moving+dy, tangent+dy),
        "loop": box(X-dx, 35-dy, tangent-dy, X+dx, 235+dy, tangent+RADIUS+dy),
        "cross": box(X-10, min(moving, 188)-10, lo-20, X+10, max(moving, 188)+10, lo),
        "arm": box(X-10, 178, lo-20, -12, 198, lo),
        # Extend the inboard edge to the arm for a 16 x 12 mm overlap.
        # The foot-to-carriage seat retains a separate 16 x 12 mm overlap.
        "foot": box(-28, 186, z+62, -12, 207, lo),
        # Alternative stationary box with 4 drivers in two rows and columns.
        "tray": box(-151, -100, FIXED-142, -109, 100, FIXED+142),
        # Static reserved volume for a support/guard surrounding both runs.
        # A protected moving bracket slot and its closure remain to be designed.
        "channel": box(X-dx-5, 35-dy-5, 240, X+dx+5, 235+dy+5, 1560),
    }


def mirror(box):
    return box[..., [0, 4, 2, 3, 1, 5]] * np.array([1, -1, 1, 1, -1, 1])


def hull(box, padding=0.):
    """Enclose endpoints plus an isotropic bound on point-to-chord departure."""
    return np.concatenate((np.minimum(box[:-1, ..., :3], box[1:, ..., :3]) - padding,
                           np.maximum(box[:-1, ..., 3:], box[1:, ..., 3:]) + padding), -1)


def margins(a, b):
    """Positive means separated. Negative means unresolved box overlap only."""
    return np.maximum(a[..., :3] - b[..., 3:], b[..., :3] - a[..., 3:]).max(axis=-1)


def synchronized(arms, obstacles, pads):
    """Retain relative translation. Lower-bound each signed support gap on
    its interpolation interval, then choose the best separating axis.
    Obstacle bounds must be affine in time over each interval.
    """
    gaps = np.concatenate((arms[..., :3] - obstacles[..., 3:],
                           obstacles[..., :3] - arms[..., 3:]), -1)
    return (np.minimum(gaps[:-1], gaps[1:]) - pads).max(axis=-1)


def departure(length_mm, delta_angle, delta_mm):
    """Bound deviation of a serial-chain point under linear joint interpolation.

    Each rotated vector has second derivative norm <= |r| * sum(|dq|)^2.
    A rotating slide adds at most 2*|delta|*sum(|dq|). Scalar interpolation
    on [0,1] has error <= sup|second derivative|/8 in any unit direction.
    """
    return (length_mm*delta_angle**2 + 2*delta_mm*delta_angle)/8


def geometry(mj, m, q):
    """Conservative local geometry boxes with the chassis fixed to identity."""
    base, roots = m.body("base").id, {m.body(t+"carriage").id for t in "ab"}
    if m.joint("chassis").qposadr[0] != 0 or q.shape[1] != m.nq:
        raise ValueError("Unexpected chassis convention")
    d = mj.MjData(m)
    centers = np.empty((len(q), m.nbody, 3))
    frames = np.empty((len(q), m.nbody, 3, 3))
    for i, pos in enumerate(q):
        d.qpos[:] = pos
        d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
        mj.mj_kinematics(m, d)
        centers[i], frames[i] = d.xpos, d.xmat.reshape((-1, 3, 3))

    names, boxes, pads, guards = [], [], [], []
    for gid, body in enumerate(m.geom_bodyid):
        trail, j = [], body
        while j not in (base, 0):
            trail.append(j)
            j = m.body_parentid[j]
        if not roots.intersection(trail):
            continue
        geom = m.geom(gid)
        name = geom.name or f"geom{gid}"
        names.append(name)
        guards.append(15. if name[1:] in ("upper", "fore", "riser", "drop") else 0.)
        axes = np.empty(9)
        mj.mju_quat2Mat(axes, m.geom_quat[gid])
        center = centers[:, body] + frames[:, body] @ m.geom_pos[gid]
        rotation = frames[:, body] @ axes.reshape(3, 3)
        size, kind = m.geom_size[gid], m.geom_type[gid]
        if kind == mj.mjtGeom.mjGEOM_CAPSULE:
            half = size[0] + size[1] * np.abs(rotation[:, :, 2])
        elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
            axis = np.abs(rotation[:, :, 2])
            half = size[0] * np.sqrt(np.maximum(1.-axis**2, 0.)) + size[1]*axis
        else:
            aabb = m.geom_aabb[gid]
            center += rotation @ aabb[:3]
            half = np.abs(rotation) @ aabb[3:]
        boxes.append(1000 * np.column_stack((center - half, center + half)))
        length = np.linalg.norm(m.geom_pos[gid]) + m.geom_rbound[gid]
        angle, shift = np.zeros(len(q)-1), np.zeros(len(q)-1)
        for b in trail:
            length += np.linalg.norm(m.body_pos[b])
            for jid in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
                addr = m.jnt_qposadr[jid]
                value = q[:, addr] - m.qpos0[addr]
                if m.jnt_type[jid] == mj.mjtJoint.mjJNT_SLIDE:
                    length += np.abs(value).max()
                    shift += np.abs(np.diff(value))
                elif m.jnt_type[jid] == mj.mjtJoint.mjJNT_HINGE:
                    length += 2 * np.linalg.norm(m.jnt_pos[jid])
                    angle += np.abs(np.diff(value))
                else:
                    raise ValueError("Unsupported joint")
        pads.append(departure(1000 * length, angle, 1000 * shift))
    if not {"ablock", "bblock", "aupper", "bupper"}.issubset(names):
        raise ValueError("Missing arms")
    return names, np.stack(boxes, 1), np.stack(pads, 1)[..., None], np.array(guards)


def score(mj, m, q):
    names, boxes, pads, guards = geometry(mj, m, q)
    arms = hull(boxes, pads)
    summary = {}
    for design in ("outer_fixed", "inner_fixed"):
        records = {}
        for tag in "ab":
            z = 1000 * q[:, m.joint(tag+"lift").qposadr[0]]
            for feature, limits in envelopes(z, design == "outer_fixed").items():
                if feature == "tray" and tag == "b":
                    continue
                if tag == "b":
                    limits = mirror(limits)
                coarse = margins(arms, hull(limits)[:, None, :])
                raw = synchronized(boxes, limits[:, None, :], pads)
                if np.any(raw < coarse - 1.e-8):
                    raise ArithmeticError("Relative bound consistency")
                # The vertical foot deliberately connects to the carriage top.
                if feature == "foot":
                    raw[:, names.index(tag+"block")] = np.inf
                    coarse[:, names.index(tag+"block")] = np.inf
                guarded = raw - guards
                i, j = np.unravel_index(np.argmin(guarded), guarded.shape)
                record = dict(
                    min_mm=round(float(guarded[i, j]), 3), bare_mm=round(float(raw.min()), 3),
                    unresolved=int((guarded.min(axis=1) <= 0).sum()),
                    coarse_unresolved=int(((coarse - guards).min(axis=1) <= 0).sum()),
                    tag=tag, arm_geom=names[j], interval=int(i),
                )
                if feature in records:
                    old = records[feature]
                    unresolved = record["unresolved"] + old["unresolved"]
                    filtered = record["coarse_unresolved"] + old["coarse_unresolved"]
                    bare = min(record["bare_mm"], old["bare_mm"])
                    record = min((record, old), key=lambda r: r["min_mm"])
                    record.update(unresolved=unresolved, coarse_unresolved=filtered, bare_mm=bare)
                records[feature] = record
        summary[design] = records
    return dict(frames=len(q), geoms=len(names), max_padding_mm=round(float(pads.max()), 3),
                **summary)


def witnesses(fore_height):
    """Two angle-limited centerline counterexamples, independent of the tapes.

    They disqualify treating either added volume as always clear. Neither
    witness certifies a collision-free path to the pose on the bare robot.
    """
    shoulder = np.array([40., 235.])
    tray = np.array([-130., -5.])
    dx, dy = tray - shoulder
    angle = np.arctan2(dy, dx)
    distance = float(np.hypot(dx, dy))
    # The moving U has fixed center y = -135. Arm A reaches y = -130.
    lift_a = 1000.
    straight = LINKS*PITCH - np.pi*RADIUS
    lift_b = (2 * (lift_a + fore_height - np.sqrt(RADIUS**2 - 5**2))
              - FIXED - MOUNT - straight)
    if not (170 <= lift_b <= 1300 and distance < 365 and abs(angle) < 2.85):
        raise ValueError("Unreachable witness")
    return dict(
        tray=dict(lift_a_mm=FIXED, shoulder_a_rad=float(angle), distance_mm=distance,
                  point_mm=[float(tray[0]), float(tray[1]), FIXED],
                  padded_mast_margin_mm=78*abs(float(np.sin(angle))) +
                  26*float(np.cos(angle)) - 41),
        loop=dict(lift_a_mm=lift_a, lift_b_mm=float(lift_b),
                  shoulder_a_rad=-np.pi/2, elbow_a_rad=-np.pi/2,
                  distance_from_elbow_mm=40-X, point_mm=[X, -130, lift_a + fore_height]))


def replay():
    import mujoco as mj
    from robot import home_view
    if mj.__version__ != "3.3.7":
        raise ValueError("Use the frozen runtime")
    records, models, aliases = {}, {}, {}
    for row, key, q, case, expected, credit in controls():
        if expected not in models:
            c = dict(case, mode="A", camera_mount="right")
            _, m, _, xml = home_view.initial(c, home_view.environment(c))
            if digest(xml.encode()) != expected:
                raise ValueError(f"Model mismatch for {row}")
            models[expected] = m
        identity = digest(expected.encode() + q.tobytes())
        if identity in records:
            if records[identity]["credited"] != credit:
                raise ValueError("Conflicting labels")
            aliases[row] = dict(tape=key, same_as=records[identity]["row"])
            continue
        records[identity] = dict(tape=key, row=row, xml=expected, credited=credit,
                                 **score(mj, models[expected], q))
    spans = {}
    for design in ("inner_fixed", "outer_fixed"):
        all_runs = [record[design] for record in records.values()]
        spans[design] = {
            key: dict(min_mm=min(run[key]["min_mm"] for run in all_runs),
                      unresolved=sum(run[key]["unresolved"] for run in all_runs),
                      coarse_unresolved=sum(run[key]["coarse_unresolved"] for run in all_runs))
            for key in all_runs[0]}
    return dict(batch="cxloom01", plate_rows=ROWS, view_rows=VIEW, code=digest(Path(__file__).read_bytes()),
                executions=len(records)+len(aliases), unique=len(records),
                unique_credited=sum(r["credited"] for r in records.values()),
                unresolved_credited=sum(r["credited"] for r in records.values()
                                        if any(g["unresolved"] for g in r["inner_fixed"].values())),
                total_intervals=sum(rec["frames"]-1 for rec in records.values()),
                spans=spans, witnesses=witnesses(1000*float(models[XML].geom("afore").pos[2])),
                aliases=aliases, records=records)


if __name__ == "__main__":
    print(json.dumps(replay(), indent=2))
