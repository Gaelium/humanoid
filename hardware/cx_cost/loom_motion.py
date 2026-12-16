"""cxloom03. Passive assessment against historical arms and alternative drive envelopes.

Frame-to-frame support bounds use the same linear joint interpolation as cxloom01.
The only sampled joint values are from the two authenticated local tape sets.
"""
import csv
from pathlib import Path
import sys

import numpy as np

from . import harness_fit as fit, loom_guard as guard

# Proposed motor axis lies in the upper link frame 200 mm from the shoulder.
# Vertical motor height includes 2 mm guard at both ends. Separate cover spans
# a nominal two-stage reduction with output on the 365 mm elbow axis.
ELBOW = dict(motor=[169.5, -30.5, 72, 230.5, 30.5, 152],
             belt=[166, -34, 18, 399, 34, 72])
SHOULDER = dict(shoulder_motor=[-33.5, 204.5, -152, 27.5, 265.5, -72],
                shoulder_belt=[-35, 196, -72, 74, 303, -18])
DECK = dict(deck=[-261, -180, 83, 231, 180, 223],
            tie=[-85, -263, 195, -45, 263, 215],
            tire_box=[75, 130, 0, 245, 300, 170])
LAPTOP = {k: guard.COMPUTERS[k] for k in ("portrait", "compact_flat")}


def mirrored(box, sign):
    value = np.asarray(box, dtype=float)
    return value if sign > 0 else fit.mirror(value)


def matrix(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.stack((np.stack((c, s), -1), np.stack((-s, c), -1)), -2)


def prism(box, theta, origin, dep):
    """Local cuboid in a translating, yawing frame. Lengths and error in mm."""
    box = np.asarray(box)
    local, half = (box[3:]+box[:3])/2, (box[3:]-box[:3])/2
    rotation = matrix(theta)
    xy = np.einsum("i,tij->tj", local[:2], rotation) + origin[:, :2]
    height = origin[:, 2] + local[2]
    center = np.column_stack((xy, height))
    radius = np.linalg.norm(np.abs(local[:2]) + half[:2])
    pad = dep + radius*np.diff(theta)**2/8
    width = np.abs(rotation).transpose(0, 2, 1) @ half[:2]
    extent = np.column_stack((width, np.broadcast_to(half[2], len(theta))))
    boxes = np.column_stack((center-extent, center+extent))
    return center, rotation, half, pad, boxes


def prism_bounds(a, b):
    """SAT for yaw boxes at samples. Sufficient separator during each interval.

    On [i,i+1] freeze each candidate axis at endpoint i. Also take the
    reversed end of each interval. Project both endpoint poses on the same
    axis before bounding material point curvature. All heights are affine.
    """
    ca, ra, ha, pa, _ = a
    cb, rb, hb, pb, _ = b
    diff = ca-cb
    z = diff[:, 2]
    zmargin = np.abs(z) - ha[2]-hb[2]
    between = np.maximum(np.minimum(z[:-1], z[1:]), -np.maximum(z[:-1], z[1:])) - ha[2]-hb[2]
    axes = np.concatenate((ra, rb), axis=1)
    def project(axis, section):
        center = (axis @ diff[section, :2, None])[..., 0]
        radius = (np.abs(axis @ ra[section].transpose(0, 2, 1)) @ ha[:2]
                  + np.abs(axis @ rb[section].transpose(0, 2, 1)) @ hb[:2])
        return np.concatenate((center-radius, -center-radius), axis=1)
    exact = project(axes, slice(None))
    next_pose = project(axes[:-1], slice(1, None))
    prior_pose = project(axes[1:], slice(None, -1))
    span = np.maximum(np.minimum(exact[:-1], next_pose).max(axis=1),
                      np.minimum(exact[1:], prior_pose).max(axis=1)) - pa - pb
    return np.maximum(exact.max(axis=1), zmargin), np.maximum(between, span)


def summarize(values):
    i = np.argmin(values)
    return round(float(values[i]), 3), int(i)


def analyze(mj, model, q, identity):
    names, arms, pad, extra = fit.geometry(mj, model, q)
    n = len(q)
    zero = np.zeros(n)
    chassis = np.zeros((n, 3))
    none = np.zeros(n-1)
    fixed = {k: prism(b, zero, chassis, none) for k, b in LAPTOP.items()}
    stow, drives, tips, poses = {}, {}, {}, {}
    for tag, side in (("a", 1), ("b", -1)):
        z = 1000*q[:, model.joint(tag+"lift").qposadr[0]]
        yaw = q[:, model.joint(tag+"shoulder").qposadr[0]]
        elbow = q[:, model.joint(tag+"elbow").qposadr[0]]
        poses[tag] = z, yaw, elbow
        for key, box in {**guard.GUARDS, **DECK}.items():
            if side > 0 or key not in ("deck", "tie"):
                fixed[tag+"_"+key] = prism(mirrored(box, side), zero, chassis, none)
        slide = np.column_stack((zero, zero, z))
        support = {**SHOULDER, "slot": guard.SLOT, "beam": [-43, 178, 80, -12, 198, 100],
                   "foot": [-28, 186, 62, -12, 207, 100]}
        for key, box in support.items():
            stow[tag+"_"+key] = prism(mirrored(box, side), zero, slide, none)
        shoulder = slide + [40., side*235., 0.]
        for key, shape in ELBOW.items():
            for top, polarity in (("under", -1), ("over", 1)):
                box = np.array(shape, dtype=float)
                if polarity < 0:
                    box[[2, 5]] = -box[[5, 2]]
                drives[f"{tag}_{top}_{key}"] = prism(box, yaw, shoulder, none)
        # Existing forearm yaw housing in the archived compiled model.
        # Read the actual offset and size. Its yaw is shoulder plus elbow.
        pivot = shoulder + np.column_stack((365*np.cos(yaw), 365*np.sin(yaw), zero))
        housing = model.geom(tag+"yawcase")
        if (model.body(tag+"fore").id != housing.bodyid[0] or
                not np.allclose(housing.quat, [1, 0, 0, 0])):
            raise ValueError("Unexpected yaw housing")
        local = 1000*np.r_[housing.pos-housing.size, housing.pos+housing.size]
        tips[tag+"_yawcase"] = prism(local, yaw+elbow, pivot, 365*np.diff(yaw)**2/8)

    results = {}
    def note(category, feature, obstacle, bound, exact=None):
        value, index = summarize(bound)
        sample, frame = summarize(exact) if exact is not None else (None, None)
        old = results.get(category)
        if old is None or value < old["min_mm"]:
            results[category] = dict(min_mm=value, feature=feature, other=obstacle,
                                     interval=index, sampled_mm=None, sampled_pair="", frame=None)
        line = results[category]
        if old and old["sampled_mm"] is not None:
            for k in ("sampled_mm", "sampled_pair", "frame"):
                line[k] = old[k]
        if exact is not None and (line["sampled_mm"] is None or sample < line["sampled_mm"]):
            line.update(sampled_mm=sample, sampled_pair=f"{feature}/{obstacle}", frame=frame)

    # All arm geoms, including the real supports of both grippers, versus
    # each fixed or translating guard. Exempt only the attachment interfaces.
    for key, item in {**fixed, **stow}.items():
        feature = key[2:] if key[:2] in ("a_", "b_") else key
        if feature in DECK:
            continue
        span = fit.synchronized(arms, item[-1][:, None, :], pad) - extra
        if feature == "foot":
            span[:, names.index(key[0]+"block")] = np.inf
        if feature in SHOULDER:
            for part in ("block", "upper"):
                span[:, names.index(key[0]+part)] = np.inf
        worst = span.min(axis=0)
        j = int(np.argmin(worst))
        note(feature, key, names[j], span[:, j])

    # Retained arm shapes against new elbow packages. Boxes provide conservative
    # broad-phase counts. No crossing is asserted from an overlap alone.
    for key, item in drives.items():
        tag, top, part = key.split("_")
        span = fit.synchronized(arms, item[-1][:, None, :], pad + item[3][:, None, None])
        span[:, names.index(tag+"upper")] = np.inf
        if part == "belt":
            span[:, names.index(tag+"riser")] = np.inf
        j = int(np.argmin(span.min(axis=0)))
        note(top+"_arms", key, names[j], span[:, j])
        # Separate exact yaw-box witnesses establish some actual intersections
        # of the design envelopes, independent of AABB screening.
        for other, candidate in {**fixed, **stow, **tips, **drives}.items():
            if other in drives:
                if other[0] == tag or f"_{top}_" not in other or other < key:
                    continue
                category = top+"_twin"
            elif other in LAPTOP:
                category = top+"_"+other
            elif other in tips:
                category = top+"_yawcase"
            elif other in stow and other[2:] in SHOULDER:
                category = top+"_shoulder"
            else:
                category = top+"_chassis"
            sample, bound = prism_bounds(item, candidate)
            note(category, key, other, bound, sample)
    return [dict(row=identity, feature_set=group, **line) for group, line in results.items()]


def replay():
    import mujoco as mj
    from robot import home_view
    if mj.__version__ != "3.3.7":
        raise ValueError("Use the original runtime")
    original = Path(__file__).with_name("harness_evidence.csv")
    with original.open() as f:
        unique = {r["row"]: r for r in csv.DictReader(f) if not r["same_as"]}
    records, assets = [], {}
    for name, tape, q, case, xml_key, credit in fit.controls():
        if name not in unique:
            continue
        item = unique.pop(name)
        if (item["tape_sha256"] != tape or item["trajectory_sha256"] != fit.digest(xml_key.encode()+q.tobytes())
                or int(item["credited"]) != int(credit)):
            raise ValueError("Changed trajectory")
        if xml_key not in assets:
            c = dict(case, mode="A", camera_mount="right")
            _, m, _, xml = home_view.initial(c, home_view.environment(c))
            if fit.digest(xml.encode()) != xml_key:
                raise ValueError("Changed model")
            assets[xml_key] = m
        records.extend(dict(credited=credit, **r) for r in analyze(mj, assets[xml_key], q, name))
    if unique:
        raise ValueError("Missing trajectories")
    return records


if __name__ == "__main__":
    records = replay()
    writer = csv.DictWriter(sys.stdout, fieldnames=list(records[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(records)
    for key in sorted({r["feature_set"] for r in records}):
        group = [r for r in records if r["feature_set"] == key]
        hit = [r for r in group if r["sampled_mm"] is not None and r["sampled_mm"] <= 0]
        flagged = [r for r in group if r["min_mm"] <= 0]
        best = min(group, key=lambda r: r["min_mm"])
        print(key, len(flagged), sum(r["credited"] for r in flagged), len(hit), sum(r["credited"] for r in hit),
              best["min_mm"], best["row"], best["feature"], best["other"], file=sys.stderr)
