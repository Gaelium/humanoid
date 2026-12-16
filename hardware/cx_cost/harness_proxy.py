"""Optional planning-only MJCF obstacles for cxloom01.

Pass the returned string to a fresh planning model before contact tables
are built. Keep the source XML and the execution control unmodified.
"""
from xml.etree import ElementTree as ET

import numpy as np

from . import harness_fit as fit

PREFIX = "cxloom_"


def boxes(*, tray=False):
    """Yield name, parent body, and body-local axis-aligned box in millimetres."""
    # The outside moving end shortens the arm bracket. The channel reserves
    # both carrier sides through the stroke, including the hidden crosspiece.
    seat = 735.
    shape = fit.envelopes(np.array([seat]), outer_fixed=False)
    if tray:
        yield PREFIX + "tray", "base", shape["tray"][0]
    for tag, sign in (("a", 1), ("b", -1)):
        for feature in ("channel", "arm", "foot"):
            occupied = shape[feature][0].copy()
            if feature == "arm":
                # Do not count the part inside the protected space twice.
                occupied[0] = shape["channel"][0, 3]
            fixed = feature == "channel"
            if not fixed:
                occupied -= np.tile([40., 235., seat], 2)
            if sign < 0:
                occupied = fit.mirror(occupied)
            yield PREFIX + tag + "_" + feature, "base" if fixed else tag+"carriage", occupied


def augment(xml, *, tray=False):
    """One outboard planning copy. Retain contact response and zero added mass."""
    root = ET.fromstring(xml)
    if any(g.get("name", "").startswith(PREFIX) for g in root.iter("geom")):
        raise ValueError("Carrier proxy already present")
    base = root.find("./worldbody/body[@name='base']")
    if base is None:
        raise ValueError("Missing chassis")
    parents = {"base": base}
    for tag, y in (("a", .235), ("b", -.235)):
        name = tag+"carriage"
        carriage = base.find(f"body[@name='{name}']")
        if (carriage is None or
                any(k in carriage.attrib for k in ("euler", "quat", "zaxis", "xyaxes", "axisangle")) or
                not np.allclose(np.fromstring(carriage.get("pos", ""), sep=" "),
                                [.04, y, 0], rtol=0, atol=1.e-9)):
            raise ValueError("Expected unrotated outboard carriage")
        lift = carriage.find(f"joint[@name='{tag}lift']")
        if (lift is None or lift.get("type") != "slide" or
                not np.array_equal(np.fromstring(lift.get("axis", ""), sep=" "), [0, 0, 1])):
            raise ValueError("Expected a vertical lift")
        parents[name] = carriage

    def vec(x):
        return " ".join(f"{v/1000:.9f}" for v in x)

    for name, parent, box in boxes(tray=tray):
        lo, hi = box[:3], box[3:]
        ET.SubElement(parents[parent], "geom", name=name, type="box", mass="0",
                      contype="1", conaffinity="1", group="2", rgba=".15 .29 .31 1",
                      pos=vec((lo+hi)/2), size=vec((hi-lo)/2))
    return ET.tostring(root, encoding="unicode")


def passive(model, positions):
    """Return the registered interval screen on a clean outboard execution model.

    Input comprises consecutive joint position rows. It must retain the full
    time grid. This function cannot infer unrecorded excursions or check timing.
    """
    import mujoco as mj
    q = np.asarray(positions, dtype=float)
    if q.ndim != 2 or q.shape[1] != model.nq or len(q) < 2 or not np.isfinite(q).all():
        raise ValueError("Expected finite frames x nq")
    if any(model.geom(i).name.startswith(PREFIX) for i in range(model.ngeom)):
        raise ValueError("Use the original model without the proxy")
    for tag, y in (("a", .235), ("b", -.235)):
        if not np.allclose(model.body(tag+"carriage").pos, [.04, y, 0], rtol=0, atol=1.e-9):
            raise ValueError("Expected outboard geometry")
    return fit.score(mj, model, q)


def segment_distance(a, b, half):
    """Minimum distance between a closed segment and a centered solid box.

    Partition the segment wherever a coordinate crosses a box face plane.
    On each piece distance squared is a convex quadratic on the coordinates
    outside their slabs. Test its minimum as well as the partition points.
    """
    a, b, half = (np.asarray(v, dtype=float) for v in (a, b, half))
    if (any(v.shape != (3,) or not np.isfinite(v).all() for v in (a, b, half))
            or np.any(half < 0)):
        raise ValueError("Invalid solid or segment")
    delta = b - a
    times = {0., 1.}
    for first, step, size in zip(a, delta, half):
        if step:
            for bound in (-size, size):
                t = (bound-first)/step
                if 0 < t < 1:
                    times.add(t)
    cuts = sorted(times)
    for lo, hi in zip(cuts, cuts[1:]):
        sample = a + ((lo+hi)/2)*delta
        active = np.abs(sample) > half
        v = delta[active]
        scale = v @ v
        if scale:
            origin = (a - np.clip(sample, -half, half))[active]
            t = -(v @ origin)/scale
            if lo < t < hi:
                times.add(t)
    x = a + np.array(sorted(times))[:, None]*delta
    return float(np.linalg.norm(x - np.clip(x, -half, half), axis=1).min())


def capsule_clearance(model, data, capsule, box):
    """Segment-to-solid distance less radius, metres, after geometry update.

    A nonpositive value rejects a sample. If the axis enters the solid the
    result saturates at minus the radius. It is not a penetration depth.
    """
    import mujoco as mj
    c, b = model.geom(capsule).id, model.geom(box).id
    if (model.geom_type[c] != mj.mjtGeom.mjGEOM_CAPSULE or
            model.geom_type[b] != mj.mjtGeom.mjGEOM_BOX):
        raise ValueError("Expected a capsule and a box")
    frame = data.geom_xmat[b].reshape(3, 3).T
    midpoint = frame @ (data.geom_xpos[c] - data.geom_xpos[b])
    axis = frame @ data.geom_xmat[c].reshape(3, 3)[:, 2]
    r, half = model.geom_size[c, :2]
    return segment_distance(midpoint-half*axis, midpoint+half*axis, model.geom_size[b]) - r
