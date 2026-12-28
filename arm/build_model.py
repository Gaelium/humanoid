"""Writes the one-arm MuJoCo models from bimanual-fold. Run once; only the two XML files are committed.

    python -m arm.build_model ../../bimanual-fold          (it lies beside the folder work/ that holds the worktrees)

parallel48  the left arm of models/rig-cloth/rig.xml (printed 48 mm jaw, a slide), base moved to the origin.
stock       models/am-arm200-left (hinged jaw), compiled by their own tools from URDF and meshes. Every mesh
            becomes its bounding box, as there, but the two fingers, which are convex hulls of their CAD: the boxes
            put the moving tip up to 2.4 mm too low when nearly closed. The meshes (40 MB) stay behind.
stock_jaw.json   joint 7 against opening and tip height, from the same two CAD files. Not measured.

Left and right are the same arm with other names (their decision 002), so the names lose the prefix and
one file serves both. Origin: on the table under the pan axis, z up, the arm reaches along -y at q = 0.
Contacts between links of the arm are excluded as in their rig, whose boxes overlap at rest.
"""
import itertools
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent / "models"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw_joint", "wrist_roll", "gripper")


def strip(root):
    for e in root.iter():
        for k, v in list(e.attrib.items()):
            if v.startswith("left_"):
                e.set(k, v[5:])
            if k == "rgba":
                e.set(k, ".80 .80 .82 1")


def excludes(root, base):
    old = root.find("contact")
    if old is not None:
        root.remove(old)
    names = [b.get("name") for b in base.iter("body")]
    c = ET.SubElement(root, "contact")
    ET.SubElement(c, "exclude", body1="world", body2=names[0])
    for a, b in itertools.combinations(names, 2):
        ET.SubElement(c, "exclude", body1=a, body2=b)


def finish(root, base, note, name, hulls=None):
    root.set("model", name)
    for tag in ("visual", "keyframe", "size", "statistic", "asset", "default"):
        for e in root.findall(tag):
            root.remove(e)
    if hulls:
        asset = ET.SubElement(root, "asset")
        for body, p in hulls.items():               # the finger is the second box of either jaw
            ET.SubElement(asset, "mesh", name=body, vertex=" ".join(f"{v:.7g}" for v in p.ravel()))
            geom = [b for b in base.iter("body") if b.get("name") == body][0].findall("geom")[1]
            geom.attrib = dict(name=body, type="mesh", mesh=body)
    excludes(root, base)
    ET.indent(root, " ")
    text = f"<!-- {note} -->\n" + ET.tostring(root, encoding="unicode") + "\n"
    (HERE / f"{name}.xml").write_text(text)


def triangles(bf, part):
    """Corners of a binary STL, m, in the frame of its body."""
    b = (bf / f"models/am-arm200-left/assets/left_{part}.STL").read_bytes()
    n = int(np.frombuffer(b[80:84], "<u4")[0])
    return np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].astype(float)


# Fixed_Jaw frame: z towards the fingertips, x from the fixed to the moving finger. Edge and normal of the fixed grip face,
# the moving face's normal in its own frame, and where to look for its tip edge (arm/results/p4_hinge.json).
EDGE, NORMAL, MOVING, TIP = np.array([-.00996, .10344]), np.array([.99634802, -.08538517]), np.array([.67, -.742, 0.]), np.array([.02042, .10765])
BACK = .021                                         # m behind the tip where the opening is also taken


def outer(T, at, cut):
    """Corners of the part of a mesh with z > cut, z taken from ``at``, with the corners of the section itself."""
    out = [T[at[..., 2] > cut]]
    for i, j in ((0, 1), (1, 2), (2, 0)):
        a, b = at[:, i, 2] - cut, at[:, j, 2] - cut
        k = a * b < 0.
        s = (a[k] / (a[k] - b[k]))[:, None]
        out.append(T[k, i] + s * (T[k, j] - T[k, i]))
    return np.unique(np.concatenate(out).round(5), axis=0)


def fingers(bf, m):
    """-> ({body: hull corners}, rows of the opening table)."""
    import mujoco as mj
    from scipy.spatial import ConvexHull
    d = mj.MjData(m)
    fixed, moving, adr = m.body("Fixed_Jaw").id, m.body("Moving_Jaw").id, m.joint("gripper").qposadr[0]

    def pose(q):
        d.qpos[:] = 0.
        d.qpos[adr] = q
        mj.mj_kinematics(m, d)
        F = d.xmat[fixed].reshape(3, 3)
        return F.T @ d.xmat[moving].reshape(3, 3), F.T @ (d.xpos[moving] - d.xpos[fixed])
    F, V = triangles(bf, "Fixed_Jaw"), triangles(bf, "Moving_Jaw")
    f, v = np.unique(F.reshape(-1, 3).round(5), axis=0), np.unique(V.reshape(-1, 3).round(5), axis=0)
    R, p = pose(.749)
    at = v @ R.T + p
    tip = v[np.argmin(np.hypot(*(at[:, [0, 2]] - TIP).T))]
    f, v = outer(F, F, .0445), outer(V, V @ R.T + p, .049)
    n = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0])
    size = np.linalg.norm(n, axis=1)
    face = n[(size > 0) & (n @ MOVING > .9995 * size)].sum(0)
    face /= np.linalg.norm(face)
    rows, end = [], f[:, 2].max()
    for q in np.round(np.arange(0., 1.1101, .01), 3):
        R, p = pose(q)
        (tx, tz), (nx, nz) = (tip @ R.T + p)[[0, 2]], (R @ face)[[0, 2]]
        z = end - BACK
        rows.append(dict(joint7_rad=float(q), tip_gap_mm=1e3 * float(tx - EDGE[0]), gap_21mm_back_mm=1e3 * float(
            tx - (z - tz) * nz / nx - (EDGE[0] - (z - EDGE[1]) * NORMAL[1] / NORMAL[0])), tips_apart_ruler_mm=1e3 * float(np.hypot(tx - EDGE[0], tz - EDGE[1])),
            moving_tip_beyond_fixed_mm=1e3 * float((v @ R.T + p)[:, 2].max() - end), faces_open_deg=float(np.degrees(np.arctan2(nz, -nx) - np.arctan2(-NORMAL[1], NORMAL[0])))))
    hull = lambda x: x[ConvexHull(x).vertices]
    return dict(Fixed_Jaw=hull(f), Moving_Jaw=hull(v)), [{k: round(x, 3) for k, x in r.items()} for r in rows]


def parallel48(bf):
    root = ET.parse(bf / "models/rig-cloth/rig.xml").getroot()
    world = root.find("worldbody")
    base = [b for b in world.findall("body") if b.get("name") == "left_Base"][0]
    for e in list(world):
        if e is not base:
            world.remove(e)
    base.set("pos", "0 0 0")
    base.set("quat", "1 0 0 0")
    act = root.find("actuator")
    for a in list(act):
        if a.get("name").startswith("right_"):
            act.remove(a)
    strip(root)
    finish(root, base, "Written by arm/build_model.py from bimanual-fold 485dcd9 models/rig-cloth/rig.xml. Do not edit.", "parallel48")


def stock(bf):
    sys.dont_write_bytecode = True                  # their checkout is read-only for us
    sys.path.insert(0, str(bf))
    from tools.actuator_study import actuated_spec
    from tools.arm_model import profile_path, read_assets, urdf_path
    import mujoco
    config = json.loads(profile_path("left").read_text())["actuatorConfig"]
    spec = actuated_spec(urdf_path("left").read_text(), read_assets("left"), config, "left_")
    built = spec.compile()
    root = ET.fromstring(spec.to_xml())
    world = root.find("worldbody")
    # to_xml writes the camera, which the compiler fuses into Fixed_Jaw, without its offset. Take what was compiled.
    text = lambda x: " ".join(f"{v:.9g}" for v in x)
    for g, e in enumerate(root.iter("geom")):
        e.set("pos", text(built.geom_pos[g]))
        e.set("quat", text(built.geom_quat[g]))
    for e in world.iter("body"):
        b = built.body(e.get("name")).id
        i = e.find("inertial")
        i.attrib = dict(pos=text(built.body_ipos[b]), quat=text(built.body_iquat[b]), mass=text([built.body_mass[b]]),
                        diaginertia=text(built.body_inertia[b]))
    # The URDF importer fuses the root link into the world: give the base its body back.
    base = ET.Element("body", name="Base")
    for e in list(world):
        world.remove(e)
        base.append(e)
    world.append(base)
    strip(root)
    root.find("compiler").attrib.pop("meshdir", None)
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    hulls, rows = fingers(bf, m)
    finish(root, base, "Written by arm/build_model.py from bimanual-fold 485dcd9 models/am-arm200-left. Do not edit.", "stock", hulls)
    (HERE / "stock_jaw.json").write_text("{\"note\": \"Stock hinge jaw, computed from CAD by arm/build_model.py, not measured. Gaps along the closing axis.\",\n \"rows\": [\n"
                                         + ",\n".join("  " + json.dumps(r) for r in rows) + "\n]}\n")
    m = mujoco.MjModel.from_xml_path(str(HERE / "stock.xml"))
    print("stock", m.nq, m.nu, {k: len(v) for k, v in hulls.items()})


if __name__ == "__main__":
    bf = Path(sys.argv[1]).resolve()
    if "stock" not in sys.argv:
        parallel48(bf)
    stock(bf)
