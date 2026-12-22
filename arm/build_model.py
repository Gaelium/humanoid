"""Writes the one-arm MuJoCo models from bimanual-fold. Run once; only the two XML files are committed.

    python -m arm.build_model /home/cap/Desktop/robotics/claude/bimanual-fold

parallel48  the left arm of models/rig-cloth/rig.xml (printed 48 mm jaw, a slide), base moved to the origin.
stock       models/am-arm200-left (hinged jaw), compiled by their own tools from URDF and meshes. Every mesh
            becomes its bounding box, as there; the meshes (40 MB) stay behind.

Left and right are the same arm with other names (their decision 002), so the names lose the prefix and
one file serves both. Origin: on the table under the pan axis, z up, the arm reaches along -y at q = 0.
Contacts between links of the arm are excluded as in their rig, whose boxes overlap at rest.
"""
import itertools
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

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


def finish(root, base, note, name):
    root.set("model", name)
    for tag in ("visual", "keyframe", "size", "statistic", "asset", "default"):
        for e in root.findall(tag):
            root.remove(e)
    excludes(root, base)
    ET.indent(root, " ")
    text = f"<!-- {note} -->\n" + ET.tostring(root, encoding="unicode") + "\n"
    (HERE / f"{name}.xml").write_text(text)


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
    finish(root, base, "Written by arm/build_model.py from bimanual-fold 485dcd9 models/am-arm200-left. Do not edit.", "stock")
    m = mujoco.MjModel.from_xml_path(str(HERE / "stock.xml"))
    print("stock", m.nq, m.nu)


if __name__ == "__main__":
    bf = Path(sys.argv[1]).resolve()
    parallel48(bf)
    stock(bf)
