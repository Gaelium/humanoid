"""Samples the arm kinematics of XLeRobot's MuJoCo file, to check bodies.arms.Serial5 against.

    python -I bodies/xle_reference.py /path/to/xlerobot.xml > bodies/data/xle_reference.json

Standalone on purpose: the file is a download, so this runs with -I and imports nothing from the project. Meshes are
dropped, only joints and body frames are read. Output frame: their chassis frame, raised by .035 m to the floor.
Joint order and signs are the ones of data/bodies.json (pan, shoulder, elbow, wrist pitch), pitches positive down.
"""
import hashlib
import json
import sys
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

NOTICE = ("Computed from simulation/mujoco/xlerobot.xml of https://github.com/Vector-Wangel/XLeRobot, commit "
          "7af6d56384391a04f5e9ec4978639eb59c0bf113, Apache License 2.0, see bodies/data/XLEROBOT_LICENSE. "
          "Changed: sampled as numbers; no mesh or model file is included.")
A1, ELBOW, WRIST = .24380, -.28231, .03850       # their joint zeros in our angles, from the link geometry


def main(path):
    raw = open(path, "rb").read()
    doc = ET.fromstring(raw)
    for parent in doc.iter():
        for child in list(parent):
            if child.tag == "mesh" or (child.tag == "geom" and child.get("type") == "mesh"):
                parent.remove(child)
    m = mj.MjModel.from_xml_string(ET.tostring(doc, encoding="unicode"))
    d = mj.MjData(m)
    rng = np.random.default_rng(0)
    rows = []
    for k in range(40):
        side = "R" if k % 2 else "L"
        names = [f"{n}_{side}" for n in ("Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll")]
        theirs = [float(rng.uniform(*m.joint(n).range)) for n in names[:4]]
        d.qpos[:] = 0.
        for n, q in zip(names, theirs):
            d.joint(n).qpos[0] = q
        mj.mj_forward(m, d)
        base = d.body("chassis")
        R = base.xmat.reshape(3, 3)
        local = lambda j: R.T @ (d.xanchor[m.joint(j).id] - base.xpos) + (0., 0., .035)
        pan, pitch, elbow, wrist = theirs
        rows.append(dict(ours=[-pan, A1 - pitch, ELBOW + elbow, WRIST + wrist], shoulder=local(names[1]).round(6).tolist(),
                         elbow=local(names[2]).round(6).tolist(), wrist=local(names[3]).round(6).tolist(),
                         roll=local(names[4]).round(6).tolist(),
                         axis=(R.T @ d.xaxis[m.joint(names[4]).id]).round(6).tolist()))
    print(json.dumps(dict(notice=NOTICE, sha256=hashlib.sha256(raw).hexdigest(), rows=rows)).replace('{"ours"', '\n{"ours"'))


if __name__ == "__main__":
    main(sys.argv[1])
