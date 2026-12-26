"""The copied arm code and models: hashes, named edits, kinematics against recorded ones."""
import hashlib
import importlib
import json
import unittest

import mujoco as mj
import numpy as np

from arm.kin import HERE, JOINTS, MODELS, ArmKinematics, pointing

ROOT = HERE.parent
SOURCES = json.loads((HERE / "sources.json").read_text())


class Copies(unittest.TestCase):
    def test_hashes_and_edits(self):
        for s in SOURCES["copied"] + SOURCES["generated"]:
            self.assertEqual(hashlib.sha256((ROOT / s["file"]).read_bytes()).hexdigest(), s["sha256"], s["file"])
        for s in SOURCES["copied"]:
            self.assertEqual(s["sha256"] == s["source_sha256"], not s["edits"], s["file"])
            if s["file"].startswith("arm/bridge/") and s["file"].removeprefix("arm/bridge/") not in ("server.py", "drivers/__init__.py", "drivers/base.py", "drivers/feetech.py", "drivers/mock.py"):
                self.assertFalse(s["edits"], "only these five differ from robot-sim")

    def test_every_copy_is_listed(self):
        listed = {s["file"] for s in SOURCES["copied"] + SOURCES["generated"]}
        for folder in ("bf", "bridge"):
            for f in (HERE / folder).rglob("*"):
                if f.is_file() and "__pycache__" not in f.parts:
                    self.assertIn(f.relative_to(ROOT).as_posix(), listed)

    def test_imports_without_hardware_packages(self):
        for n in ("arm", "capture", "collision", "frames", "grasp", "grid", "ik", "safety", "servo_log"):
            importlib.import_module("arm.bf." + n)
        importlib.import_module("arm.bridge.__main__")


class Kinematics(unittest.TestCase):
    def test_recorded_solutions(self):
        """126 solutions recorded under MuJoCo 3.7.0 land where they did, in both models under 3.3.7."""
        d = json.loads((MODELS / "recorded_kinematics.json").read_text())
        self.assertEqual(len(d["solved"]), 126)
        for jaw in ("parallel48", "stock"):
            m = mj.MjModel.from_xml_path(str(MODELS / f"{jaw}.xml"))
            v, at, hand = mj.MjData(m), [m.joint(n).qposadr[0] for n in JOINTS], m.body("Fixed_Jaw").id
            worst = 0.
            for s in d["solved"]:
                a = d["arms"][s["arm"]]
                c, z = np.cos(a["base_yaw"]), np.sin(a["base_yaw"])
                v.qpos[at] = s["q"]
                mj.mj_kinematics(m, v)
                p = v.xpos[hand] + v.xmat[hand].reshape(3, 3) @ a["tcp"]
                p = np.array([[c, -z, 0.], [z, c, 0.], [0., 0., 1.]]) @ p + a["base_pos"]
                worst = max(worst, abs(np.linalg.norm(p - s["p"]) - s["pos_err"]))
            self.assertLess(worst, 1e-6, jaw)

    def test_axes_and_nudge(self):
        k = ArmKinematics("parallel48")
        R = pointing(-np.pi / 2, np.radians(60.), np.pi)
        q, ok, margin = k.ik(np.array([0., -.30, .05]), R, np.zeros(6))
        self.assertTrue(ok and margin > 0.)
        p, F = k.fk(q)
        np.testing.assert_allclose(p, [0., -.30, .05], atol=1e-4)
        np.testing.assert_allclose(F, R, atol=1e-3)
        g, ok = k.nudge(q, [0., 0., .001])
        self.assertTrue(ok)
        np.testing.assert_allclose(k.fk(g)[0] - p, [0., 0., .001], atol=1e-4)

    def test_jaw_maps_close_as_the_joint_rises(self):
        for jaw in ("parallel48", "stock"):
            m = ArmKinematics(jaw).jaw
            self.assertTrue(np.all(np.diff(m.joint) > 0.) and np.all(np.diff(m.opening) < 0.), jaw)
            for g in (.005, .020, .040):
                self.assertAlmostEqual(m.to_open(m.to_joint(g)), g, places=6)


if __name__ == "__main__":
    unittest.main()
