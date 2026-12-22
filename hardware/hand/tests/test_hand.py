"""The CAD, the MuJoCo hand and the parts list say the same thing. python -m unittest hardware.hand.tests.test_hand

The CAD kernel is not installed in the simulator's Python. The manifest stands in for it: it is measured from the
solids and carries the hash of params.py's values and of cad.py. Set HAND_CAD_PYTHON to a Python with CadQuery to
rebuild every solid and compare as well (about 40 s).
"""
import copy
import csv
import hashlib
import os
from pathlib import Path
import subprocess
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from hardware.hand import grip, mjcf, params as P

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]


def drift(data, mm=.5, share=.005):
    """Where the compiled bench hand leaves the solids. Names of the differences."""
    found = []
    if data["params_sha256"] != P.sha():
        found.append("params")
    for hand, cad in data["hands"].items():
        body, act, tie = mjcf.bench("a", hand, [0., 0., 0.], [1., 0., 0., 0.], 0.)
        m = mj.MjModel.from_xml_string(f'<mujoco><worldbody>{body}</worldbody><actuator>{"".join(act)}</actuator><equality>{tie}</equality></mujoco>')
        v = mj.MjData(m)
        mj.mj_forward(m, v)
        base = v.xpos[m.body("awrist").id]
        for name, x in cad["measured"].items():
            if name in ("sleeve_front", "servo", "frame"):
                continue
            g = m.geom("al" + name).id
            half = m.geom_size[g].copy()
            if m.geom_type[g] == mj.mjtGeom.mjGEOM_CYLINDER:
                half = np.array([half[0], half[0], half[1]])
            mid = v.geom_xpos[g] - base
            box = np.stack([mid - half, mid + half], 1).ravel() * 1e3
            if name == "nose":                          # the half cylinder behind the flat end is inside the strip
                box[0] = P.FLAT_END
            if np.abs(box - x).max() > mm:
                found.append(f"{hand} {name}: model {box.round(2)} against CAD {x}")
        g = m.geom("acarrier").id
        front = 1e3 * (v.geom_xpos[g] - base + m.geom_size[g])
        if np.abs(front - np.array(cad["measured"]["frame"])[[1, 3, 5]]).max() > mm or cad["measured"]["sleeve_front"] > front[0]:
            found.append(f"{hand} frame")
        for key, name in (("fixed", "awrist"), ("l", "alfinger"), ("r", "arfinger"), ("ltip", "altip"), ("rtip", "artip")):
            b, i = cad["bodies"][key], m.body(name).id
            if abs(m.body_mass[i] * 1e3 - b["g"]) > share * b["g"] or np.abs(m.body_ipos[i] * 1e3 - b["mm"]).max() > .05:
                found.append(f"{hand} mass of {key}")
            if not np.allclose(np.sort(np.linalg.eigvalsh(b["g_mm2"])) * 1e-9, np.sort(m.body_inertia[i]), rtol=.01):
                found.append(f"{hand} inertia of {key}")
    return found


class Hand(unittest.TestCase):
    def test_model_matches_cad(self):
        self.assertEqual(drift(mjcf.manifest()), [])

    def test_cad_source_unchanged(self):
        """An edit of cad.py without a new export fails here."""
        source = b"".join((ROOT / f).read_bytes() for f in ("hardware/hand/cad.py", "robot/tooth.py"))
        self.assertEqual(mjcf.manifest()["source_sha256"], hashlib.sha256(source).hexdigest())

    def test_drift_is_caught(self):
        """The check above must fail when either side moves alone."""
        cad = copy.deepcopy(mjcf.manifest())
        cad["hands"]["slim"]["measured"]["pad"][3] += .8
        self.assertTrue(any("slim pad" in d for d in drift(cad)))
        cad = copy.deepcopy(mjcf.manifest())
        cad["hands"]["broad"]["bodies"]["l"]["g"] *= 1.02
        self.assertIn("broad mass of l", drift(cad))
        cad = mjcf.manifest()
        with mock.patch.object(P, "TOE_WIDTH", 60.):    # the model follows params.py at once, the solids do not
            self.assertTrue(any("strip" in d for d in drift(cad)))
        with mock.patch.dict(P.SHARED, TOE_WIDTH=60.):
            self.assertIn("params", drift(cad))
            mjcf.manifest.cache_clear()
            self.assertRaises(ValueError, mjcf.manifest)
        mjcf.manifest.cache_clear()

    def test_agreed_numbers(self):
        self.assertEqual((P.TOE_WIDTH, P.R_PITCH, P.K_TIP, P.GIVE), (64., 10., 1.4, 3.))
        for name, h in P.HANDS.items():
            self.assertEqual(h.opening, 105.)
            self.assertLess(P.turn(h), 330.)
            cad = mjcf.manifest()["hands"][name]
            self.assertEqual(cad["overlaps"], [])
            self.assertEqual(cad["measured"]["strip"][5] - cad["measured"]["strip"][4], 64.)
        self.assertEqual(P.problems(), [])
        k = P.BLADES * P.E_PETG * P.BLADE_B * P.BLADE_T**3 / P.blade()**3
        self.assertAlmostEqual(k, 1.4, 6)

    def test_robot_edit(self):
        """The hand fits the G7 robot, keeps the names the planner reads, and leaves the default model alone."""
        from fable import g7, hardware, world
        from robot import home_domain as domain, pad_shape
        case = dict(next(c for c in g7.requests({"cup"}, {"same"}, [0])), mode="M")
        c = world.settings(case, domain.conditions(case))
        plan = world.stub_plan()
        _, machine, _, before, _ = hardware.build(c, plan)
        self.assertEqual(mjcf.aliases(machine), pad_shape.aliases(machine))
        known = set(hardware.VARIANTS)
        with mjcf.installed():
            self.assertEqual(hardware.build(c, plan)[3], before)
            for name, width in (("hand_pair", 64.), ("hand_broad", 104.), ("hand_pair_rigid", 64.)):
                m = hardware.build(dict(c, variant=name), plan)[1]
                self.assertAlmostEqual(2e3 * m.geom("alpad").size[2], width)
                self.assertAlmostEqual(2e3 * m.geom("apalm").size[1], 160.)
                self.assertEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, "algive") >= 0, name != "hand_pair_rigid")
                for tag in "ab":
                    hand = "slim" if tag == "a" and "pair" in name else "broad"
                    want = sum(b["g"] for b in mjcf.manifest()["hands"][hand]["bodies"].values())
                    names = [tag + s for s in ("wrist", "lfinger", "rfinger")] + [n for n in (tag + "sled", tag + "ltip", tag + "rtip")
                             if mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, n) >= 0]
                    self.assertAlmostEqual(1e3 * sum(float(m.body(n).mass[0]) for n in names) - want, 310., delta=1.)
                self.assertEqual({m.geom(k).name[2:] for k in mjcf.aliases(m)}, {"strip", "nose"})
        self.assertEqual(set(hardware.VARIANTS), known)

    def test_friction_rule(self):
        """Factor 1 writes nothing. Another factor changes the toe contacts only."""
        self.assertEqual(mjcf.pairs(["alstrip"], ["wall0"], .63, 1.), [])
        node = ET.fromstring(mjcf.pairs(["alstrip"], ["wall0"], .63, 1.5)[0])
        self.assertAlmostEqual(float(node.get("friction").split()[0]), .945)
        for factor, want in ((1., .441), (1.5, .6615)):
            b = grip.Bench(dict(object="mug", hand="slim", spring="off", mu=.7, factor=factor), 0)
            for a, x in zip("xyz", .07 * b.start["a"][1][:, 0]):
                b.v.joint("a" + a).qpos[0] = x
            for s in "lr":
                b.v.joint("a" + s).qpos[0] = .5 * .077 - .0003
            mj.mj_forward(b.m, b.v)
            seen = {"toe": set(), "heel": set()}
            for i in range(b.v.ncon):
                names = {b.m.geom(int(g)).name for g in b.v.contact.geom[i]}
                kind = "toe" if names & {"alstrip", "arstrip"} else "heel" if names & {"alpad", "arpad"} else None
                if kind:
                    seen[kind].add(round(float(b.v.contact.friction[i, 0]), 6))
            self.assertEqual(seen, {"toe": {want}, "heel": {.441}})

    def test_spring(self):
        """Statics only: 1.4 N/mm, and stops at 3 mm."""
        body, act, tie = mjcf.bench("a", "slim", [0., 0., 0.], [1., 0., 0., 0.], 0.)
        m = mj.MjModel.from_xml_string(f'<mujoco><worldbody>{body}</worldbody></mujoco>')
        j = m.joint("algive")
        self.assertAlmostEqual(float(j.stiffness[0]), 1400.)
        np.testing.assert_allclose(j.range, [-.003, .0003])

    def test_bench_holds_a_spoon(self):
        """One short physics run, about 3 s."""
        r = grip.one(dict(object="spoon", hand="slim", seeds=[0]))["runs"][0]
        self.assertTrue(r["delivered"], r["event_s"])
        self.assertEqual((r["source"], r["condition"]["mu_scale"]), ("sim", .7))
        self.assertLess(r["metrics"]["slips_below_N"], r["metrics"]["force_N"])

    def test_notices(self):
        notice = (HERE / "NOTICE").read_text()
        for text in ("42b4e72ffc3777820dc9d307787ade6a4e7b5bab", "CERN-OHL-P-2.0", "Modified, 22 December 2026", "Copyright (c) 2025 Robonine"):
            self.assertIn(text, notice)
        self.assertIn("CERN Open Hardware Licence Version 2 - Permissive", (HERE / "LICENSE.CERN-OHL-P-2.0.txt").read_text())

    def test_parts_list(self):
        rows = list(csv.DictReader((HERE / "parts.csv").read_text().splitlines()))
        for r in rows:
            self.assertIn(r["basis"], ("listed", "supplier list", "search result", "not priced"), r)
            self.assertEqual(bool(r["pack_usd"]), r["basis"] != "not priced", r)
            if r["pack_usd"]:
                self.assertTrue(r["source"].startswith("https://") and r["checked"], r)
        for hand in P.HANDS:
            parts = mjcf.manifest()["hands"][hand]["parts"].values()
            for material, name in (("petg", "PETG"), ("tpu", "TPU 95A")):
                need = sum(p["count"] * p["print_g"] for p in parts if p["material"] == material)
                have = sum(1000. * float(r["per_hand"]) for r in rows if r["component"].startswith(name))
                self.assertLess(need, have, (hand, material))

    @unittest.skipUnless(os.environ.get("HAND_CAD_PYTHON"), "set HAND_CAD_PYTHON to rebuild the solids")
    def test_rebuild(self):
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PYTHONPATH="")
        out = subprocess.run([os.environ["HAND_CAD_PYTHON"], "-B", "-m", "hardware.hand.export", "--check"], cwd=ROOT, env=env,
                             capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])


if __name__ == "__main__":
    unittest.main()
