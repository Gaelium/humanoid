"""Checks of the safety rigs (evaluation class M, simulation only; nothing here is a physical result)."""
import json
import math
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

from fable import safety as S

ROOT = Path(__file__).resolve().parents[2]


def free_world(bodies, probe):
    xml = (f'<mujoco><option timestep="{S.DT}" gravity="0 0 0"><flag multiccd="enable"/></option><worldbody>'
           f'{probe.xml()}{bodies}</worldbody></mujoco>')
    m = mj.MjModel.from_xml_string(xml)
    return m, mj.MjData(m)


class Targets(unittest.TestCase):
    def test_design_targets_are_the_quoted_table(self):
        hand, leg, face = S.REGIONS["hand"], S.REGIONS["lower_leg"], S.REGIONS["face"]
        self.assertEqual((hand.force, hand.k, hand.mass), (140., 75e3, .6))
        self.assertEqual((leg.force, leg.k, leg.mass), (130., 60e3, 75.))
        self.assertEqual(hand.limits()["transient_N"], 280.)
        self.assertEqual(face.limits()["transient_N"], 65.)       # no transient allowance for the face
        self.assertEqual(hand.limits(S.CHILD)["quasi_static_N"], 70.)
        self.assertFalse(S.LABEL["physical_result"])
        self.assertFalse(S.LABEL["certification"])

    def test_patch_area_of_a_pressed_feature(self):
        self.assertAlmostEqual(S.area(("flat", 4e-4), .003), 4e-4)
        self.assertAlmostEqual(S.area(("cyl", .002, .05), .001), .05 * 2. * math.sqrt(.003e-3))
        self.assertAlmostEqual(S.area(("cyl", .002, .05), .01), .05 * .004)      # never wider than the feature
        self.assertAlmostEqual(S.area(("sphere", .085), .002), math.pi * (2 * .085 * .002 - .002 ** 2))

    def test_largest_passing_speed_is_bracketed(self):
        rows = [dict(speed_fraction=f, commanded_cruise=f, contact_speed_m_s=f, force_ratio=2. * f,
                     pressure_ratio=.1, sustained_ratio=.2) for f in (.2, .4, .6, .8)]
        out = S.passing_speed(rows)
        self.assertEqual(out["largest_tested_pass_fraction"], .4)
        self.assertAlmostEqual(out["estimated_limit_contact_speed_m_s"], .5)
        stuck = S.passing_speed([dict(r, sustained_ratio=1.2, force_ratio=1.2) for r in rows])
        self.assertEqual(stuck["estimated_limit_contact_speed_m_s"], 0.)
        clear = S.passing_speed([dict(r, force_ratio=.5) for r in rows])
        self.assertIsNone(clear["estimated_limit_contact_speed_m_s"])


class ProbeModel(unittest.TestCase):
    def test_inactive_contacts_report_depth_for_every_robot_primitive_and_add_no_force(self):
        shapes = dict(
            capsule=('<geom type="capsule" fromto="-.03 0 0 .03 0 0" size=".023" mass="1"/>', .023),
            box=('<geom type="box" size=".02 .01 .03" mass="1"/>', .03),
            cylinder=('<geom type="cylinder" fromto="0 -.03 0 0 .03 0" size=".002" mass="1"/>', .002),
            sphere=('<geom type="sphere" size=".085" mass="1"/>', .085))
        for name, (geom, reach) in shapes.items():
            probe = S.Probe("probe", (0., 0., 0.), (0., 0., 1.), 50e3, 0., (.05, .05), .10)
            depth = .003
            m, v = free_world(f'<body name="part" pos="0 0 {reach - depth}"><freejoint/>{geom}</body>', probe)
            probe.attach(m, 1)
            mj.mj_step1(m, v)
            probe.apply(m, v, 0)
            self.assertAlmostEqual(probe.log[0, 1], depth, delta=2e-5, msg=name)
            self.assertAlmostEqual(probe.log[0, 0], 50e3 * depth, delta=1.5, msg=name)
            self.assertEqual(int((v.contact.efc_address >= 0).sum()), 0, msg=name)   # solver adds nothing
            mj.mj_step2(m, v)
            self.assertAlmostEqual(v.qacc[2], 50e3 * depth / 1., delta=2., msg=name)  # only the plate spring

    def test_side_contact_is_not_counted(self):
        probe = S.Probe("probe", (0., 0., 0.), (0., 0., 1.), 50e3, 0., (.05, .05), .10)
        m, v = free_world('<body name="part" pos=".06 0 -.05"><freejoint/>'
                          '<geom type="sphere" size=".02" mass="1"/></body>', probe)
        probe.attach(m, 1)
        mj.mj_step1(m, v)
        probe.apply(m, v, 0)
        self.assertEqual(probe.log[0, 0], 0.)
        self.assertGreater(probe.side, 0)

    def test_two_masses_and_a_spring_give_the_energy_model_peak(self):
        # ISO/TS 15066 Annex A: F = v sqrt(mu k), mu the reduced mass.
        k, m1, m2, speed = 75e3, 5., 2., 1.
        probe = S.Probe("probe", (0., 0., 0.), (0., 0., 1.), k, m2, (.05, .05), .10, recovery=0.)
        m, v = free_world('<body name="part" pos="0 0 .0301"><joint type="slide" axis="0 0 1"/>'
                          f'<geom type="sphere" size=".03" mass="{m1}"/></body>', probe)
        v.qvel[1] = -speed
        probe.attach(m, 400)
        for i in range(400):
            mj.mj_step1(m, v)
            v.qfrc_applied[:] = 0.
            probe.apply(m, v, i)
            mj.mj_step2(m, v)
        expected = speed * math.sqrt(k * m1 * m2 / (m1 + m2))
        self.assertAlmostEqual(probe.log[:, 0].max(), expected, delta=.02 * expected)
        self.assertAlmostEqual(m1 * v.qvel[1] + m2 * v.qvel[0], -m1 * speed, delta=1e-6)   # momentum
        self.assertEqual(probe.log[-1, 0], 0.)                                               # separated


class RobotRigs(unittest.TestCase):
    def test_split_step_is_the_inherited_step(self):
        a, b = S.Rig(), S.Rig()
        for _ in range(60):
            mj.mj_step(a.m, a.v)
            mj.mj_step1(b.m, b.v)
            mj.mj_step2(b.m, b.v)
        self.assertTrue(np.array_equal(a.v.qpos, b.v.qpos))
        self.assertAlmostEqual(a.mass, 51.051, delta=.01)

    def test_clamped_base_contact_follows_the_energy_model_and_settles_at_the_wheel_torque_limit(self):
        row = S.contact_row(dict(family="base_box", region="lower_leg", clamp=True, f=.2))
        self.assertTrue(row["contact"])
        self.assertEqual(row["first_part"], "box")
        self.assertAlmostEqual(row["contact_speed_m_s"], .2 * S.BASE_MAX, delta=.01)
        model = row["contact_speed_m_s"] * math.sqrt(51.051 * 60e3)
        self.assertGreater(row["first_impact_peak_N"], model)
        self.assertLess(row["first_impact_peak_N"], 1.5 * model)
        self.assertAlmostEqual(row["sustained_N"], 2. * 4.08 / .085, delta=20.)   # two wheels at 4.08 N m
        self.assertEqual(row["limit_transient_N"], 260.)
        self.assertTrue(row["pass_pressure"])

    def test_clamped_hand_sweep_settles_at_shoulder_torque_over_radius(self):
        row = S.contact_row(dict(family="hand_sweep", region="chest", clamp=True, f=.4))
        self.assertIn(row["first_part"], ("apalm", "acarrier"))
        self.assertAlmostEqual(row["contact_speed_m_s"], .4 * 1.8 * .83, delta=.06)
        self.assertAlmostEqual(row["sustained_N"], 10.2 / .83, delta=3.)
        self.assertLess(row["peak_N"], row["limit_transient_N"])

    def test_protective_stop_uses_only_deployable_signals_and_releases_the_clamp(self):
        row = S.detect_run(dict(family="lift_up_case", region="hand", clamp=True, f=S.FABLE))
        self.assertTrue(row["signals"])
        self.assertFalse(any(z["false_alarm"] for z in row["signals"].values()))
        self.assertGreater(row["sustained_N"], 40.)              # the lift keeps pushing without a reaction
        self.assertLess(row["with_stop"]["sustained_N"], 2.)     # and lets go with one
        self.assertGreaterEqual(row["with_stop"]["reaction_latency_ms"], 1000. * S.LINK_TICKS / S.RATE)
        names = S.Sense(S.Kin.get().rig).names
        self.assertFalse(any("contact" in n or "force" in n for n in names))

    def test_static_margins_and_tip_forces(self):
        stowed = S.static_row("stowed", None)
        high = S.static_row("extended", 1.3)
        slope = S.static_row("extended", 1.3, 5., (1., 0.))
        self.assertAlmostEqual(stowed["margin_min_mm"], 104., delta=1.)
        self.assertAlmostEqual(high["margin_mm"]["front"], 136.9, delta=1.)
        self.assertAlmostEqual(high["hand_force_to_tip_N"]["forward"], 51.051 * S.G * .1369 / 1.3, delta=1.)
        self.assertLess(slope["hand_force_to_tip_N"]["forward"], high["hand_force_to_tip_N"]["forward"])

    def test_geometry_read_from_the_model(self):
        g = S.geometry()
        self.assertAlmostEqual(g["ground_clearance_chassis_mm"], 83., delta=.1)
        self.assertAlmostEqual(g["carriage_block_to_mast_gap_mm"], 6., delta=.1)
        self.assertAlmostEqual(g["counterweight_bottom_at_max_lift_mm"], 50., delta=.1)
        self.assertAlmostEqual(g["static_load_caster_N"], 220., delta=5.)


class Evidence(unittest.TestCase):
    def test_tracked_summary_is_labelled_and_sanitized(self):
        path = ROOT / "fable" / "evidence" / "fxsafety01.json"
        if not path.exists():
            self.skipTest("summary not generated yet")
        text = path.read_text()
        data = json.loads(text)
        self.assertFalse(data["physical_result"])
        self.assertFalse(data["certification"])
        self.assertTrue(data["evaluation"].startswith("M"))
        self.assertEqual(data["errors"], 0)
        for token in ("/home/", "/Users/", "/tmp/", str(ROOT)):
            self.assertNotIn(token, text)


if __name__ == "__main__":
    unittest.main()
