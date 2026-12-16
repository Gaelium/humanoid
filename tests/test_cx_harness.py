"""Passive clearance, procurement and rejection witnesses. No trajectory rollout."""
import csv
from decimal import Decimal as D
import unittest

import mujoco as mj
import numpy as np

from hardware.cx_cost import harness, harness_fit as fit, harness_proxy as proxy


class RouteTest(unittest.TestCase):
    def test_footprint_and_lutze_bend(self):
        frame = harness.structure()
        self.assertTrue(all(min(dist.values()) > 0 for dist in frame["external_box_gaps_mm"].values()))
        self.assertLessEqual(frame["required_chain_mm"], frame["installed_chain_mm"])
        self.assertLessEqual(frame["installed_chain_mm"], frame["paid_chain_mm"])
        self.assertGreater(frame["lutze_min_centerline_radius_mm"], frame["lutze_10OD_mm"])
        self.assertLess(frame["lutze_min_centerline_radius_mm"], frame["lutze_12OD_mm"])
        self.assertGreater(frame["signal_min_centerline_radius_mm"], 2.9*25.4)
        self.assertLess(frame["one_row_with_clearance_mm"], 50)
        for outer in (False, True):
            envelope = fit.envelopes(np.linspace(170., 1300., 49), outer)
            reserved = envelope["channel"]
            for key in ("moving_leg", "fixed_leg", "loop", "cross"):
                self.assertTrue(np.all(reserved[:, :3] <= envelope[key][:, :3]))
                self.assertTrue(np.all(reserved[:, 3:] >= envelope[key][:, 3:]))
                np.testing.assert_array_equal(fit.mirror(fit.mirror(envelope[key])), envelope[key])
        with self.assertRaises(ValueError):
            fit.envelopes(np.array([0., 1600.]), True)

    def test_cable_purchase_preserves_all_circuits(self):
        report = harness.report()
        self.assertEqual(sum(harness.FIXED_FT.values()), 43)
        self.assertIsNone(report["complete_robot_usd"])
        self.assertEqual(report["reduced_stock"]["extra_nc"]["bought"], 2)
        self.assertEqual(report["reduced_stock"]["extra_nc"]["usd"], D("8.75"))
        self.assertEqual(report["carrier_price_proxy"], 22)
        for path in report["paths"].values():
            order, lengths = path["order"], path["lengths"]
            purchased = order["tkd"]["required"] + order.get("short", {}).get("required", 0)
            self.assertEqual(purchased, 43+lengths["flex_075_ft"])
            self.assertEqual(order["tkd"]["bought"], 100)
            self.assertGreaterEqual(order["shield"]["bought"], lengths["fixed_stp_ft"])
            self.assertGreaterEqual(order["supply"]["bought"], lengths["fixed_power_ft"])
            self.assertGreaterEqual(304.8*lengths["flex_25_ft"], 2*lengths["distal_mm"])
            self.assertEqual(path["removed"], D("261.36"))
            for case in ("economical", "expected"):
                self.assertEqual(path[case]["dry"]["total"] - path[case]["with_owner_hand_finishing"],
                                 D("92.88"))
        self.assertEqual(report["paths"]["outboard"]["order"]["short"]["bought"], 2)
        self.assertEqual(report["paths"]["inboard"]["order"]["shield"]["bought"], 25)
        self.assertEqual(report["paths"]["fixed_driver_tray"]["order"]["shield"]["bought"], 50)

    def test_segment_through_box_parallel_corner_and_degenerate(self):
        d, h = proxy.segment_distance, np.ones(3)
        self.assertEqual(d([-3, 0, 0], [3, 0, 0], h), 0.)
        self.assertEqual(d([1, 1, -3], [1, 1, 3], h), 0.)
        self.assertEqual(d([2, 0, -3], [2, 0, 3], h), 1.)
        self.assertAlmostEqual(d([0, 4, 0], [4, 0, 0], h), np.sqrt(2))
        self.assertAlmostEqual(d([2, 2, 2], [2, 2, 2], h), np.sqrt(3))
        self.assertAlmostEqual(d([2, 2, 2], [4, 4, 3], h), np.sqrt(3))
        with self.assertRaises(ValueError):
            d([1, 2, 3], [0, 0, 0], [0, -1, 0])

    def test_published_tapes_account_for_aliases(self):
        root = fit.ROOT
        with (root/"hardware/cx_cost/harness_evidence.csv").open() as f:
            rows = list(csv.DictReader(f))
        with (root/"cxsense/cxview02.csv").open() as f:
            sources = {f'cxview02/{r["task"]}/{r["cell"]}/{r["mode"]}': r
                       for r in csv.DictReader(f) if int(r["executed"])}
        with (root/"cxsense/cxplate01.csv").open() as f:
            sources.update({f'cxplate01/{r["method"]}/{r["profile"]}': r for r in csv.DictReader(f)})
        self.assertEqual(len(rows), 37)
        self.assertEqual(set(sources), {r["row"] for r in rows})
        paths = {r["row"]: r for r in rows if not r["same_as"]}
        self.assertEqual(len(paths), 26)
        self.assertEqual(len({r["trajectory_sha256"] for r in paths.values()}), 26)
        self.assertEqual(sum(int(r["credited"]) for r in paths.values()), 18)
        self.assertEqual(sum(int(r["frames"])-1 for r in paths.values()), 11871)
        for r in rows:
            source = sources[r["row"]]
            self.assertEqual(r["tape_sha256"], source["tape_sha256"])
            self.assertEqual(r["credited"], source["credited"])
            self.assertEqual(r["trajectory_sha256"], paths[r["same_as"] or r["row"]]["trajectory_sha256"])
            self.assertEqual((int(r["i_unresolved"]), int(r["o_unresolved"])), (0, 0))

    def test_same_independent_truth_for_both_native_archives(self):
        from hardware.cx_cost import harness_witness as witness
        truth = [(label, distance, max(distance, -23.)) for label, distance, _, _ in witness.trials()]
        root = fit.ROOT/"hardware/cx_cost"
        for filename, version, count in (("cxloom02.csv", "3.3.7", 4),
                                         ("cxloom02modern.csv", "4.1.0", 0)):
            with (root/filename).open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual({r["mujoco"] for r in rows}, {version})
            self.assertEqual([(r["path"], float(r["travel_mm"]), float(r["guard_mm"]))
                              for r in rows], truth)
            self.assertEqual(sum(int(r["wrong_sign"]) for r in rows), count)
            self.assertEqual(sum(int(r["missed"]) for r in rows), count)
            for r in rows:
                sign = float(r["native_mm"]) > 0
                self.assertEqual(int(r["wrong_sign"]), sign != (float(r["analytic_mm"]) > 0))
                self.assertEqual(int(r["missed"]), int(r["contacts"]) == 0 and float(r["analytic_mm"]) < 0)
                self.assertEqual(float(r["analytic_mm"]), float(r["guard_mm"]))
                if r["phase"] != "axis_inside":
                    self.assertEqual(float(r["guard_mm"]), float(r["native_mm"]))

    def test_relative_hull_keeps_the_common_lift_translation(self):
        a = np.array([[0., 0., 0., 10., 10., 10.], [0., 0., 30., 10., 10., 40.]])
        b = a + [0., 0., 28., 0., 0., 28.]
        self.assertLess(fit.margins(fit.hull(a), fit.hull(b))[0], 0)
        np.testing.assert_allclose(fit.synchronized(a, b, 0.), [18.])
        # A point rotating from -45 to +45 degrees bows past the chord.
        self.assertGreater(fit.departure(1., np.pi/2, 0.), 1. - np.sqrt(.5))
        self.assertEqual(fit.departure(1., 0., 5.), 0.)


class ProxyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from robot import home_view
        case = dict(task="plate", cell="room", mode="A", seed=610420, camera_mount="right")
        _, cls.model, cls.reset, cls.xml = home_view.initial(case, home_view.environment(case))
        cls.augmented = proxy.augment(cls.xml, tray=True)
        cls.copy = mj.MjModel.from_xml_string(cls.augmented)

    def test_collision_only_copy_and_no_duplicate(self):
        self.assertEqual(self.copy.ngeom, self.model.ngeom + 7)
        self.assertEqual(len(list(proxy.boxes())), 6)
        for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat", "jnt_range", "qpos0"):
            np.testing.assert_allclose(getattr(self.model, field), getattr(self.copy, field),
                                       rtol=0, atol=1.e-12)
        with self.assertRaisesRegex(ValueError, "already present"):
            proxy.augment(self.augmented)
        with self.assertRaisesRegex(ValueError, "original model"):
            proxy.passive(self.copy, np.tile(self.reset.qpos, (2, 1)))

    def test_two_kinematic_counterexamples_reject_in_the_proxy(self):
        witnesses = fit.witnesses(1000*float(self.model.geom("afore").pos[2]))
        self.assertGreater(witnesses["tray"]["padded_mast_margin_mm"], 5)
        for kind, obstacle, limb in (("loop", "cxloom_b_channel", "afore"),
                                      ("tray", "cxloom_tray", "aupper")):
            witness = witnesses[kind]
            d = mj.MjData(self.copy)
            d.qpos[:] = self.reset.qpos
            d.joint("alift").qpos[0] = witness["lift_a_mm"]/1000
            d.joint("ashoulder").qpos[0] = witness["shoulder_a_rad"]
            if kind == "loop":
                d.joint("aelbow").qpos[0] = witness["elbow_a_rad"]
                d.joint("blift").qpos[0] = witness["lift_b_mm"]/1000
            for tag in "ab":
                d.joint(tag+"weight").qpos[0] = 1.44 - d.joint(tag+"lift").qpos[0]
            before = d.qpos.copy()
            mj.mj_forward(self.copy, d)
            # The loop crosses the middle of a long capsule. On 3.3.7
            # mj_geomDistance can instead return a gap to the far end sphere.
            # Demand analytic rejection even if no native pair was emitted.
            clearance = proxy.capsule_clearance(self.copy, d, limb, obstacle)
            self.assertAlmostEqual(clearance, -float(self.copy.geom(limb).size[0]), places=9)
            self.assertTrue(any(self.copy.geom(obstacle).id in c.geom for c in d.contact), kind)
            if kind == "tray":
                pair = {self.copy.geom(limb).id, self.copy.geom(obstacle).id}
                self.assertTrue(any(set(c.geom) == pair for c in d.contact))
            np.testing.assert_array_equal(before, d.qpos)
            record = proxy.passive(self.model, np.stack((before, before)))
            key = "channel" if kind == "loop" else "tray"
            self.assertGreater(record["inner_fixed"][key]["unresolved"], 0)

    def test_full_lift_does_not_diverge_for_fixed_stow(self):
        q = np.tile(self.reset.qpos, (2, 1))
        for tag in "ab":
            q[:, self.model.joint(tag+"lift").qposadr[0]] = [.17, 1.30]
        raw = proxy.passive(self.model, q)
        arm = raw["inner_fixed"]["arm"]
        self.assertGreater(arm["coarse_unresolved"], 0)
        self.assertEqual(arm["unresolved"], 0)
        self.assertAlmostEqual(arm["min_mm"], 18.)
        with self.assertRaises(ValueError):
            proxy.passive(self.model, q[:1])
        q[1, 0] = np.nan
        with self.assertRaises(ValueError):
            proxy.passive(self.model, q)


if __name__ == "__main__":
    unittest.main()
