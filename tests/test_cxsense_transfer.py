"""Transfer integrity fixtures. No imports of the independent controller or dynamics."""
import json
from types import SimpleNamespace as NS
import unittest

import numpy as np

from cxsense import study, transfer
from cxsense import transfer_checks as checks


class InputTests(unittest.TestCase):
    def test_registration(self):
        jobs = transfer.jobs()
        self.assertEqual(len(jobs), 24)
        self.assertEqual(set(jobs.values()), {
            (layout, offset, method) for layout in ("table", "bench", "counter", "bar")
            for offset in (-90, -45) for method in ("S", "B", "U")})

    def test_planner_boundary(self):
        case = dict(task="mug", camera_mount="right", seed=12345, mode="A", layout="bar")
        brief = dict(task="mug", camera_mount="right", seed=0, mode="M", load_audit=True)
        self.assertEqual(transfer.options(NS(brief=lambda _: brief), case), brief)
        with self.assertRaisesRegex(ValueError, "planner information"):
            transfer.options(NS(brief=lambda raw: raw), case)

    def test_machine_digest_excludes_scene_but_includes_cameras_and_motors(self):
        xml = """<mujoco><worldbody><body name="base">
          <geom name="depth_unit" pos="0 1 0"/><geom name="camera_seat"/>
          <geom name="depth_unit_l" pos="0 -1 0"/><geom name="camera_seat_l"/>
          </body><body name="article" pos="1 0 0"/></worldbody>
          <actuator><motor gear="2"/></actuator></mujoco>"""
        expected = checks.robot_xml(xml)
        self.assertEqual(expected, checks.robot_xml(xml.replace('pos="1 0 0"', 'pos="1 0 1"')))
        self.assertNotEqual(expected, checks.robot_xml(xml.replace('pos="0 1 0"', 'pos="0 2 0"')))
        self.assertNotEqual(expected, checks.robot_xml(xml.replace('gear="2"', 'gear="3"')))
        with self.assertRaisesRegex(ValueError, "mount"):
            checks.robot_xml(xml.replace("depth_unit_l", "omitted"))

    def test_full_array_and_control_are_bound(self):
        sample = NS(gap=.09, effort=9., reach=.96, segments=[NS(q=np.array([1., 2.]))],
                    c=dict(task="mug", mode="A", seed=43))
        raw = checks.command(sample, {"image": "sha"})
        fields = json.loads(raw)["program"]["fields"]
        q = fields["segments"][0]["fields"]["q"]
        self.assertEqual(np.frombuffer(bytes.fromhex(q["data_hex"]), dtype=q["dtype"]).tolist(), [1., 2.])
        self.assertNotEqual(raw, checks.command(sample, {"image": "different"}))
        sample.segments[0].q[1] += 1.e-12
        self.assertNotEqual(raw, checks.command(sample, {"image": "sha"}))
        sample.feedback = "unexpected"
        with self.assertRaisesRegex(ValueError, "Feedback"):
            checks.command(sample, {})


class OutcomeTests(unittest.TestCase):
    def test_exact_delay_and_loss_prefix(self):
        seed = 2044369209
        link = np.random.default_rng([seed, 195])
        loss, delay = link.uniform(.01, .05), int(link.integers(2, 6))
        lost = sum(link.random() < loss for _ in range(1234))
        observed = checks.channel(seed, 6.17)
        self.assertEqual(observed, dict(delay_ms=delay*5, frames=1234, frames_lost=lost))

    def test_monitor_and_channel_checks(self):
        raw = "{}"
        c = checks.channel(45, .25)
        p = dict(events=[], passed=1, peak_N=2., screen_mm=.73, executed=1, duration=.25, sim_s=.28)
        m = dict(initial_sha256="state", final_sha256="final", delay_ms=c["delay_ms"],
                 frames_lost=c["frames_lost"], wrist_Nm=.5, support_audit=dict(peak_N=2.))
        loads = dict(samples=50, peak_support_excess_N=3., wrist_Nm=.5, drive=dict(steps=1000, dt_us=250))
        row = dict(p, seed=45, physical=dict(p, metrics=m, assets_sha256="model"), loads=loads,
                   robot_sha256="base", planner_robot_sha256="base", initial_sha256="state",
                   frame_assets_sha256="model", command=raw, command_sha256=study.digest(raw.encode()))
        checks.verify_action(row)
        m["delay_ms"] += 5
        with self.assertRaisesRegex(ValueError, "Delay"):
            checks.verify_action(row)
        m["delay_ms"] -= 5
        row["initial_sha256"] = "different"
        with self.assertRaisesRegex(ValueError, "scene"):
            checks.verify_action(row)

    def test_support_and_sampled_clearance_are_distinct(self):
        rec = dict(task="mug", executed=1, passed=1, events=[], screen_mm=2., peak_N=10.,
                   clearance={"all": {"mm": 0.}})
        self.assertEqual(checks.conservative(rec), 1)
        self.assertEqual(checks.conservative(dict(rec, peak_N=10.01)), 0)
        self.assertEqual(checks.conservative(dict(rec, clearance={"all": {"mm": -.01}})), 0)
        refused = dict(task="mug", passed=0, executed=0, events=["range_no_object"])
        self.assertEqual(checks.conservative(refused), 0)

    def test_regressions_preserved_and_rejected(self):
        index = {}
        for name, offset, method in transfer.jobs().values():
            credit = int(offset == -45 or method == "U")
            index.setdefault((name, offset), {})[method] = dict(
                credited=credit, conservative=credit, executed=credit, events=[], plan_cpu_s=.7)
        self.assertTrue(transfer.retain(index)["retain"])
        index["bar", -45]["U"]["credited"] = 0
        self.assertFalse(transfer.retain(index)["retain"])
        index["bar", -45]["U"]["credited"] = 1
        index["table", -90]["U"]["conservative"] = 0
        self.assertFalse(transfer.retain(index)["retain"])
        index["table", -90]["U"]["conservative"] = 1
        index["table", -90]["U"]["events"] = ["jaw_duty"]
        self.assertFalse(transfer.retain(index)["retain"])
        index["table", -90]["U"].update(events=[], plan_cpu_s=60.01)
        self.assertFalse(transfer.retain(index)["retain"])


if __name__ == "__main__":
    unittest.main()
