"""No simulation, hardware, Fable imports or ground-truth-based control."""
from hashlib import sha256
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import closure, plate, reactions
from robot.series import Regulator, Spec


def drive():
    config = Spec(plant="m1", spring="early", speed=.015, opening=.021)
    return SimpleNamespace(loop=Regulator(config, 1.5))


class RateTests(unittest.TestCase):
    def test_force_override_excludes_aperture_trim(self):
        self.assertEqual(closure.effort((None, None)), 0.)
        self.assertEqual(closure.effort((-6., -6.)), 6.)
        for pair in ((0., 0.), (-2., -3.), (None, -3.), (-3., None), (np.nan, np.nan)):
            with self.assertRaises(ValueError):
                closure.effort(pair)

    def test_speed_is_local_and_finite_in_time(self):
        r = [drive(), drive()]
        native = r[0].loop.s
        schedule = closure.Scheduled("slow9", .210, r)
        gaps = [.015]*4
        schedule.tick(0, (None,)*4, gaps, (0, 0))
        self.assertIs(native, r[0].loop.s)
        for i in range(1, 341):
            schedule.tick(i, (-6., -6., None, None), gaps, (2, 1))
            self.assertEqual(r[0].loop.s.speed, .009)
            self.assertEqual(r[0].loop.s.opening, .021)
            self.assertEqual(r[0].loop.s.touch, .0045)
            self.assertEqual(r[1].loop.s.speed, .015)
        schedule.tick(341, (-6.,)*4, gaps, (0, 0))
        self.assertIs(native, r[0].loop.s)
        self.assertEqual(r[1].loop.s.speed, .009)
        schedule.tick(342, (None,)*4, gaps, (0, 0))
        self.assertEqual(r[1].loop.s.speed, .015)

    def test_staged_delay_latch_timeout_and_reset(self):
        for gap, touch in ((.030, True), (.016, False)):
            s = closure.Profile("staged", .210)
            self.assertTrue(.017 < s.gap_limit < .018)
            for i in range(4):
                self.assertEqual(s.tick(True, gap, touch), .015)
            self.assertEqual(s.tick(True, .030, False), .0045)
            self.assertEqual(s.trigger["tick"], 4)
            for i in range(5, 340):
                self.assertEqual(s.tick(True, .030, False), .0045)
            self.assertEqual(s.tick(True, .030, False), .015)
            self.assertEqual(s.tick(False, .030, False), .015)
            self.assertIsNone(s.trigger)

    def test_native_motor_setpoint_rate_differs_from_force(self):
        def advance(command):
            loop = drive().loop
            old = loop.demand
            loop.request(command, .015, .015)
            return (loop.demand-old)*1.e6
        for strength in (1.2, 6., 9., 12., 18.):
            self.assertAlmostEqual(advance(-strength), -75.)
        self.assertAlmostEqual(advance(-1.), -22.5)
        self.assertAlmostEqual(advance(6.), 105.)


class ReactionTests(unittest.TestCase):
    def test_saved_rate_audit_rejects_misattribution(self):
        scratch = Path(__file__).resolve().parents[1]/".local"/"cxsense"
        scratch.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=scratch) as tmp:
            folder = Path(tmp)
            for name in ("signals", "tapes"):
                (folder/name).mkdir()
            def artifact(path):
                data = path.read_bytes()
                return dict(file=path.name, sha256=sha256(data).hexdigest(), size_bytes=len(data))
            trace, tape = folder/"signals"/"mock.npz", folder/"tapes"/"mock.npz"
            a = np.zeros((8000, len(reactions.COLUMNS)))
            a[400:7600, 5:7] = 6.
            a[400:7600, 17:19] = -6.
            a[:, 7:9] = .015
            a[400:7200, 7:9] = .009
            np.savez(trace, values=a, columns=reactions.COLUMNS, mass_kg=.38, dt=.00025)
            np.savez(tape, t=np.arange(40)*.05)
            q = reactions.analyze(a, .38)
            q.update(trace=artifact(trace), tape=dict(artifact(tape), frames=40), trigger={})
            row = dict(readings=q, profile="slow9", duration=2.)
            reactions.validate_local(folder, row)
            with self.assertRaisesRegex(ValueError, "Rate assignment"):
                reactions.validate_local(folder, dict(row, profile="slow6"))
            tape.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "Changed trial"):
                reactions.validate_local(folder, row)

    def test_local_observer_restores_frozen_entry_points(self):
        reader = drive()
        other = drive()
        for r in (reader, other):
            r.q = r.p = np.array([.015])
            r.a = r.c = np.array([-6.])
            r.theta, r.force = np.array([1.2]), -5.25
        guide = SimpleNamespace(audit=SimpleNamespace(tags=dict(a=reader, b=other)),
                                before=lambda: None, observe=lambda t: None)
        sensor = SimpleNamespace(gap=lambda: [.015]*4, contacts=lambda tag: 0)
        servo = SimpleNamespace(sensor=sensor, regulator=SimpleNamespace(force=(-6.,)*4))
        mon = SimpleNamespace(b=SimpleNamespace(dt=.00025, d=SimpleNamespace(rate=200.)),
                              center_recorder=lambda checks: guide, servo=servo, pad_alias=None,
                              pad={1, 2, 3, 4})
        model = SimpleNamespace(geom=lambda name: SimpleNamespace(id=reactions.PAD.index(name[:2])+1))
        v = SimpleNamespace(contact=SimpleNamespace(geom=[]), qpos=np.zeros(4),
                            qvel=np.zeros(4), ctrl=np.zeros(4))
        def original_task(*args):
            return SimpleNamespace(mon=mon, m=model, v=v, plan=SimpleNamespace(duration=.005),
                                   item=SimpleNamespace(xpos=np.zeros(3)))
        def original_run(capture, film):
            task = entry.Task(mon)
            recorder = task.mon.center_recorder({})
            for j in range(20):
                recorder.before()
                recorder.observe(.00025*j)
                if j == 0:
                    film(capture, task, 0., dict(load_N=0.), "Grip")
            self.assertEqual(capture.signals[0, 5:7].tolist(), [6., 6.])
            self.assertEqual(capture.signals[0, 7:9].tolist(), [.009, .009])
            self.assertEqual(capture.signals[0, 13:15].tolist(), [-5.25, -5.25])
            self.assertEqual(capture.signals[0, 17:19].tolist(), [-6., -6.])
            self.assertEqual(capture.signals[:, :5].sum(), 0.)
            self.assertEqual(capture.samples, 1)
            return task
        entry = SimpleNamespace(run=original_run, Task=original_task)
        with patch.object(reactions.Trace, "finish", return_value=dict(steps=20)):
            with reactions.instrument(entry, None, "mock", "slow9", .210) as measured:
                entry.run()
                self.assertEqual(measured, {"steps": 20})
        self.assertIs(entry.run, original_run)
        self.assertIs(entry.Task, original_task)

    def test_one_over_threshold_step_can_escape_all_but_one_phase(self):
        values = np.zeros((2400, len(reactions.COLUMNS)))
        values[:, 0] = 9.81
        values[4, 0] += 77.  # Earlier than 300 ms
        values[1305, 0] += 12.
        values[1250:1600, 5:7] = 6.
        values[1300:1400, 1:5] = np.arange(1., 5.)
        result = reactions.analyze(values, 1.)
        self.assertEqual(result["phase_offsets"][0]["peak_N"], 0.)
        self.assertAlmostEqual(result["phase_offsets"][5]["peak_N"], 12.)
        self.assertEqual(result["phase_offsets"][5]["over_ms"], 5.)
        self.assertEqual(result["high"]["phases_over"], 1)
        self.assertAlmostEqual(result["high"]["above10_Ns"], 2.*.00025)
        self.assertAlmostEqual(result["high"]["over_ms"], .25)
        self.assertAlmostEqual(result["all_pads_s"], 1300*.00025)
        self.assertEqual(result["pad_max_N"], 4.)
        self.assertEqual(result["closing_max_N"], 6.)

    def test_aliases_orientation_and_load_channel_do_not_mix(self):
        model = object()
        # 2 = article, 5 = support, 7 = pad, 8 = pad alias, 10 = unrelated.
        raw = np.array([[2, 5], [5, 2], [7, 2], [2, 8], [7, 5], [2, 10]])
        data = SimpleNamespace(contact=SimpleNamespace(geom=raw))
        trace = reactions.Trace("native", .210)
        trace.task = SimpleNamespace(v=data, m=model, support={5}, object={2})
        trace.signals = np.zeros((2, len(reactions.COLUMNS)))
        trace.guide = SimpleNamespace(observe=lambda t: None)
        trace.alias = {8: 7}
        trace.pad = {7: 1}
        def force(m, v, j, out):
            self.assertIs(model, m)
            self.assertIs(data, v)
            out[0] = [2., 3., 5., 7., 11., 13.][j]
        with patch.object(reactions.mj, "mj_contactForce", force):
            trace.observe(0.)
        self.assertEqual(trace.signals[0, :5].tolist(), [5., 12., 0., 0., 0.])
        self.assertEqual(trace.steps, 1)
        with self.assertRaisesRegex(ValueError, "discrepancy"):
            trace.record(trace.task, 0., dict(load_N=4.999), "Grip")

    def test_fail_closed_on_missing_commands_and_invalid_loads(self):
        values = np.zeros((2400, len(reactions.COLUMNS)))
        with self.assertRaisesRegex(ValueError, "No finite"):
            reactions.analyze(values, 1.)
        values[200, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "Malformed"):
            reactions.analyze(values, 1.)

    def test_retention_requires_both_plans_and_native_normal_load_margin(self):
        self.assertEqual(len(plate.jobs()), 8)
        rows = {(m, p): dict(credited=1, readings=dict(high=dict(peak_N=9.9), pad_max_N=10.))
                for m in plate.METHODS for p in ("native", "staged")}
        self.assertTrue(plate.retain(rows, "staged"))
        rows["S", "staged"]["readings"]["pad_max_N"] = 11.1
        self.assertFalse(plate.retain(rows, "staged"))
        rows["S", "staged"]["readings"]["pad_max_N"] = 11.
        rows["R", "staged"]["readings"]["high"]["peak_N"] = 10.01
        self.assertFalse(plate.retain(rows, "staged"))
        rows["R", "staged"]["readings"]["high"]["peak_N"] = 10.
        rows["R", "staged"]["credited"] = 0
        self.assertFalse(plate.retain(rows, "staged"))


if __name__ == "__main__":
    unittest.main()
