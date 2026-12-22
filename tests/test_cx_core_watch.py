"""Suspension exceptions require evidence and never apply to a running worker."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from cx import core_watch, cool


class Watch(TestCase):
    def test_stopped_tree(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)
            for i in (12, 13):
                task = p/str(i)/"task"/str(i)
                task.mkdir(parents=True)
                (task/"status").write_text("State:\tT (stopped)\n")
                (task/"children").write_text("13 " if i == 12 else "")
            self.assertTrue(core_watch.stopped(12, p))
            (task/"status").write_text("State:\tS (sleeping)\n")
            self.assertFalse(core_watch.stopped(12, p))
            self.assertFalse(core_watch.stopped(14, p))

    def test_lane_checks(self):
        d = dict(core_guard=65, core_worker=50, throttle_guard=0, throttle_worker=0)
        core_watch.Lanes.check(d)
        for key, value in (("core_guard", 94), ("core_worker", 0), ("throttle_guard", -1),
                           ("throttle_worker", 1)):
            with self.assertRaises(RuntimeError):
                core_watch.Lanes.check({**d, key: value})

    def test_only_one_sample_when_suspended(self):
        c = cool.Control(0.)
        self.assertEqual(c.update(.01, 94, suspended_spike=True), "abort")
        for temp, qualified in ((94, False), (97, True)):
            c = cool.Control(0.)
            self.assertEqual(c.update(.01, 80), "rest")
            self.assertEqual(c.update(.06, temp, suspended_spike=qualified), "abort")
        c = cool.Control(0.)
        self.assertEqual(c.update(.01, 78), "rest")
        self.assertEqual(c.update(.06, 95, suspended_spike=True), "rest")
        self.assertEqual(c.update(.11, 94, suspended_spike=True), "abort")

    def test_hold_then_stable(self):
        c = cool.Control(0.)
        self.assertEqual(c.update(.1, 80), "rest")
        self.assertEqual(c.update(.15, 96, suspended_spike=True), "rest")
        for t, temp in ((.2, 61), (11, 64), (12, 66), (12.1, 64), (14, 64)):
            self.assertEqual(c.update(t, temp), "rest")
        self.assertEqual(c.update(14.2, 62), "run")
        self.assertFalse(c.recheck)
        self.assertEqual(c.update(34., 80), "rest")
        self.assertEqual(c.update(34.05, 94, suspended_spike=True), "abort")


class PolicyReads(TestCase):
    def test_values_are_never_cached(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            paths = [root/f"cpu{i}/cpufreq/scaling_max_freq" for i in range(32)]
            for i,path in enumerate(paths):
                path.parent.mkdir(parents=True)
                path.write_text("4500000\n" if i < 16 else "4100000\n")
            check = core_watch.capped_policies(root)
            for i in (0,1,15,16,31):
                p = paths[i]
                prior = p.read_bytes()
                p.write_text("4500001\n")
                with self.assertRaises(RuntimeError):
                    check()
                p.unlink()
                with self.assertRaises(FileNotFoundError):
                    check()
                p.write_text("4500000\n0")
                with self.assertRaises(ValueError):
                    check()
                p.write_bytes(prior)
                check()
