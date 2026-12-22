import unittest
from types import SimpleNamespace

from cx import gpu_usage as usage


def sample(pid, t, sm):
    return SimpleNamespace(pid=pid,timeStamp=t*1000000,smUtil=sm,memUtil=11)


class WorkerUtilization(unittest.TestCase):
    def test_desktop_and_repeated_samples_do_not_count(self):
        data = [sample(9,1,80),sample(42,1,2),sample(42,2,0),sample(42,3,27),
                sample(9,4,33),sample(42,2,0)]
        result = usage.process_samples(data,42,1000000)
        self.assertEqual(result,[[2000000,0,11],[3000000,27,11]])
        values = usage.stats(result,1,6)
        self.assertEqual(values["mean_reported_sm_pct"],13.5)
        self.assertEqual(values["peak_sm_pct"],27)
        self.assertEqual(values["max_gap_s"],3.)
        self.assertEqual(usage.stats(result,2.5,4)["samples"],1)

    def test_absent_is_unmeasured(self):
        report = usage.stats([],1,8)
        self.assertIsNone(report["mean_reported_sm_pct"])
        self.assertIsNone(report["peak_sm_pct"])
        self.assertEqual(report["samples"],0)
        self.assertEqual(report["max_gap_s"],7.)
        with self.assertRaises(RuntimeError):
            usage.process_samples([sample(42,2,101)],42,0)
        with self.assertRaises(RuntimeError):
            usage.stats([[1200000,9,0],[1100000,7,0]],1,8)

    def test_minute_evidence_is_worker_only(self):
        data = [sample(42,5,9),sample(42,60,0),sample(99,68,92),sample(42,120,11)]
        rows = usage.process_samples(data,42,0)
        report = usage.coverage(rows,0,185)
        self.assertEqual(report["missing_minutes"],[2])
        self.assertEqual(report["missing_last_five"],[1])
