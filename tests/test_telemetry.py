import unittest

from robot.telemetry import limits,summary,boundary_status
from robot.ledger import environment,replay_command


class Telemetry(unittest.TestCase):
    def test_reserve_and_thermal_boundary(self):
        self.assertEqual(limits(81,2280,1000),"ready")
        self.assertEqual(limits(82,3000),"cool")
        self.assertEqual(limits(80,2279,1000),"memory")
        self.assertEqual(limits(85,5000),"temperature")
        self.assertEqual(limits(52,5000,software=True),"pace")
        self.assertEqual(limits(70,5000,software=True),"cool")
        self.assertEqual(limits(52,5000,hardware=True),"cool")

    def test_brief_limit_before_next_check(self):
        cool=dict(free=4096,temp=61,hardware=False,software=False)
        self.assertEqual(boundary_status([dict(cool,temp=75,software=True),cool]),"cool")
        self.assertEqual(boundary_status([dict(cool,temp=85),cool]),"temperature")
        self.assertEqual(boundary_status([dict(cool,free=920),cool]),"memory")
        self.assertEqual(boundary_status([dict(cool,software=True),cool]),"pace")

    def test_perf_counters(self):
        a = dict(free=4000,used=4100,process=1100,temp=66,util=22,memory=12,watts=23,clock=1560,throttled=0)
        results = summary([a,dict(a,util=84,process=1200,temp=68,throttled=1)])
        self.assertEqual(results['peak_process_mib'],1200)
        self.assertEqual(results['mean_gpu_pct'],53)
        self.assertEqual(results['thermal_samples'],1)
        with self.assertRaises(ValueError):
            summary([])

    def test_no_silent_runtime_substitution(self):
        self.assertEqual(replay_command("sample",False),"python -m robot.run replay sample")
        self.assertEqual(replay_command("sample",True),"bash scripts/gpu-run.sh replay sample")
        with self.assertRaises(ValueError):
            environment({"runtime":"fallback"})
