"""No GPU or simulation is required to exercise stage admission."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory
import json

from cx import feed


class Feed(TestCase):
    def setUp(self):
        self.rows = [(60.,60.,48.,7000)]*220
        self.good = dict(wall_s=16.,cpu_s=2.,exact=True,n=15)

    def test_no_new_step_with_incomplete_or_hot_work(self):
        self.assertTrue(feed.check_history(self.rows,self.good))
        for change in (dict(n=11),dict(wall_s=14.),dict(cpu_s=2.01),dict(exact=False)):
            self.assertFalse(feed.check_history(self.rows,dict(self.good,**change)))
        for fail in ((85.,60.,48.,7000),(60.,69.,48.,7000),(60.,60.,68.,7000),(60.,60.,48.,3000)):
            self.assertFalse(feed.check_history(self.rows+[fail],self.good))
        self.assertFalse(feed.check_history(self.rows[:190],self.good))
        self.assertFalse(feed.check_history([(66.,60.,48.,7000)]*220,self.good))

    def test_promotion_needs_both_ledgers_and_resets_observations(self):
        with TemporaryDirectory() as d,patch.object(feed,"JOBS",Path(d)):
            name = "test"
            folder = Path(d)/"cxdual01"/name
            folder.mkdir(parents=True)
            reader = SimpleNamespace(proc=SimpleNamespace(args=[name]))
            nv = SimpleNamespace(nvmlDeviceGetCurrentClocksThrottleReasons=lambda _:0,
                                 nvmlClocksThrottleReasonHwThermalSlowdown=64)
            state = feed.Stages(nv,None,reader,7.)
            for i in range(4):
                if i:
                    feed.save(folder/f"phase-{i-1}.json",dict(self.good,exact=i!=3))
                feed.save(folder/f"ask-{i}.json",dict(i=i,ratio=feed.RATIOS[i]))
                state.rows = self.rows.copy()
                state.observe(i+1.,59.,60.,True,reader,dict(temp=48.,free=7100))
                result = json.loads((folder/f"reply-{i}.json").read_bytes())
                self.assertEqual(state.ratio,(7,7,5,7)[i])
                self.assertEqual(result["admit"],i<3)
                self.assertEqual(state.rows,[])
            self.assertEqual(state.index,len(feed.RATIOS))

    def test_monotonic_alignment_and_corruption(self):
        from cx.co_report import align
        rows = [(500.,0.,0.),(501.07,1.,.9),(502.,2.,1.8)]
        t,lag = align(rows)
        self.assertAlmostEqual(.07,lag)
        self.assertEqual(t[1][0],501.)
        for broken in ((503.,1.,1.),(500.5,.5,-.5),(502.,1.01,.95)):
            with self.assertRaises(RuntimeError):
                align([rows[0],broken,rows[2]])

    def test_pool_repeats_by_time(self):
        from cx.feed_report import calculate
        a = dict(mode="queued",ratio=7,wall_s=16.,n=16,mean_GPU_pct=10.,
                 cpu_s=1.,event_s=2.,mean_W=10.)
        b = dict(a,wall_s=24.,mean_GPU_pct=30.,n=12)
        result = calculate([a,b,dict(a,mode="sync",event_s=None)])
        self.assertIsNone(result["sync-7"]["event_pct"])
        group = result["queued-7"]
        self.assertEqual(group["exchanges_s"],24.*28./40.)
        self.assertEqual(group["GPU_pct"],22.)
        self.assertEqual(group["CPU_pct"],5.)
        self.assertEqual(group["event_pct"],10.)
