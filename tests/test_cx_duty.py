from unittest import TestCase
from types import SimpleNamespace
from tempfile import TemporaryDirectory
from pathlib import Path
from unittest.mock import patch
import json

from cx import duty
from cx.duty_read import aggregate


class Duty(TestCase):
    def setUp(self):
        self.samples = [(n*.055,57.,52.,55.,7000) for n in range(400)]
        self.phase = dict(n=800,wall_s=20.,cpu_s=2.,start=0.,stop=20.)

    def test_coverage_and_no_banked_cpu(self):
        self.assertTrue(duty.gate(self.samples,self.phase)["valid"])
        self.assertFalse(duty.gate(self.samples,dict(self.phase,cpu_s=2.501))["valid"])
        self.assertFalse(duty.gate(self.samples[:199],self.phase)["valid"])
        self.assertFalse(duty.gate(self.samples+[(10.,85.,50.,55.,7000)],self.phase)["valid"])
        self.assertTrue(duty.gate(self.samples+[(21.,85.,50.,55.,7000)],self.phase)["valid"])

    def test_overrun_latches(self):
        with TemporaryDirectory() as d,patch.object(duty,"JOBS",Path(d)):
            root = Path(d)/"cxdual01"/"example"
            root.mkdir(parents=True)
            unit = SimpleNamespace(proc=SimpleNamespace(args=["example"]))
            nv = SimpleNamespace(nvmlDeviceGetCurrentClocksThrottleReasons=lambda _:0,
                                 nvmlClocksThrottleReasonHwThermalSlowdown=10)
            rule = duty.Ladder(nv,None,unit,1.)
            for i,want in enumerate([1.,.5,1.,1.,1.,1.]):
                duty.save(root/f"ask-{i}.json",dict(stage=i))
                if i:
                    duty.save(root/f"phase-{i-1}.json",dict(self.phase,index=i-1,ratio=rule.ratio))
                rule.samples = self.samples.copy() if i!=2 else self.samples[:110]
                rule.observe(30.+i,60.,50.,True,unit,dict(temp=55.,free=7000))
                self.assertEqual(rule.ratio,want)
                self.assertEqual(json.loads((root/f"reply-{i}.json").read_bytes())["failed"],i>=2)

    def test_pool_before_promotion(self):
        rows = [dict(n=800,ratio=r,wall_s=t,cpu_s=1.,mean_GPU_pct=40.,mean_W=25.,
                     p95_C=65.,peak_core_C=63.,peak_GPU_C=65.,min_free_MiB=6900,
                     gate={"valid":True}) for r,t in zip(duty.RATIOS,(50,40,24,40,48))]
        rates,best = aggregate(rows,True)
        self.assertEqual(rates["1.0"]["exchanges_s"],1600./98.)
        self.assertEqual(best,0.)
        self.assertEqual(aggregate(rows,False)[1],1.)
        rows[2]["wall_s"] = 37
        self.assertEqual(aggregate(rows,True)[1],.5)
        rows[1]["gate"]["valid"] = False
        self.assertEqual(aggregate(rows,True)[1],1.)
