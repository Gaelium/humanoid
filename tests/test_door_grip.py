import unittest
from types import SimpleNamespace as Record
import numpy as np
from robot.door_grip import Handle
from scripts import handle_trials, clear_report


class Closing(unittest.TestCase):
    def setUp(self):
        self.c=list(handle_trials.cases())[1]
        self.audit=Record(dt=.00025,tags={"b":Record(force=-5.,v=-.2,previous=.001,loop=Record(demand=.008))})
        self.data={}
        self.d=Handle(self.c,self.audit,self.data)
        self.v=Record(**{k:np.zeros(2) for k in ("qpos","qvel","qacc_warmstart","act","ctrl")})

    def test_validation(self):
        for bad in [dict(handle_cap=36.),dict(task="load"),dict(jaw_drive="fixed")]:
            with self.assertRaises(ValueError):
                Handle(dict(self.c,**bad),self.audit,{})
        self.assertEqual(self.d.apply("dooropen",-36.),-36.)
        self.assertEqual(self.d.apply("doorclose",-12.),-12.)
        self.assertEqual(self.d.apply("doorclose",-36.),-30.)
        self.assertEqual(self.d.apply("transfer",-36.),-36.)
        self.assertEqual(self.d.apply("doorclose",9.),9.)

    def test_entry_and_trace(self):
        self.d.begin(self.v,5.)
        digest=self.d.log["pre_sha256"]
        self.v.ctrl[0]=1.
        self.d.begin(self.v,6.)
        self.assertEqual(self.d.log["pre_sha256"],digest)
        self.d.apply("doorclose",-36.)
        for i in range(7000):
            self.audit.tags["b"].force=-36.-int(i==5713)
            self.d.record("doorclose",5.+i*.00025)
        m=self.d.log["stages"]["doorclose"]
        self.assertEqual(m["peak_N"],37.)
        self.assertEqual(m["first_over_s"],m["at_s"])
        self.assertEqual(m["over_ms"],.25)
        self.assertEqual([s[0] for s in self.d.log["trace"]],list(range(1200,1651,5)))
        self.assertTrue(all(s[2]==-36 for s in self.d.log["trace"]))

    def test_grid_is_counterfactual(self):
        rows=list(handle_trials.cases())
        self.assertEqual(len(rows),36)
        for i in range(0,len(rows),3):
            x,y,z=rows[i:i+3]
            self.assertEqual(y,dict(x,handle_cap=30.))
            self.assertEqual(z,dict(x,handle_cap=28.))
        self.assertEqual(clear_report.mechanical(150,"E"),clear_report.mechanical(154,"A"))
        a=dict(matched_case=146,origin_case=1,mode="M")
        b=dict(matched_case=154,origin_case=201,mode="A")
        clear_report.compare(a,b)
        with self.assertRaises(AssertionError):
            clear_report.compare(a,dict(b,dx=.0001))
