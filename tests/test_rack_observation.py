from unittest import TestCase

import mujoco as mj
import numpy as np

from robot import cycle, rack_observation as obs
from robot.ledger import digest
from scripts.outbound_trials import cases


class RackObservation(TestCase):
    def test_source(self):
        z=list(cases())
        self.assertEqual(len(z),24)
        hashes=("3871773bbc0f8c4c969ea8c1f602371c184a87a20ab5a85e7ddca565a4cabb67",
                "f11f43c68a9ccdc634a20178ff8dd16416388eeae127575eee111b2ca6a24216",
                "0ca904e37948517f787dcf374153e73fc5775f9a33ddde25e7ae0e6a56ec00e1")
        for i,c in enumerate(z[:6]):
            self.assertIsNone(c["outbound"])
            self.assertEqual(digest(cycle.build(c)[3].encode()),hashes[i%3])
        with self.assertRaises(ValueError):
            obs.law(dict(z[0],outbound=1.))

    def test_active(self):
        for c in list(cases())[::6]:
            _,m,v,_,_,_,source,_=cycle.build(c)
            record=obs.Record(c,m,v,source)
            record.sample(0,0.)
            np.testing.assert_allclose(record.trace[0][1:4],
                          [510.,510.+1000.*c["dx"],1000.*c["dx"]],atol=.00001)
            for i in range(1,111):
                mj.mj_step(m,v)
            dish=v.body("dish").xpos[:2]-source[:2]
            observed=dict(correction_mm=dish*1000.,reference_radius=c["radius"],
                          center_error_mm=0.,jaw_schedule=dict(rackout={"close_s":10.}))
            row={}
            stages=dict(dooropen={},rackout={})
            record.finish(i,i*m.opt.timestep,observed,stages,{},row)
            record.sample(1000,1000*m.opt.timestep)
            self.assertEqual(len(record.trace),2)
            self.assertEqual(row["events"],[])
            name,dim,mm,n=row["metrics"]["contacts"][0]
            self.assertEqual(name,"rack")
            self.assertEqual(dim,4 if c["outbound"] is None else 6)
            self.assertAlmostEqual(mm,.10 if dim==4 else max(.01,c["outbound"]))
            self.assertGreater(n,0)
            record.complete(.3,stages,{"late":.299},row)
            self.assertEqual(row["events"],["late"])
            self.assertEqual(row["outcome"],"fail")
