import unittest
import numpy as np

from robot import pad_bridge as b,load_stop
from robot.early_fit import Physical,combinations
from scripts.pad_trials import sensors,stops
from scripts.spring_variants import cases


class PadBridge(unittest.TestCase):
    def test_calibration_lever(self):
        np.testing.assert_allclose(b.wrench((151.,27.),(0.,0.)),[-27.,0.,0.])
        self.assertAlmostEqual(b.OFFSET,11.85)
        self.assertAlmostEqual(b.DEPTH,21.7)
        self.assertAlmostEqual(b.geometry(False,0.)["rating_factor"],52./27.)

    def test_disk_bound_and_witness(self):
        for step in (True,False):
            ratio=.78
            d=b.geometry(step,ratio)
            self.assertAlmostEqual(np.linalg.norm(d["tangent"]),ratio)
            self.assertAlmostEqual(d["moment_per_N_mm"][0],52.+ratio*11.85)
            angle=np.arange(1440)*np.pi/720.
            t=np.column_stack([np.cos(angle),np.sin(angle)])*ratio
            obs=[]
            for x,z in b.corners(step):
                m=np.cross([x-b.CENTER,-b.OFFSET,z],np.insert(t,1,1.,axis=1))
                self.assertTrue((np.abs(m).max(axis=0)<=d["moment_per_N_mm"]+1.e-11).all())
                a=np.abs(t).sum(axis=1)+np.abs(m/27.+[1.,0.,0.]).sum(axis=1)
                obs.append(a.max())
            self.assertGreaterEqual(d["error_factor"]+1.e-11,max(obs))
            self.assertLess(d["error_factor"]-max(obs),2.e-5)

    def test_enclosure_at_both_signs(self):
        m=b.errors(10,"warm",.005,True,.78)
        a,bias=m["coupling"],m["bias_N"]
        for force in (1.07,2.3,31.5):
            low,high=b.interval(m,force)
            self.assertAlmostEqual(low*(1.+a)+bias,force)
            self.assertAlmostEqual(high*(1.-a)-bias,force)
        self.assertAlmostEqual(m["components_N"]["creep"],10.*b.GRAVITY*.0005)
        with self.assertRaises(ValueError):
            b.errors(20,"warm",.005,False,.78)
        self.assertEqual(len(list(sensors())),96)
        self.assertEqual(len(list(stops())),120)

    def test_first_stop_and_latest_delay(self):
        c=dict(next(stops()),load_N=31.5,lag_ms=27.,rate_mm_s=36.)
        self.assertEqual(c["stop"],cases()[14]["stop"])
        m,flags=load_stop.evaluate(c)
        self.assertIn("hard_contact",flags)
        self.assertIsNone(m["bounded_peak_N"])
        self.assertLess(m["stop_margin_mm"],0.)
        self.assertAlmostEqual(m["trip_N"],31.5)
        g=Physical(c,combinations())
        x=g.inverse(31.5-m["drag_N"])+.001*36.*m["latest_36_ms"]
        self.assertAlmostEqual(max(g.reaction(x))+m["drag_N"],36.)
        self.assertEqual(m["corners"],128)
        self.assertLess(max(x),m["limit_mm"])

    def test_losing_compensation(self):
        for kg in b.RANGES:
            errors=[b.errors(kg,z,0.,False,0.)["bias_N"] for z in b.SERVICES]
            self.assertTrue((np.diff(errors)>0).all())
            self.assertAlmostEqual(b.interval(dict(coupling=0.,bias_N=0.),2.3)[0],2.3)
            self.assertEqual(b.interval(dict(coupling=.1,bias_N=2.),1.07)[0],0.)
