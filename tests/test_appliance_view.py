import unittest
import math
import json
import numpy as np

from robot.appliance_view import disc,spindle,static,TRAY,CAMERAS
from robot.ledger import ROOT
from robot.run import expand
from robot.register import Missing


class ApplianceView(unittest.TestCase):
    def test_two_sizes_visible_and_wrong_height_refused(self):
        for r,w in ((.11,.01),(.12,.012)):
            dx,dy=.005,-.002
            a,b=np.meshgrid(np.arange(-.122,.122,.002),np.arange(.12,.265,.002))
            ok=a*a+(b-r)**2<=r*r
            cloud=np.c_[a[ok]+dx,a[ok]*0+dy-w/2,b[ok]]+TRAY
            estimate=disc(cloud,TRAY)
            self.assertEqual(estimate["radius"],r)
            self.assertAlmostEqual(estimate["dx"],dx,places=3)
            self.assertAlmostEqual(estimate["dy"],dy,places=3)
            with self.assertRaises(Missing):
                disc(cloud-[0,0,.03],TRAY)
        with self.assertRaises(Missing):
            disc(np.zeros((0,3)),TRAY)

    def test_spindle_location_and_missing_data(self):
        theta,y=np.meshgrid(np.linspace(-math.pi*.85,math.pi*.05,21),np.linspace(-.06,.06,20))
        region=np.c_[.014*np.cos(theta.ravel())+.002,y.ravel(),.014*np.sin(theta.ravel())-.003]
        estimate=spindle(region,(0.,0.,0.),.014,.070)
        self.assertAlmostEqual(estimate["dx_mm"],2.,places=4)
        self.assertAlmostEqual(estimate["dz_mm"],-3.,places=4)
        with self.assertRaises(Missing):
            spindle(region[:5],(0.,0.,0.),.014,.070)

    def test_door_still_is_independent(self):
        cases=expand(json.loads((ROOT/"scenes/sight.json").read_text()))
        _,v1,_=static(cases[3])
        _,v2,_=static(cases[11])
        self.assertEqual(v1.time,v2.time)
        self.assertEqual(v1.joint("panel").qpos[0],0.)
        self.assertAlmostEqual(v2.joint("panel").qpos[0],math.pi/2)
        self.assertAlmostEqual(v1.body("dish").xpos[0]-v2.body("dish").xpos[0],.51)
        self.assertEqual(len(CAMERAS),3)

    def test_plan_accepts_public_dimensions_only(self):
        from robot.cycle import reference
        cases=expand(json.loads((ROOT/"scenes/dishpilot.json").read_text()))
        plan,t0=reference(cases[0])
        other,t1=reference(cases[1])
        self.assertAlmostEqual(t0,t1)
        for a,b in zip(plan,other):
            np.testing.assert_allclose(a.path.values,b.path.values)
        revised,t2=reference(cases[1],.11,(.005,.002))
        self.assertEqual(revised[3].start,plan[3].start)
        np.testing.assert_allclose(revised[3].pose(0),plan[3].pose(0))
        np.testing.assert_allclose(revised[4].pose(revised[4].path.t[2])[:3],[.435,.244,1.094])
        self.assertLess(t2,150.)

    def test_slot_veto(self):
        from robot.appliance_view import empty
        points=np.array(TRAY)+np.tile([0.,0.,.16],(41,1))
        with self.assertRaises(Missing):
            empty(points,TRAY)
        empty(points-[0,0,.08],TRAY)

    def test_score_size_only_after_observation(self):
        from robot.cycle import build,score_size
        from scripts.size_trace import cases
        c=next(cases())
        _,_,v,*_=build(c)
        stats={}
        a,b=np.meshgrid(np.arange(-.10,.10,.002),np.arange(.13,.20,.002))
        cloud=np.c_[a.ravel(),np.zeros(a.size),b.ravel()]+TRAY
        with self.assertRaisesRegex(Missing,"size"):
            disc(cloud,TRAY,stats)
        self.assertLess(stats["margin_mm"],0.)
        self.assertNotIn("true_mm",stats)
        old=dict(key="initial")
        stats.update(key="rackout")
        score_size(v,c,[old,stats])
        self.assertAlmostEqual(stats["true_mm"],220.25)
        self.assertNotIn("true_mm",old)
        self.assertAlmostEqual(stats["image_bias_mm"]+stats["shape_bias_mm"],stats["top_mm"]-220.)
