from math import cos,sin,hypot,radians
import unittest

import numpy as np

from hardware.cad import strip_spec as s,strip_audit
from robot import follower_fit as f
from scripts.follower_trials import cases,selected,combinations


class FollowerFit(unittest.TestCase):
    def test_first_contact(self):
        for t,z in ((1.,4.88),(1.25,5.18),(1.5,5.18)):
            for span,w in ((4.9,4.8),(5.3,z)):
                d,a=f.diagonal(span,w,t)
                self.assertAlmostEqual(d,hypot(w,t)-span)
                angle=radians(a)
                sample=np.linspace(0.,angle,3001)
                width=np.cos(sample)*w+np.sin(sample)*t
                self.assertLess(width[:-1].max(),span)
                if d>0:
                    self.assertAlmostEqual(cos(angle)*w+sin(angle)*t,span)
                    self.assertLess(a,90.)
                else:
                    self.assertEqual(a,90.)
        self.assertEqual(f.diagonal(4.79,4.80,1.)[1],0.)

    def test_absolute_ranking(self):
        d=[]
        for i,c in enumerate(cases()):
            m,events=f.evaluate(c)
            d.append(dict(initial=c,case=i,metrics=m,events=events))
            self.assertTrue(0<=m["failed"]<=m["corners"]==2048)
            self.assertEqual(bool(events),bool(m["failed"]))
        self.assertEqual(len(d),180)
        self.assertEqual(len(list(combinations(d))),22)
        self.assertEqual([r["case"] for r in selected(d)],[81,171])
        for i in (5,100):
            self.assertIn("turn_axial",d[i]["events"])
        for r in selected(d):
            c=r["initial"]
            m=r["metrics"]
            self.assertAlmostEqual(m["limits"]["seat"][0],-.045)
            self.assertAlmostEqual(m["limits"]["seat"][1],.045)
            self.assertGreater(m["margins"]["uptake"],0.)
            self.assertEqual(c["error_um"],15)

    def test_pin_closest_point(self):
        theta=np.linspace(0.,f.STOP,30001)
        for c in (list(cases())[i] for i in (81,171,179)):
            dim,a,_=f.field(c)
            r=dim["radius"]
            d=c["error_um"]*.001
            for j in (0,1,512,1023,1301,2047):
                v=f.SIGNS[j]
                rho=r+.05*v[0]
                pin=f.PIN+.005*v[1]
                inner=c["inner"]+d*v[4]
                head=dim["head"]+d*v[2]
                x=rho*np.sin(theta)
                y=rho*np.cos(theta)
                gap=np.hypot(np.maximum(0.,x-head),np.maximum(0.,y-r+inner))-pin
                self.assertAlmostEqual(gap.min(),a["pin_inner"][j]+.05,places=7)
                self.assertAlmostEqual((y-r+f.CHANNEL*.5+v[6]*d*.5-pin).min(),
                                       a["pin_floor"][j]+.05)

    def test_drawings(self):
        d=strip_audit.check()
        for track in s.channels():
            a=s.pose(track,f.STOP)
            b=s.pose(track,-f.STOP)
            self.assertAlmostEqual(a["pin"][0],-b["pin"][0])
            self.assertAlmostEqual(a["pin"][1],b["pin"][1])
            np.testing.assert_allclose(a["shoe_centers"],-np.array(b["shoe_centers"][::-1]))
            with self.assertRaises(ValueError):
                s.pose(track,f.STOP+.001)
            pts=np.array(s.slot(track))
            self.assertAlmostEqual(np.ptp(pts[:,1]),f.CHANNEL)
            self.assertAlmostEqual(np.ptp(pts[:,0]),track["end"]*2.)
        self.assertEqual(len(d["parts"]),8)
        self.assertEqual(d["parts"]["strip"]["bounds_mm"][1],[40.,42.,7.])
        self.assertEqual(d["parts"]["cap"]["bounds_mm"][1],[40.,42.,2.])
        self.assertEqual(d["parts"]["old_shoe"]["bounds_mm"][1],[4.88,4.8,1.])
        self.assertAlmostEqual(d["checks"][1]["depth_control_mm3"]["depth_reject"],.15*14)

    def test_blank_readings(self):
        import csv
        import io
        from scripts.strip_kit import readings
        blank=list(csv.DictReader(io.StringIO(readings().decode())))
        self.assertEqual(len(blank),48)
        self.assertEqual(len(set((r["slot"],r["side"],r["block"]) for r in blank)),48)
        for r in blank:
            self.assertEqual(len(r),18)
            self.assertEqual(r["notes"],"")
            self.assertEqual(r["smooth_round_trips_of_5"],"")
            if r["test"]=="primary":
                self.assertEqual(r["block"],"old_shoe" if r["slot"] in "AC" else "long_shoe")
            elif r["test"]=="control":
                self.assertFalse(r["block"].endswith("shoe"))
