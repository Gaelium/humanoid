import unittest
import numpy as np

from robot.fingers import tips,tilt,schedule,fabric,distance,Score
from scripts.grasp_trials import base,CONFIGURATIONS


class SurfaceGrip(unittest.TestCase):
    def test_material_not_pinned(self):
        c=dict(base(),layers=2)
        sheet,x,n=fabric(c)
        self.assertEqual(2*n,len(x))
        self.assertTrue(np.all((sheet.triangles<n).all(axis=1)|(sheet.triangles>=n).all(axis=1)))
        np.testing.assert_allclose(sheet.strain(x),0.,atol=1e-8)
        self.assertGreater(np.min(x[n:,2])-np.max(x[:n,2]),2*c["radius"])
        self.assertAlmostEqual(sheet.area,2*np.prod(c["size"]))

    def test_unmarked_starts(self):
        from scripts.grasp_edges import compare
        for query in compare():
            c=dict(base(),**query)
            schedule(c)
            sheet,x,n=fabric(c)
            self.assertLess(np.max(abs(sheet.strain(x))),1.e-8)
            self.assertGreaterEqual(x[:,2].min(),c["radius"])
            if query.get("slack"):
                self.assertAlmostEqual(np.ptp(x[:,0]),c["size"][0]*(1.-c["slack"]))
                self.assertGreater(np.ptp(x[:,2]),.001)

    def test_feasible_command(self):
        for name in CONFIGURATIONS:
            c=dict(base(),gripper=name)
            a,b=tips(c)
            q,v=schedule(c)
            self.assertLessEqual(np.max(abs(v[:,:,0])),.04)
            self.assertLessEqual(np.max(-v[:,:,2]),.12)
            self.assertGreater(np.min(q[:,1,0]-q[:,0,0]-a.support[0]-b.support[0]),0.)
            self.assertAlmostEqual(q[0,1,2]-b.support[2]-.003,.02)
            self.assertTrue((q[-1,:,3:]==0.).all())
            if name=="roller":
                self.assertLess(np.min(q[:,0,4]),0)
                self.assertGreater(np.max(q[:,1,4]),0)
        with self.assertRaises(ValueError):
            schedule(dict(c,opening=.08))

    def test_fingertip_clearance(self):
        for name in CONFIGURATIONS:
            for tip in tips(dict(base(),gripper=name)):
                a=np.array([[0.,0.,tip.half[2]],[0.,0.,tip.half[2]+.002],[0,0,0.]])
                x=a@tilt(tip).T
                d=distance(x,np.array([0,0,0,0,0,0,1]),tip)
                np.testing.assert_allclose(d[:2],[0,.002],atol=1e-9)
                self.assertLess(d[2],0.)

    def test_second_piece_can_veto(self):
        c=dict(base(),gripper="pinch",layers=2)
        sheet,x,n=fabric(c)
        s=Score(c,sheet,x,n)
        hands=np.array([[-.015,0,.06,0,0,0,1],[.015,0,.06,0,0,0,1]])
        y=x.copy()
        y[:n,0]+=.011
        s.sample(3.10,y,hands)
        signals=np.zeros((6720,4))
        signals[3750,0]=.05
        out=dict(end_speed95_m_s=0.)
        flags=[]
        s.result(signals,np.zeros(11),out,flags)
        self.assertAlmostEqual(out["lower_dwell_N"],.05)
        self.assertAlmostEqual(out["lower_mm"][1],11.)
        self.assertTrue({"lower_bite","second"}.issubset(flags))

    def test_no_ghost_grip(self):
        c=dict(base(),gripper="pinch")
        sheet,x,n=fabric(c)
        s=Score(c,sheet,x,n)
        jaws=np.array([[-.015,0,.06,0,0,0,1],[.015,0,.06,0,0,0,1]])
        s.sample(3.10,x,jaws)
        m=dict(end_speed95_m_s=0.)
        e=[]
        s.result(np.zeros((6720,2)),np.zeros(11),m,e)
        self.assertTrue({"contact","lift","slide"}.issubset(e))
        self.assertEqual(m["held_fraction"],0.)
