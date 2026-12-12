import importlib
import unittest
import numpy as np

from robot.bridge import Sweep
from robot.run import expand
from scripts.bridge_trials import wrist,raised,posture


class Bridge(unittest.TestCase):
    def test_matched(self):
        before=expand(wrist())
        after=expand(raised())
        self.assertEqual(len(before),120)
        self.assertEqual(len(expand(posture())),8)
        self.assertEqual(after,[dict(q,bridge=.12,stow_down=True) for q in before])
        for k in (0,9,15,21,27,33,39,60,81):
            build=importlib.import_module("robot."+before[k]["model"]).build
            old,m,v,*_=build(before[k])
            b,n,q,*_=build(after[k])
            self.assertAlmostEqual(n.body_mass.sum(),m.body_mass.sum(),places=10)
            self.assertEqual(m.nq,n.nq)
            self.assertEqual(n.npair,m.npair+6)
            self.assertGreater(Sweep(b,n,q).observe(0),.005)
            if k in (0,9,15):
                for tag in "ab":
                    np.testing.assert_allclose(v.site(tag+"tcp").xpos,q.site(tag+"tcp").xpos)
                    high=q.geom(tag+"fore").xpos[2]
                    self.assertAlmostEqual(high,v.geom(tag+"fore").xpos[2]+.12)

    def test_contact_across_parent(self):
        from robot.counter import build
        a=expand(raised())[21]
        for c in (expand(wrist())[21],dict(a,stow_down=False)):
            b,m,v,*_=build(c)
            self.assertLess(Sweep(b,m,v).observe(0),0.)
            if b.bridge:
                pairs={frozenset(m.geom(i).name for i in p)for p in v.contact.geom}
                self.assertIn(frozenset(("bpalm","bdrop")),pairs)

    def test_pitch(self):
        import mujoco as mj
        from scripts.palm_relief import outboard
        from robot.stand import build
        before=expand(raised())
        after=expand(outboard())
        self.assertEqual(after,[dict(q,palm_relief=True) for q in before])
        self.assertEqual(len(expand(outboard(True))),14)
        for k in (0,9,15,60):
            a,m,v,_,s1=build(before[k])
            b,n,q,_,s2=build(after[k])
            for t in np.arange(0.,6.70*before[k].get("tempo",1.),.005):
                np.testing.assert_array_equal(s1.stroke(t)[0],s2.stroke(t)[0])
            with self.assertRaises(ValueError):
                build(dict(before[k],relief=True))
            self.assertAlmostEqual(n.body_mass.sum(),m.body_mass.sum(),places=10)
            for arm,model,data in ((a,m,v),(b,n,q)):
                data.joint("bpitch").qpos[0]=-.55
                mj.mj_forward(model,data)
                d=Sweep(arm,model,data)
                d.observe(.1)
                gap=d.result["bdrop-bpalm"]["mm"]
                if arm.relief:
                    self.assertAlmostEqual(gap,40*np.cos(.55)-16*np.sin(.55)-18,places=3)
                else:
                    self.assertLess(gap,-7.)
