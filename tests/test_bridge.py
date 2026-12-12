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
