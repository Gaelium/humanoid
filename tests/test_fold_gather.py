import unittest

import numpy as np

from robot.fold_path import request
from robot.fingers import fabric
from robot.fold_score import Score
from robot.fold_gather import Gather,TIMES
from scripts.gather_trials import edges


class GatherTest(unittest.TestCase):
    def setUp(self):
        self.c=next(edges())
        sheet,self.x,n=fabric(self.c)
        self.score=Score(self.c,sheet,self.x)
        self.g=Gather(self.c,self.score)

    def test_unchanged_motion(self):
        times=np.arange(0.,11.,.005)
        q=request(self.c,times)
        for c in edges():
            np.testing.assert_array_equal(q,request(c,times))
        self.assertEqual(21,len(list(edges())))

    def test_local_intervals(self):
        original=self.x.copy()
        for t in TIMES:
            self.g.observe(t,self.x,request(self.c,t*.01))
        np.testing.assert_array_equal(original,self.x)
        w=self.g.step
        f=np.ones((TIMES[-1]*w,4))
        f[(187-3)*w:187*w,0]=0.
        f[187*w,1]=0.
        f[:,3]=.06
        trace=self.g.record(f)
        a,b=next(t["pairs"] for t in trace if t["centisecond"]==187)
        for m in (a,b):
            self.assertAlmostEqual(m["gap_mm"],.8)
            self.assertGreater(m["points"],0)
            self.assertEqual(m["ridge_mm"],0.)
            self.assertAlmostEqual(m["edge_mm"],-1.)
        self.assertAlmostEqual(a["contact_fraction"],.4)
        self.assertAlmostEqual(a["mean_N"],.4)
        self.assertEqual(b["min_N"],.06)
        self.assertEqual(b["contact_fraction"],1.)

    def test_empty_patch_and_incomplete_window(self):
        with self.assertRaises(ValueError):
            self.g.observe(155,self.x,request(self.c,1.55))
        for t in TIMES:
            self.g.observe(t,self.x+[0.,.5,0.],request(self.c,t*.01))
        with self.assertRaises(ValueError):
            self.g.record(np.ones((110,4)))
        for m in self.g.record(np.ones((TIMES[-1]*self.g.step,4)))[0]["pairs"]:
            self.assertIsNone(m["edge_mm"])
            self.assertIsNone(m["ridge_mm"])
            self.assertEqual(m["points"],0)
