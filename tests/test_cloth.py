import unittest

import numpy as np
import mujoco as mj

from robot.cloth import build,folded


class Towel(unittest.TestCase):
    def setUp(self):
        self.b,self.m,self.v,*_ = build(dict(design="belt"))

    def test_free_mesh(self):
        m=self.m
        self.assertEqual(m.nflex,1)
        self.assertEqual(m.nflexvert,63)
        self.assertTrue(np.all(m.flex_vertbodyid>0))
        self.assertEqual(m.flex_edgeequality[0],1)
        self.assertTrue(all(t in [mj.mjtEq.mjEQ_JOINT,mj.mjtEq.mjEQ_FLEX] for t in m.eq_type))
        for identifier in m.flex_vertbodyid:
            self.assertEqual(m.body_dofnum[identifier],3)

    def test_folding_scores_resist_whole_piece_drag(self):
        initial = self.v.flexvert_xpos.reshape(9,7,3)
        still = folded(initial,initial,9,7)
        self.assertLess(still["across"],.01)
        dragged = folded(initial+[.4,0.,0.],initial,9,7)
        self.assertGreater(dragged["stationary_mm"],390)
        self.assertGreater(dragged["fold_mm"],220)
        ideal = initial.copy()
        ideal[:4] = ideal[-4:][::-1]+[0,0,.01]
        score = folded(ideal,initial,9,7)
        self.assertAlmostEqual(score["across"],1.)
        self.assertAlmostEqual(score["stationary_mm"],0.)
        self.assertAlmostEqual(score["p90_mm"],0.)
