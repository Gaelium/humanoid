from itertools import product
import unittest
import numpy as np

from robot import fold_path,fingers
from robot.fold_score import Score
from robot.fold_gather import Gather
from scripts import bite_grid,wide_cloth


class TestBite(unittest.TestCase):
    def test_fixed_factors(self):
        z=list(bite_grid.edges())
        self.assertEqual(len(z),16)
        self.assertEqual(z[0],dict(next(wide_cloth.driven()),gather_probe=True))
        features=set()
        t=np.arange(0.,11.,.005)
        reference=fold_path.request(z[0],t)
        for c in z:
            tip=fingers.tips(c)[0]
            sheet,x,_=fingers.fabric(c)
            g=Gather(c,Score(c,sheet,x))
            p=fold_path.request(c,t)
            np.testing.assert_array_equal(p[:,:,[0,1,3,4]],reference[:,:,[0,1,3,4]])
            self.assertAlmostEqual((2*c["radius"]+tip.support[2]-p[120,0,2])*tip.kz,
                                   c.get("preload",1.8))
            features.add((round(1000*g.band),tip.kz,tip.mu,c.get("preload",1.8)))
            self.assertEqual(c["friction_model"],"hard")
            g.observe(120,x,fold_path.request(c,1.2))
            if g.band==.064:
                self.assertGreater(g.data[0]["pairs"][0]["points"],0)
        self.assertEqual(features,set(product((44,64),(6500.,950.),(.78,1.1),(1.8,2.62))))

    def test_refinement_requests(self):
        for a,b in zip(wide_cloth.driven(),bite_grid.refine(),strict=True):
            self.assertEqual(b,dict(a,dt=.5*a["dt"],mesh=[2*n-1 for n in a["mesh"]]))
            self.assertTrue(b["self_collision"])

    def test_band_width(self):
        counts=[]
        for c in list(bite_grid.edges())[::8]:
            sheet,x,_=fingers.fabric(c)
            g=Gather(c,Score(c,sheet,x))
            g.observe(120,x,fold_path.request(c,1.2))
            counts.append(g.data[0]["pairs"][0]["points"])
        self.assertGreater(counts[0],counts[1])
