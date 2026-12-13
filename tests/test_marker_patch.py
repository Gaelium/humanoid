import unittest
import numpy as np

from robot.initial_sheet import Elastic,prepare
from robot.marker_patch import Footprints
from robot.textile import rectangle,marker_indices
from scripts import footprint


class UncertainMarkers(unittest.TestCase):
    def setUp(self):
        self.sheet=rectangle([17,25],[.283,.4125])
        self.ids=marker_indices((17,25),(3,4))
        self.rng=np.random.default_rng(971)

    def test_average_and_gradient(self):
        for w,r in footprint.PAIRS:
            patch=Footprints(self.sheet,self.ids,w,r)
            z=self.rng.uniform(-.0001,.0001,len(patch.limit))
            x=patch.coordinates(z)
            np.testing.assert_array_equal(x[patch.fixed],0.)
            y=patch.reflect(x)
            np.testing.assert_allclose(y[patch.variable].ravel(),z,atol=1.e-16)
            np.testing.assert_allclose(patch.observe(x),y[patch.centers]*patch.norm[:,None],atol=1.e-16)
            self.assertAlmostEqual(np.linalg.norm(x),np.linalg.norm(z))
            model=Elastic(self.sheet,dict(modulus=1800.,bend=.00004))
            def value(q):
                return model.value_grad(self.sheet.vertices+patch.coordinates(q))
            g=patch.gradient(value(z)[1])
            d=self.rng.normal(size=len(z))
            eps=1.e-8
            self.assertAlmostEqual(g@d,(value(z+eps*d)[0]-value(z-eps*d)[0])/(2*eps),places=5)

    def test_edge_and_origin(self):
        patch=Footprints(self.sheet,self.ids,9,1)
        shift=np.tile([.001,-.003,.005],(patch.n,1))
        np.testing.assert_allclose(patch.observe(shift),shift[patch.centers])
        self.assertLess(min(len(ix) for ix,_,_ in patch.groups),max(len(ix) for ix,_,_ in patch.groups))
        with self.assertRaises(ValueError):
            Footprints(self.sheet,self.ids,9,5)
        with self.assertRaises(ValueError):
            Footprints(self.sheet,np.array([[0,24],[25,26]]),9,1)

    def test_bounds(self):
        start=self.sheet.vertices.copy()
        start[self.ids[-1,1]]+=[.001,.002,.002]
        for w in (0,9):
            params=dict(modulus=1800.,bend=.00004,initial_state="patch",sigma_mm=w,bound_mm=.25)
            x,s=prepare(self.sheet,start,self.ids,params)
            np.testing.assert_array_equal(x[self.ids[0,[0,-1]]],start[self.ids[0,[0,-1]]])
            self.assertTrue(s["valid"])
            self.assertLessEqual(s["observation_um"],250.000001)
            self.assertLess(s["final_mJ"],s["initial_mJ"])
            if not w:
                self.assertLessEqual(s["anchor_um"],250.000001)
            self.assertGreater(s["active_axes"],0)

    def test_sizes(self):
        self.assertEqual(len(list(footprint.cases())),63)
        self.assertEqual(len(list(footprint.motions([(9,1)]))),13)
        self.assertEqual(len(list(footprint.motions([(9,1)],True))),1)
