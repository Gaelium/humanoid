import unittest
from collections import Counter
import numpy as np
from robot import constitutive,fingers,microgrid
from robot.bus_time import plan
from scripts.micro_trials import probes,specimen


class Focus(unittest.TestCase):
    def test_topology(self):
        for pitch in (1,2,4):
            for layers in (1,2):
                c=specimen(pitch,layers,240000)
                s=microgrid.contact_sheet(c)
                self.assertEqual(len(s.vertices)-len(s.edges)+len(s.triangles),1)
                v=s.vertices[:,:2]
                self.assertAlmostEqual(s.area,.0432)
                self.assertAlmostEqual(s.mass_fraction.sum(),1.)
                np.testing.assert_allclose(s.mass_fraction@v,[.12,.09])
                self.assertAlmostEqual(constitutive.membrane(s)[1].sum(),s.area)
                edges=Counter(tuple(sorted((a,b))) for t in s.triangles for a,b in zip(t,np.roll(t,-1)))
                free=np.array([e for e,n in edges.items() if n==1])
                p,q=v[free].transpose(1,0,2)
                self.assertTrue(np.all(np.any((p==q)&((p==0.)|np.isclose(p,c["size"])),axis=1)))
                self.assertAlmostEqual(np.linalg.norm(p-q,axis=1).sum(),.84)
                self.assertEqual(len(constitutive.hinges(s)[0])+len(free),len(edges))
                # Every triangle centroid in the intended grasp region sees the requested pitch.
                focus=1000*(v[s.triangles].mean(axis=1)-[.12,.09]-c["center"])
                near=(np.abs(focus)<c["window_mm"]).all(axis=1)
                np.testing.assert_allclose(constitutive.membrane(s)[1][near],.5*(pitch*.001)**2)
                self.assertGreater(near.sum(),100)
                self.assertEqual(len(v),len(set(map(tuple,v))))

    def test_clock_and_layers(self):
        for c in probes():
            plan(c["jaw_wire"],c["dt"])
            s,x,n=fingers.fabric(c)
            self.assertAlmostEqual(s.area,.0432*c["layers"])
            self.assertEqual(len(x),n*c["layers"])
            self.assertAlmostEqual(s.mass_fraction[-n:].sum(),1/c["layers"])
            if c["layers"]==2:
                np.testing.assert_allclose(x[n:]-x[:n],np.tile([0.,0.,.0032],(n,1)))
                np.testing.assert_allclose(s.vertices[n:,2],1.)
            self.assertEqual(s.hash(),fingers.fabric(c)[0].hash())

    def test_no_implicit_regular_grid(self):
        for bad in [dict(slack=.02),dict(patch_audit=True),dict(shift=[0,.02]),
                    dict(size=[.238,.18]),dict(center=[1,0]),dict(focus_mm=3)]:
            with self.assertRaises(ValueError):
                fingers.fabric(dict(specimen(2,2,240000),**bad))
