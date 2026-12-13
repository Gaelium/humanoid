import importlib
import unittest
import numpy as np

from robot.pad_shape import aliases
from scripts import common_nose,switch_wide,plate_guard


class Shared(unittest.TestCase):
    def test_pad_collision_path(self):
        z=common_nose.cohorts()
        picks={c["task"]:c for cases in z.values() for c in cases}
        self.assertEqual(set(picks),{"floor","counter","sink","load","unload"})
        for c in list(picks.values())+[z["widetools"][0]]:
            build=importlib.import_module("robot."+c["model"]).build
            m=build(c)[1]
            plain=build({k:v for k,v in c.items() if k!="strip_span"})[1]
            np.testing.assert_allclose(m.body_mass,plain.body_mass,atol=1.e-12,rtol=0.)
            self.assertGreater(np.max(abs(m.body_inertia-plain.body_inertia)),1.e-6)
            link=aliases(m)
            for name in ("al","ar","bl","br"):
                p,s,n=(m.geom(name+k) for k in ("pad","strip","nose"))
                self.assertEqual(link[n.id],p.id)
                self.assertEqual(link[s.id],p.id)
                for obj,dim,w in ((p,2,.104),(s,2,.064),(n,1,.064)):
                    self.assertAlmostEqual(2*obj.size[dim],w)
                    self.assertTrue(m.geom_contype[obj.id] or m.geom_conaffinity[obj.id])
                self.assertAlmostEqual(plain.geom(name+"nose").size[1]*2.,.044)

    def test_clock_coverage(self):
        toggle=list(switch_wide.cases())
        worst=[c for c in toggle if switch_wide.worst(c)]
        self.assertEqual(len(toggle),39)
        self.assertEqual(len(set((c["dt"],c["mode"]) for c in worst)),9)
        self.assertEqual(sum(map(len,common_nose.cohorts().values())),176)
        transfers=list(plate_guard.cases())
        self.assertEqual(len(transfers),112)
        for orig,idx in zip(common_nose.cohorts()["widerack"],range(16),strict=True):
            start=transfers[idx*7]
            self.assertEqual(start,dict(orig,dt=orig["dt"]/2.))
            for k,c in enumerate(transfers[idx*7+1:idx*7+7]):
                self.assertEqual(c,dict((orig,start)[k%2],build_mass=plate_guard.BUILD[k//2]))
