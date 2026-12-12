import unittest

import numpy as np

from robot import metrology as met
from robot.textile import rectangle


class Coupons(unittest.TestCase):
    def test_balanced_traction_and_extension(self):
        for shape in [(17,25),(32,48),(33,49)]:
            v=rectangle(shape,(.297,.42)).vertices
            for kind in ("short","long","bias"):
                for width in ([.04] if kind=="bias" else [None,.04]):
                    w,a,span=met.clamp(v,kind,width)
                    np.testing.assert_allclose(w.sum(),0,atol=1.e-8)
                    np.testing.assert_allclose(abs(w).sum(),2.)
                    np.testing.assert_allclose(np.cross(w@v,a),0,atol=1.e-8)
                    self.assertAlmostEqual(np.linalg.norm(w@(1.008*v+.53))/span,1.008)
                    if kind in ("short","long"):
                        self.assertAlmostEqual(span,.297 if kind=="short" else .42)

    def test_shadow_union(self):
        sheet=rectangle((17,25),(.297,.42))
        shadow=met.drape(sheet.vertices,sheet,.088)
        self.assertAlmostEqual(shadow["drape"],1.,delta=.004)
        v=sheet.vertices.copy()
        v[:,1]=abs(v[:,1]-.21)
        self.assertAlmostEqual(met.footprint(v,sheet.triangles)/sheet.area,.5,delta=.002)

    def test_incline(self):
        t=np.linspace(0,3,301)
        self.assertIsNone(met.sliding_window(t,0*t,3.,.75)["apparent_mu"])
        x=.04*np.maximum(0.,t-2.)
        y=met.sliding_window(t,x,3.,.75)
        self.assertAlmostEqual(y["apparent_mu"],np.tan(.5),delta=.005)
        self.assertAlmostEqual(y["peak_m_s"],.04)
