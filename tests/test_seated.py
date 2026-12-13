import unittest

import numpy as np
from hardware.cad import seated_check as cad
from hardware.fea import bearing,seat_balance as s,unilateral as u


class Balance(unittest.TestCase):
    def test_lever(self):
        self.assertEqual(s.lower("short",155.,0.,36.,True),189.)
        self.assertEqual(s.lower("long",155.,0.,36.,True),0.)
        self.assertEqual(s.lower("short",184.,0.,36.,True),450.)
        self.assertLess(s.lower("long",184.,0.,36.,True),22.)
        self.assertGreater(s.lower("long",155.,-52.,36.,True),s.lower("long",155.,52.,36.,True))
        for key in s.LENGTHS:
            for x,z in s.probes():
                a=s.solve(key,x,z,10.,True)
                self.assertAlmostEqual(a["compression_N"]-a["tension_N"],10.)
                self.assertAlmostEqual(a["tension_N"],s.lower(key,x,z,36.,True)/3.6)
        with self.assertRaises(ValueError):
            s.solve("long",140.,5.,0.)

    def test_contact(self):
        for key in s.LENGTHS:
            a=sum(len(p)*da for p,cell,da in bearing.quadrature(key))
            self.assertLess(abs(a/cad.area(key)-1.),.0001)
            for points,cell,da in bearing.quadrature(key):
                self.assertTrue(np.all((cell>=0)&(cell<np.prod(bearing.size(key,4)))))
                x,y=points.T
                for k in s.LOCS[key]:
                    for z in (-11.,11.):
                        self.assertGreaterEqual(min(np.hypot(x-k,y-z)),1.65)


def rigid():
    p=np.array([[a,5.,z] for a in (130.,158.) for z in (-11.,11.)])
    return u.Joint("long",dict(G=np.zeros((9,9)),center=np.vstack([p,p,[99.65,0.,-21.2]]),
                               areas=np.full(4,25.),sign=np.r_[np.ones(4),-np.ones(5)]))


class Compression(unittest.TestCase):
    def test_center_no_tension(self):
        contact=rigid()
        r=contact.reaction((144.,0.),36.,(1.,100.,0.))
        np.testing.assert_allclose(r["force"],[9.]*4+[0.]*4,atol=1.e-8)
        np.testing.assert_allclose(r["displacement"],[.36,0.,0.],atol=1.e-8)
        self.assertEqual(r["peak_gap"],0.)

    def test_interference(self):
        contact=rigid()
        r=contact.reaction((144.,0.),0.,(1.,100.,.02))
        np.testing.assert_allclose(r["force"],.4,atol=1.e-8)
        self.assertAlmostEqual(r["tension"],1.6)
        np.testing.assert_allclose(r["displacement"],[.016,0.,0.],atol=1.e-8)

    def test_point_outside_support(self):
        contact=rigid()
        left=contact.reaction((144.,-25.),36.,other=True)
        right=contact.reaction((144.,25.),36.,quick=False)
        self.assertAlmostEqual(left["tension"],36.*14./22.)
        self.assertGreater(left["peak_gap"],0.)
        self.assertAlmostEqual(right["peak_gap"],left["peak_gap"])
        self.assertAlmostEqual(right["displacement"][2],-left["displacement"][2])
        self.assertAlmostEqual(left["tension"],right["tension"])
        self.assertLess(left["alternate"],1.e-5)
        with self.assertRaises(ValueError):
            contact.reaction((155.,0.),-1.)

    def test_symmetric_body_compliance(self):
        j=rigid()
        # 1/400 mm/N compliance at each contact and 1/800 mm/N at the drive.
        j.G=np.diag([1./400.]*8+[1./800.])
        base=j.reaction((144.,0.),0.,(1.,100.,0.))
        r=j.reaction((144.,0.),36.,(1.,100.,0.))
        z=j.compare(r,base)
        self.assertAlmostEqual(z["travel_mm"],.36+9./400.+36./800.)
        self.assertAlmostEqual(z["rack_mm"],-36./800.)
