"""Reference mechanics independent of Warp and Newton."""
import unittest
import numpy as np

from robot.constitutive import energy,hinges,modulus,ramp_slide
from robot.textile import rectangle


class Material(unittest.TestCase):
    def test_stretch(self):
        c=dict(modulus=1800.,bend=.00064,nu=.25)
        for diag in ["forward","reverse","alternate"]:
            s=rectangle([7,9],[.297,.42],diag)
            self.assertEqual(len(hinges(s)[0]),len(s.edges)-28)
            x=s.vertices*np.array([1.01,1.-.25*.01,1.])
            u,b=energy(s,x,c)
            self.assertAlmostEqual(u,.5*.01**2*1800*s.area,places=11)
            self.assertAlmostEqual(b,0.,places=13)
        with self.assertRaises(ValueError):
            modulus(dict(c,weft=0.))

    def test_constant_curvature(self):
        # The missing half-cell at both free ends carries no hinge energy.
        length=.16
        width=.02
        kappa=8.
        c=dict(modulus=1800.,bend=.00004)
        for n in (9,17,33):
            s=rectangle([n,5],[length,width])
            x=s.vertices.copy()
            theta=x[:,0]*kappa
            x[:,0]=np.sin(theta)/kappa
            x[:,2]=(1.-np.cos(theta))/kappa
            _,b=energy(s,x,c)
            expected=.5*c["bend"]*kappa**2*length*width*(n-2)/(n-1)
            self.assertAlmostEqual(b/expected,1.,places=10)

    def test_ramp_motion(self):
        rate=np.pi/12.
        t=np.linspace(0.,3.,3001)
        x=ramp_slide(t,rate,.68)
        self.assertTrue((x[t<np.arctan(.68)/rate]==0).all())
        a=np.diff(x,2)/1.e-6
        np.testing.assert_allclose(a[2450:],9.81*(np.sin(rate*t)-.68*np.cos(rate*t))[2451:-1],atol=5.e-7)
