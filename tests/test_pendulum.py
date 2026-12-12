import math
import unittest
import numpy as np

from robot.pendulum import Motor,M1,M6,LIGHT,rod,integrate,inputs
from scripts.pendulum_trials import windows


def dummy(q=.65):
    d=dict(mass=.3,length=.15,arm_mass=.03,vin=12.,kp=4)
    d["entries"]=[dict(timestamp=t,position=q,speed=0.,goal_position=.3,torque_enable=False)
                  for t in np.linspace(0.,1.,1001)]
    return d


class PendulumTests(unittest.TestCase):
    def test_inertia_and_friction(self):
        d=dummy()
        self.assertAlmostEqual(rod(d)[0],.31*.15**2)
        self.assertAlmostEqual(rod(d)[1],9.81*.315*.15)
        self.assertEqual(M1.dry(1.,-2.,0.),.2)
        self.assertAlmostEqual(LIGHT.inertia,8.e-6)
        self.assertGreater(M6.dry(.5,-.3,0.),M6.dry(.5,-.3,.3))
        self.assertGreater(M6.dry(.5,-.3,0.),M6.dry(.5,0.,0.))

    def test_drop_energy_and_stationary_state(self):
        for q in (.65,.001):
            d=dummy(q)
            seq=inputs(d,True)
            m=Motor(.025,.024,.03,0.)
            y,v,out=integrate(d,m,seq,.0005)
            j,g=rod(d)
            e=(j+m.inertia)*.5*v*v+g*(1.-np.cos(y))
            self.assertLess(np.diff(e).max(),1.e-9)
            self.assertEqual(out["peak_Nm"],0.)
            if q==.001:
                np.testing.assert_array_equal(y,q)
            else:
                self.assertLess(y.min(),0.)

    def test_weak_form(self):
        d=dummy()
        for e in d["entries"]:
            t=e["timestamp"]
            e["position"]=-1.3+.8*t+.5*t*t
        w=list(windows(d,0.))
        self.assertGreater(len(w),20)
        for j,(a,one,v,f) in enumerate(w):
            self.assertAlmostEqual(a,1.,delta=.001)
            self.assertAlmostEqual(v,.86+.03*j,delta=.001)
            self.assertGreater(f,0.)

    def test_no_input_without_power(self):
        d=dummy()
        seq=inputs(d,True)
        y,v,_=integrate(d,M6,seq,.001)
        seq[:,3]=math.pi
        z,w,_=integrate(d,M6,seq,.001)
        np.testing.assert_equal(y,z)
        np.testing.assert_equal(v,w)
        d["entries"][10]["torque_enable"]=True
        with self.assertRaises(ValueError):
            inputs(d,True)
