import unittest
from itertools import product
from math import pi

import numpy as np

from hardware.cad import optical_audit
from scripts import opposed_model as opt, optical_cost


class Optics(unittest.TestCase):
    def test_projector_rejects_dc_and_resolves_sign_at_both_stops(self):
        for a,b in ((5.4,.27),(0.,-.27),(1.92,0.),(6.283,.1195)):
            vals=[]
            for face,angle in ((True,a+b),(False,a)):
                t=opt.angles(face)
                v=opt.phase(7.+.8*np.cos(10*(t-angle)),t)
                np.testing.assert_allclose(v,.8*np.exp(10j*angle),atol=1.e-12)
                vals.append(v.mean())
            self.assertAlmostEqual(opt.measure(*vals),b*10000.)
        for p in (.5,0.,np.inf,np.nan):
            self.assertRaises(ValueError,opt.measure,p,1.)

    def test_negative_control(self):
        ok,reject=opt.alias()
        self.assertGreater(ok["margin_um"],441.)
        self.assertEqual(ok["ambiguous"],0)
        self.assertEqual(reject["ambiguous"],8*360)
        self.assertAlmostEqual(reject["peak_um"],2*pi*opt.PITCH/12,places=5)

    def test_bounded_signal(self):
        # Deliberately choose extreme independent signs and separate runouts.
        rng=np.random.default_rng(71)
        signs=np.asarray(list(product((-1.,1.),repeat=12))).reshape((-1,2,2,3))
        out=[]
        twist=np.linspace(-.27,.27,len(signs))
        motor=rng.uniform(0.,5.4,len(signs))
        for j,theta in enumerate((motor+twist,motor)):
            a=opt.angles(j==0)
            offset=100*np.exp(1j*rng.uniform(-pi,pi,(len(signs),1,1)))
            p=np.angle(opt.RADIUS*np.exp(1j*a)-offset)
            m=np.cos(10*(p-theta[:,None,None]))+.005*signs[:,j]
            val=np.rint(m*opt.ADC)/opt.ADC
            out.append(opt.phase(val,a))
        for opposed in (False,True):
            u=[y.mean(axis=-1) if opposed else y[...,0] for y in out]
            bound=opt.allowance(100.,opposed,.005,"at_rest")
            self.assertLess(abs(opt.measure(*u)-opt.PITCH*twist).max(),bound["total_um"])
        self.assertTrue(opt.allowance(100.,True,.005,"fast")["within"])
        self.assertFalse(opt.allowance(100.,True,.01,"fast")["within"])
        self.assertFalse(opt.allowance(0.,True,0.,"miss")["within"])
        self.assertRaises(ValueError,opt.allowance,-.1,False,0.,"fast")

    def test_overhang_control_and_fixed_geometry(self):
        actual=optical_audit.check()
        self.assertLess(actual["bodies"]["fixed"]["g"]-actual["prior_fixed_g"],3.2)
        self.assertEqual(len(actual["poses"]),9)

    def test_replacement_budget(self):
        costs=[optical_cost.replace(a,b) for a,b in product((False,True),repeat=2)]
        self.assertEqual(len(set(z["change"] for z in costs)),1)
        self.assertAlmostEqual(float(min(z["total"] for z in costs)),2736.10,places=2)
