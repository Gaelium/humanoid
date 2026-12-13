import unittest

import numpy as np
from robot.initial_sheet import Elastic,inspect,prepare
from robot.constitutive import energy
from robot.textile import rectangle


class FirstFrame(unittest.TestCase):
    def test_full_energy_gradient(self):
        for diag in ("alternate","reverse"):
            rng=np.random.default_rng(3009)
            sheet=rectangle([6,5],[.14,.11],diag)
            x=sheet.vertices+rng.normal(0,.001,sheet.vertices.shape)
            c=dict(modulus=1800.,weft=1450.,shear=500.,bend=.00016)
            calc=Elastic(sheet,c)
            value,grad=calc.value_grad(x)
            self.assertAlmostEqual(value,sum(energy(sheet,x,c)))
            for _ in range(4):
                d=rng.normal(size=x.shape)
                step=1.e-8
                diff=(sum(energy(sheet,x+step*d,c))-sum(energy(sheet,x-step*d,c)))/(2*step)
                np.testing.assert_allclose((d*grad).sum(),diff,atol=2.e-7,rtol=1.e-7)
            np.testing.assert_allclose(grad.sum(axis=0),0.,atol=1.e-10)
            np.testing.assert_allclose(np.cross(x,grad).sum(axis=0),0.,atol=1.e-10)

    def test_immutable_anchors(self):
        sheet=rectangle([7,7],[.12,.12])
        x=sheet.vertices.copy()
        indices=np.array([0,6,42,48])
        x[1,2]+=.002
        c=dict(modulus=1800.,bend=.00004,initial_state="bilinear")
        flat,a=prepare(sheet,x,indices,c)
        np.testing.assert_array_equal(flat,x)
        self.assertTrue(a["valid"])
        fit,b=prepare(sheet,x,indices,dict(c,initial_state="fit"))
        np.testing.assert_array_equal(fit[indices],x[indices])
        self.assertLess(b["final_mJ"],a["initial_mJ"]*.01)
        self.assertLess(b["residual_N"],b["initial_N"])
        self.assertTrue(b["valid"])
        x[[1,2]]=x[[2,1]]
        self.assertLess(inspect(sheet,x,x[indices])[0],0.)
        with self.assertRaises(ValueError):
            prepare(sheet,x,np.array([0,0,42]),c)
