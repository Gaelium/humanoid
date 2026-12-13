import unittest
import numpy as np
from robot.marker_reaction import field
from robot.textile import rectangle,marker_indices


class Reactions(unittest.TestCase):
    def setUp(self):
        self.sheet=rectangle((9,13),(.28,.42))
        self.ids=marker_indices((9,13),(3,4))
        self.c=dict(density=.3,modulus=1800.,bend=.00004,dt=1./24000.)

    def test_mass_partition(self):
        sh=self.sheet
        m,flags=field(sh,sh.vertices,self.ids,self.c)
        self.assertFalse(flags)
        self.assertAlmostEqual(m["mass_g"],.28*.42*.3*1000.)
        for k,count in (("driven",2),("released",10),("other",105)):
            self.assertEqual(m["groups"][k]["nodes"],count)
            self.assertAlmostEqual(m["groups"][k]["max_accel_m_s2"],9.81)
        self.assertAlmostEqual(m["free_speed"],9.81*self.c["dt"])
        with self.assertRaises(ValueError):
            marker_indices((10,13),(3,4))
        with self.assertRaises(ValueError):
            field(sh,sh.vertices,np.zeros_like(self.ids),self.c)

    def test_stretch_rate_and_balance(self):
        x=self.sheet.vertices.copy()
        x[self.ids[2,3],0]+=.006
        m,f=field(self.sheet,x,self.ids,self.c)
        self.assertFalse(f)
        self.assertEqual(m["on_released"],1)
        self.assertEqual(m["near_released_mm"],0.)
        self.assertLess(m["net_uN"],1.e-5)
        self.assertLess(m["net_uNm"],1.e-5)
        change=dict(self.c,dt=self.c["dt"]*.5)
        n,_=field(self.sheet,x,self.ids,change)
        self.assertAlmostEqual(m["free_speed"],n["free_speed"]*2)
        self.assertAlmostEqual(m["groups"]["other"]["impulse_energy_uJ"],
                               n["groups"]["other"]["impulse_energy_uJ"]*4)
        self.assertIn("speed",field(self.sheet,x,self.ids,dict(self.c,dt=.1))[1])
