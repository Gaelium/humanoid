import unittest
import numpy as np

from robot import laundry_contact as lc
from robot.run import expand
from scripts.laundry_trials import coupling


class ClothContact(unittest.TestCase):
    def test_free_start(self):
        for c in expand(coupling()):
            z,p,i=lc.room.prepare(c)
            self.assertTrue(i["executed"])
            self.assertEqual(len(z["grasp"]),2 if c["task"]=="towel" else 1)
            b,m,v,xml=lc.room.build(c,z,p)
            self.assertNotIn("<pin ",xml)
            self.assertNotIn("<weld ",xml)
            self.assertNotIn("relief_slot",xml)
            self.assertEqual(m.nflex,3 if c["task"]=="pile" else 1)
            mon=lc.Monitor(b,m,v,lc.instruments.loop(b,m,v,z))
            a=lc.Pickup(mon,z,p)
            result=a.sample(0.,"Stand by",mon.sample(0.,.005,a.allowed))
            self.assertEqual(result["lift"],0.)
            self.assertEqual(v.ncon,3)
            self.assertTrue(np.all(m.flex_vertbodyid>0))
            self.assertTrue(np.all(m.body_dofnum[m.flex_vertbodyid]==3))
            self.assertLess(a.strain,1.e-6)
            for j,u in enumerate(lc.room.pieces(z["room"])):
                part=slice(*a.ends[j:j+2])
                self.assertAlmostEqual(np.sum(m.body_mass[m.flex_vertbodyid[part]]),u.mass)
                height=u.height+u.thickness*.5+z["room"]["z"]+.00035
                np.testing.assert_allclose(v.flexvert_xpos[part,2],height)
            np.testing.assert_allclose(v.site("atcp").xpos,lc.room.motion.stowed()[0,:3],atol=1.e-8)

    def test_miss_stays_a_miss(self):
        c=expand(coupling())[0]
        z,p,i=lc.room.prepare(c)
        b,m,v,xml=lc.room.build(c,z,p)
        mon=lc.Monitor(b,m,v,lc.instruments.loop(b,m,v,z))
        a=lc.Pickup(mon,z,p)
        for t in np.arange(0,p.duration,.005):
            pairs=mon.sample(t,.005,a.allowed)
            a.sample(t,p.phase(round(t,6)),pairs)
        self.assertEqual(a.finish()["hold_mm"],0.)
        self.assertTrue({"acquire","pair","lift","release"}.issubset(mon.events))
