import unittest
import numpy as np
from robot.run import expand
from robot.stand import build
from robot.pad_shape import aliases,solid,STEP,STRIP
from scripts.step_trials import rigid,outboard,spread


class Stepped(unittest.TestCase):
    def test_matching_widths(self):
        a,b=expand(rigid(True)),expand(rigid(False))
        full=expand(outboard())[:60]
        self.assertEqual(a,[dict(c,shoe_span=.044)for c in full])
        self.assertEqual(b,[dict(c,shoe="stepped")for c in full])
        self.assertEqual(len(spread([.078,.087,.096])),10)
        for i in (0,9,15):
            _,old,*_=build(full[i])
            _,new,*_=build(b[i])
            np.testing.assert_allclose(old.body_mass,new.body_mass)
            ids=aliases(new)
            self.assertEqual(len(ids),8)
            for key in ("al","ar","bl","br"):
                pad,strip,nose=[new.geom(key+k) for k in ("pad","strip","nose")]
                self.assertAlmostEqual(pad.size[2]*2,.104)
                self.assertAlmostEqual(strip.size[2]*2,STRIP)
                self.assertAlmostEqual(nose.size[1]*2,STRIP)
                self.assertAlmostEqual(pad.pos[0]+pad.size[0],strip.pos[0]-strip.size[0])
                self.assertAlmostEqual(nose.pos[0],strip.pos[0]+strip.size[0])
                self.assertAlmostEqual(nose.pos[0]+nose.size[0]-.12,.029)
                self.assertEqual(ids[strip.id],pad.id)
                self.assertEqual(ids[nose.id],pad.id)
        points,faces=solid("round",STRIP,True)
        self.assertAlmostEqual(np.ptp(points[:,0]),STEP)
        self.assertAlmostEqual(np.ptp(points[:,2]),STRIP)
        self.assertEqual(len(faces),2*len(points)-4)
