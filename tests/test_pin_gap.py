import unittest
import numpy as np

from robot.pin_law import Pin,configuration
from robot.seat_slack import Seated
from scripts.seat_trials import cases as seat_cases
from scripts import pin_gap as grid


class Gap(unittest.TestCase):
    def test_pin_curve(self):
        for k in ("t_04102020","u_40020222","u_13211121","u_22111111","t_31002022"):
            marks=np.array(list(map(int,k[2:])))
            signed=np.zeros((1,11))
            signed[:,4:6]=(marks[:2]-2.)/4.
            signed[:,6:10]=marks[2:6]-1.
            gap=22.5*marks[6:] if k[0]=="t" else 35.-12.5*marks[4:6]+10.*(marks[6:]-1)
            np.testing.assert_allclose(configuration(k)[0],gap,rtol=0.)
            signed[:,:2]=gap/22.5-1.
            q=Seated(dict(next(seat_cases()),fit="clear45"),signed)
            for mm in (.083,1.205,2.65):
                self.assertAlmostEqual(Pin(k).load(.001*mm),q.reaction(mm)[0],places=11)
        for bad in ("u_11000000","t_50000000","u_04300000","u_1222","t_1200000?"):
            self.assertRaises(ValueError,configuration,bad)

    def test_extreme_selection_and_interior(self):
        a=list(grid.interior())
        self.assertEqual(len(a),192)
        for x,y in zip(a[::2],a[1::2],strict=True):
            self.assertEqual(repr(x).replace("'t_","'u_"),repr(y))
            self.assertNotIn(x["shift_um"],grid.pin_phase.SHIFTS)
            self.assertEqual(x["jaw_tags"],"b")
        for rule in grid.RULES:
            z=grid.bounds(rule)
            self.assertEqual(len(z),16)
            self.assertEqual(len(set(grid.keys(rule))),12393)
            for group,t,edge,k,v in z:
                self.assertEqual(v,grid.prediction(k,t))
                self.assertTrue(group=="opposed" or grid.balanced(k))
            self.assertEqual(len(list(grid.cases(rule))),756)
            for x in a:
                k=x["series"]["cartridge"]
                self.assertNotIn((k,x["pulse"]),grid.selected(rule))
                configuration(k)
