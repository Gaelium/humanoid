import unittest
import numpy as np

from robot.pin_law import FITS,SORTED,Pin,CENTER,DAMPING
from robot.seat_slack import Seated
from robot.series import Spec
from scripts.seat_trials import cases
from scripts.pin_trials import cases as trials


class PinLaw(unittest.TestCase):
    def test_static_geometry_and_loading(self):
        for name,(gap,rate,mu,sgn) in {**{k:(*v,0.) for k,v in FITS.items()},**SORTED}.items():
            p=Pin(name)
            signs=np.zeros((1,11))
            signs[:,:2]=gap/22.5-1.
            signs[:,4:6]=round((rate-1.)/.1,10)
            signs[:,6:8]=sgn
            signs[:,8:10]=-sgn
            for direction in (-1.,0.,1.):
                signs[:,10]=direction*mu/.1
                q=Seated(dict(next(cases()),fit="clear45"),signs)
                np.testing.assert_allclose(q.start_force[0],[1000.*t.takeup for t in p.parts],atol=1.e-12)
                for mm in (0.,.03,.078,1.18,1.22,1.9,2.65):
                    for sign in (-1.,1.):
                        k=[None]*2
                        x=sign*.001*mm
                        u=sign*.004*direction
                        f=p.apply(x,u,k,0,1)
                        expected=0. if mm==0. else q.reaction(mm)[0]
                        self.assertAlmostEqual(f+DAMPING*u,-sign*expected,places=10)
                        work=sum(a*max(0.,abs(x)-part.takeup)/2. for a,part in zip(k,p.parts,strict=True))
                        self.assertAlmostEqual(work,expected,places=10)

    def test_inverse(self):
        self.assertEqual(CENTER.travel(0.),0.)
        for request in (1.07,2.3,4.,9.,20.,31.5,36.):
            distance=CENTER.travel(request)
            self.assertAlmostEqual(CENTER.load(distance),request,places=9)
            self.assertAlmostEqual(CENTER.travel(-request),-distance)
        self.assertRaises(ValueError,CENTER.travel,500.)
        self.assertRaises(ArithmeticError,CENTER.apply,.006,0.,[0.,0.],0,1)

    def test_selected_grid_and_limits(self):
        c=list(trials())
        self.assertEqual(len(c),416)
        self.assertEqual(sum(x["pulse"]==1.07 for x in c),104)
        self.assertEqual(len({repr(x) for x in c}),416)
        for d in c:
            Spec(**d["series"])
        for bad in (dict(cartridge="center",spring="middle"),dict(cartridge="other",spring="early"),
                    dict(pin_inverse=True,spring="early")):
            self.assertRaises(ValueError,Spec,plant='m1',**bad)

    def test_independent_errors_and_matched_endpoints(self):
        from scripts.pin_window import cases as window
        from robot.pin_law import Pin,configuration
        data=list(window())
        self.assertEqual(len(data),2048)
        keys={r["series"]["cartridge"] for r in data}
        self.assertEqual(len(keys),256)
        self.assertEqual(len({configuration(k) for k in keys}),256)
        for key,reference in [("w_00001100","opp_low"),("w_11110011","opp_high")]:
            self.assertEqual(configuration(key),configuration(reference))
            self.assertEqual(Pin(key).parts,Pin(reference).parts)
        for key in ("w_0001110x","w_1010","x_00000000",None):
            self.assertRaises(ValueError,configuration,key)
        for key in keys:
            gap,rate,mu,radii,takeup=configuration(key)
            for x,y in zip(gap,takeup,strict=True):
                self.assertTrue(x in (0.,10.,35.,45.))
            marks=np.array([int(v) for v in key[2:]])*2-1
            p=Pin(key)
            signed=np.zeros((1,11))
            signed[0,:2]=np.array(gap)/22.5-1.
            signed[0,4:6]=.5*marks[:2]
            signed[0,6:10]=marks[2:6]
            q=Seated(dict(next(cases()),fit="clear45"),signed)
            for mm in (.095,1.2,2.3):
                self.assertAlmostEqual(p.load(.001*mm),q.reaction(mm)[0],places=11)
