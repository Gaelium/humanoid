import types
import unittest

from robot.park_hold import Hold,request
from scripts import park_request


class Parking(unittest.TestCase):
    def test_trajectory(self):
        self.assertEqual(request(1.07,18,30.),1.07)
        for target in park_request.LEVELS:
            path=[request(36.,target,.25-.005*k) for k in range(51)]
            self.assertEqual(path[0],36.)
            self.assertAlmostEqual(path[15],(36.+target)/2)
            self.assertTrue(all(target<=x<=36 for x in path))
            self.assertEqual(path,sorted(path,reverse=True))
            self.assertEqual(path[30:],[target]*21)

    def test_coverage(self):
        trials=list(park_request.trials())
        self.assertEqual(len(trials),24)
        for new,base in zip(trials[8:],trials[:8]*2,strict=True):
            self.assertEqual(new,dict(base,park_request=new["park_request"]))
        self.assertRaises(ValueError,park_request.choose,[])
        self.assertRaises(ValueError,lambda:list(park_request.repeat(None)))
        self.assertEqual(len(list(park_request.repeat(24))),192)

    def test_observer(self):
        box=types.SimpleNamespace
        contact=[0.,15.,15.,0.,.06,2.,0.]
        upper=box(a=[-36.],c=[-36.],force=-30.,theta=[1.])
        lower=box(a=[-36.],c=[-36.])
        mon=box(b=box(d=box(squeeze=36.)),pad_alias={},events={},
                audit=box(dt=.00025,tags=dict(b=upper,a=lower)))
        measurements={}
        button=[.002]
        h=Hold(mon,box(probe=lambda *args:contact),{},button,measurements,
               dict(tool="stick",probe_force=1.07,park_request=18))
        for i in range(1001,0,-1):
            if i==300:
                upper.a[0]=upper.c[0]=-18.
            h.observe(1.-i*.00025,1.)
        self.assertFalse(mon.events)
        out=measurements["hold"]
        self.assertEqual(out["first_change_ms"],-75.)
        self.assertEqual(out["last"][:3],[-.25,18.,36.])
        self.assertEqual(len(out["series"]),20)
        button[0]=0.
        h.observe(1.,1.)
        self.assertFalse(mon.events)
        self.assertEqual(out["ticks"],1000)
        contact[4]=.05
        lower.c[0]=0.
        h.observe(.99975,1.)
        self.assertEqual(set(mon.events),{"hold_contact","hold_button","hold_request"})
