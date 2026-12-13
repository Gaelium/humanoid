import unittest
from types import SimpleNamespace

import numpy as np

from robot import laundry_room,coupled_room,towel_turn as fold
from robot.run import expand
from scripts.towel_turn_trials import paired


class FreeFold(unittest.TestCase):
    def test_kinematics(self):
        for c in expand(paired(4)):
            z,p,a=laundry_room.prepare(c)
            self.assertTrue(a["executed"])
            self.assertEqual(z["camera_mount"],"right")
            self.assertEqual(p.names[-7:-3],list(fold.TRAVEL))
            i=p.names.index("Grip")
            self.assertEqual(set(p.grips[i:-3]),{"ab"})
            np.testing.assert_allclose(p.path.values[i:,0],.31,atol=1e-10)
            self.assertTrue(a["program"]["feasible"])
            self.assertGreater(a["program"]["reach_mm"],30)
            self.assertLess(a["program"]["speed_ratio"],1)
            self.assertAlmostEqual(p.path.values[-1,3]-p.path.values[-4,3],.094)

    def test_both_grids(self):
        for pitch in (4,2):
            c=expand(paired(pitch))[0]
            z,p,_=laundry_room.prepare(c)
            _,s,x,origin=coupled_room.textile(z,pitch)
            grid=fold.indices(s.vertices)
            flat=fold.shape(s,grid,x)
            self.assertIn("incomplete",fold.geometry_flags(flat))
            turn=x.copy()
            turn[turn[:,0]<0,2]+=.003
            turn[:,0]=abs(turn[:,0])
            result=fold.shape(s,grid,turn)
            self.assertEqual(fold.geometry_flags(result),[])
            self.assertTrue(result["useful_alignment"])
            self.assertAlmostEqual(result["projection"],.5,delta=.003)
            self.assertLess(result["p90_mm"],1.e-6)
            turn[:,2]*=-1.
            self.assertIn("ordering",fold.geometry_flags(fold.shape(s,grid,turn)))
            with self.assertRaises(ValueError):
                fold.indices(s.vertices[1:])

    def test_force_loss(self):
        a=np.full((504,2),.05)
        a[100:111,0]=0.
        self.assertTrue(fold.possession(a)["carry_ok"])
        a[111,0]=0.
        self.assertFalse(fold.possession(a)["carry_ok"])
        self.assertEqual(fold.possession(a)["loss_ms"],[60,0])
        a[::4,1]=0.
        self.assertEqual(fold.possession(a)["occupancy"][1],.75)

    def test_score_sampling(self):
        c=expand(paired(4))[0]
        z,p,_=laundry_room.prepare(c)
        _,s,x,origin=coupled_room.textile(z,4)
        flags={}
        t=SimpleNamespace(facets=[s],x=x+origin,origin=origin,p=p,tcp=[],forces=np.ones((2,4)),
                          release=p.path.t[p.names.index("Release")],mon=SimpleNamespace(flag=flags.__setitem__))
        record=fold.Record(t)
        for step in range(round(200*p.duration)):
            time=step/200
            record.sample(t,time,p.phase(time))
        stats=record.finish(t,dict(retreat_mm=96))
        self.assertFalse(stats["geometry_pass"])
        self.assertTrue(flags["ordering"])
        self.assertFalse(flags["transport"])
        self.assertFalse(flags["withdrawal"])
        self.assertEqual(len(stats["profiles"]),len(fold.LANDMARKS))
