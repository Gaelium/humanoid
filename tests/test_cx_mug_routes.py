"""Kinematic planning keeps one branch through entry, every carry leg and exit."""
import unittest
import numpy as np

from cx import mug_routes as routes, route_control as control


class Angles:
    @staticmethod
    def wrap(angle):
        return (angle+np.pi)%(2*np.pi)-np.pi


def fixture():
    points = np.zeros((6,6))
    points[:,0] = np.arange(6)*.004
    a,b,_,d,e,f = points
    # The second carry has an intermediate waypoint.
    proposal = (.3,([[a,b]],[[b,e],[b,d,e],[b,e]],[[e,f]]))
    data = routes.pack(Angles,[proposal,proposal])
    data["geometry"] = np.zeros((2,17))
    data["weight"] = np.ones(6)
    ref = dict(joints=np.zeros((4,len(data["stations"]),6)),minimum=np.ones((4,len(data["counts"]))))
    return data,ref


class OrderedPaths(unittest.TestCase):
    def test_every_leg_and_duplicate_endpoints(self):
        a,r = fixture()
        control.validate(a)
        r["minimum"][0,1] = -1.e-11
        r["minimum"][0,3] = -.02
        v = control.reduce(a,r)
        self.assertEqual(v["paths"][0,:5].tolist(),[1,0,0,1,1])
        self.assertEqual(v["picked"][0,:3].tolist(),[0,3,4])
        self.assertEqual(control.outcomes(v["picked"])["path_ids"],[0,3,4])

    def test_wrap_and_branch_jump(self):
        a,r = fixture()
        r["joints"][:,0,3] = np.pi-.001
        r["joints"][:,1:3,3] = -np.pi+.001
        r["joints"][1,4,1] = .045
        v = control.reduce(a,r)
        self.assertAlmostEqual(v["jump"][0,0],.002)
        self.assertTrue(v["valid"][0].all())
        self.assertEqual(v["valid"][1,1],0)
        line = routes.stations(Angles,np.r_[0.,0.,0.,np.pi-.01,0.,0.],
                               np.r_[0.,0.,0.,-np.pi+.01,0.,0.],.3)
        self.assertEqual(line.shape,(3,7))
        self.assertAlmostEqual(line[-1,3]-line[0,3],.02)

    def test_no_splicing_branches(self):
        mixed = np.array([[0,1,-1], [0,-1,4], [-1,1,4], [-1,-1,-1]],np.int32)
        self.assertEqual(control.outcomes(mixed)["complete_options"],0)
        self.assertIsNone(control.outcomes(mixed)["selected"])
        both = np.column_stack((mixed,np.ones_like(mixed)))
        self.assertEqual(control.outcomes(both)["selected"],4)

    def test_empty_or_redirected_segment(self):
        pick,put = np.zeros(6),np.ones(6)
        with self.assertRaises(RuntimeError):
            routes.pack(Angles,[(.3,([[pick,pick]],[[put,put]],[[put,pick]]))])
        for key in ("segments","groups"):
            a,_ = fixture()
            a[key][1] = 0
            with self.assertRaises(RuntimeError):
                control.validate(a)
        a,_ = fixture()
        a["stations"][1,0] = np.nan
        with self.assertRaises(RuntimeError):
            control.validate(a)
