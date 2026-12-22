from unittest import TestCase
from itertools import product
import numpy as np
from cx import arc_bound


def rotations(t):
    c,s = np.cos(t),np.sin(t)
    return np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])


class Arc(TestCase):
    def test_rotation_is_not_a_straight_line(self):
        # A point facing a plane at x=1 comes closer between symmetric angle endpoints.
        t = .35
        g = 1.-np.cos(t)
        ends = np.array([[g],[g]])
        lower = arc_bound.separation(ends,np.array([[2*np.sin(t)]]),np.array([[2*t]]),np.array([2*t]))
        self.assertLess(lower[0,0],0.)
        self.assertGreaterEqual(lower[0,0],g-t)

    def test_curved_point_with_cancelling_endpoint_translation(self):
        # Counteracting linear translation makes the endpoints coincide near a wall.
        t = .125
        gap = 1.-np.cos(t)
        angle = np.array([2*t])
        speed = np.array([[2*t+2*np.sin(t)]])
        x = arc_bound.separation(np.array([[gap],[gap]]),np.zeros((1,1)),speed,angle)
        self.assertLessEqual(x[0,0],0.)
        self.assertGreater(x[0,0],gap-.5*speed[0,0])
        negative = -np.ones((2,1))
        self.assertEqual(arc_bound.separation(negative,np.zeros((1,1)),speed,angle)[0,0],-1.-.5*speed[0,0])

    def test_two_rotating_boxes_and_axial_capsule(self):
        p = np.zeros((2,3,4,3))
        p[0,:,1:] = rotations(.1)
        p[1,:,1:] = rotations(-.2)
        p[1,:,0] = [.03,-.01,.02]
        size = np.array([[.01,.05,.02],[.02,.03,.05],[.02,.22,0.]])
        d = dict(pose=p,size=size,first=[0],second=[1],panel=[1],capsule=[2])
        v = arc_bound.chords(d)
        for i in range(2):
            def length(c):
                c = np.array(c)*size[i]
                return np.linalg.norm(p[1,i,0]+c@(p[1,i,1:]-p[0,i,1:]))
            self.assertAlmostEqual(v[0,i],max(map(length,product([-1.,1.],repeat=3))))
        self.assertAlmostEqual(v[0,2],np.linalg.norm(p[1,2,0]))
        d["first"] = [2]
        with self.assertRaises(RuntimeError):
            arc_bound.chords(d)

    def test_constant_root_rotation_and_angular_sum(self):
        q = np.zeros((3,9))
        q[:,3] = 1.
        joints = np.array([[0,0],[2,7],[3,8]])
        self.assertEqual(arc_bound.hinges(joints,q).tolist(),[0.]*8+[1.])
        q[1,6] = 1.e-9
        with self.assertRaises(RuntimeError):
            arc_bound.hinges(joints,q)
