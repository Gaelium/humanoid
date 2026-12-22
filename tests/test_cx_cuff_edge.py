import unittest
import numpy as np

from cx.cuff_edge import supported


class Support(unittest.TestCase):
    def test_free_edge_and_sign(self):
        top = dict(yaw=0., size=[.2,.1], center=[.1,0.])
        base = dict(yaw=0., size=[.08,.06], center=[0.,0.])
        uv = np.array([[0.,0.], [0.,-30.], [43.,0.], [0.,35.]])
        expected = np.array([30.,0.,-3.,-5.])
        np.testing.assert_allclose(supported(top,base,uv),expected,atol=1.e-12)
        moved = dict(top, yaw=np.pi/2, center=[.3,.4])
        support = dict(base, yaw=np.pi/2, center=[.3,.3])
        np.testing.assert_allclose(supported(moved,support,uv),expected,atol=1.e-12)

    def test_relative_rotation(self):
        top = dict(yaw=np.pi/2, size=[.22,.1], center=[0.,.11])
        middle = dict(yaw=0., size=[.02,.4], center=[.003,0.])
        actual = supported(top,middle,np.array([[0.,6.],[0.,9.],[0.,-3.]]))
        np.testing.assert_allclose(actual,[1.,-2.,10.],atol=1.e-12)
