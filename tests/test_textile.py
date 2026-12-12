import unittest
import numpy as np

from robot.textile import Sheet,rectangle,resample,probes,table,signed_box_distances


class Textile(unittest.TestCase):
    def test_mesh_conservation(self):
        for scale in (1,2,4,8):
            a=rectangle((12*scale+1,9*scale+1),(.48,.36))
            self.assertAlmostEqual(a.area,.48*.36)
            self.assertAlmostEqual(a.mass_fraction.sum(),1.)
            tri=a.vertices[a.triangles]
            self.assertTrue((np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])[:,2]>0).all())
            np.testing.assert_allclose(a.strain(a.vertices*1.05),.05)
            self.assertAlmostEqual(a.h,.04/scale)

    def test_remesh(self):
        a=rectangle((4,3),(.42,.297)).vertices.reshape(4,3,3)
        b=resample(a,(25,17))
        np.testing.assert_allclose(b[::8,::8],a)
        np.testing.assert_allclose(probes(a.reshape(-1,3),(4,3),.1485,.297),a[0,[0,2]])

    def test_physical_reliefs(self):
        p=np.array([[.32,.108,0.],[.32,0,-.004]])
        np.testing.assert_allclose(signed_box_distances(p,table()),[.06,-.004])
        np.testing.assert_allclose(signed_box_distances(p,table(0)),[0,-.004])
        with self.assertRaises(ValueError):
            table(.24)
        with self.assertRaises(ValueError):
            Sheet(np.ones((3,3)),[[0,1,2]])
