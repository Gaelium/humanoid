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

    def test_phase_changes_only_the_diagonal_in_each_cell(self):
        from robot.quadrature import samples
        from robot.patch_audit import cartesian,keys
        for shape,order in [((25,19),2),((25,19),4),((49,37),2)]:
            a=rectangle(shape,(.24,.18))
            b=rectangle(shape,(.24,.18),"shifted")
            np.testing.assert_array_equal(a.vertices,b.vertices)
            self.assertNotEqual(a.hash(),b.hash())
            self.assertEqual(a.area,b.area)
            self.assertAlmostEqual(b.mass_fraction.sum(),1.)
            self.assertFalse(np.allclose(a.mass_fraction,b.mass_fraction))
            edges=lambda t: {tuple(e) for e in t.edges}
            shared=edges(a)&edges(b)
            nx,ny=shape
            self.assertEqual(len(shared),nx*(ny-1)+(nx-1)*ny)
            self.assertEqual({v-u for u,v in shared},{1,ny})
            disjoint=edges(a)^edges(b)
            for i in range(nx-1):
                for j in range(ny-1):
                    k=i*ny+j
                    self.assertIn((k,k+ny+1),disjoint)
                    self.assertIn((k+1,k+ny),disjoint)
            def positions(t):
                ids,w,_=samples(t,order)
                p=t.vertices[t.triangles]
                self.assertTrue((np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])[:,2]>0).all())
                return np.sort(keys(cartesian(t.vertices,ids,w)))
            np.testing.assert_array_equal(positions(a),positions(b))
        with self.assertRaises(ValueError):
            rectangle(shape,(.24,.18),"invalid")

    def test_physical_reliefs(self):
        p=np.array([[.32,.108,0.],[.32,0,-.004]])
        np.testing.assert_allclose(signed_box_distances(p,table()),[.06,-.004])
        np.testing.assert_allclose(signed_box_distances(p,table(0)),[0,-.004])
        with self.assertRaises(ValueError):
            table(.24)
        with self.assertRaises(ValueError):
            Sheet(np.ones((3,3)),[[0,1,2]])
