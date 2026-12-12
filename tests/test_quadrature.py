import unittest
import numpy as np

from robot.textile import rectangle
from robot.quadrature import samples


class Coverage(unittest.TestCase):
    def test_volume_and_first_moment(self):
        for nx,ny in [(7,5),(4,3)]:
            s=rectangle([nx,ny],[.120,.080])
            for order in (1,2,3,4,5,6):
                ids,w,area=samples(s,order)
                self.assertEqual(len(area),(1+(nx-1)*order)*(1+(ny-1)*order))
                self.assertGreater(area.min(),0.)
                points=(s.vertices[ids]*w[:,:,None]).sum(axis=1)
                np.testing.assert_allclose(w.sum(axis=1),1.)
                np.testing.assert_allclose(area@points/s.area,[.06,.04,0.],atol=1e-10)
                assignment=np.bincount(ids.ravel(),(area[:,None]*w).ravel())
                np.testing.assert_allclose(assignment/s.area,s.mass_fraction,atol=1.e-9)
