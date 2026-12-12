import unittest

import numpy as np
from robot.sheetfilm import triangles,block,camera,projection,TEXTILE
from robot.textile import rectangle


class Unsmoothed(unittest.TestCase):
    def test_uses_current_vertices(self):
        sheet=rectangle((9,5),(.48,.36))
        x=sheet.vertices.copy()
        x[:,2]=.1*np.sin(50*x[:,0])
        a=triangles(x,sheet.triangles,TEXTILE,sheet.vertices)
        np.testing.assert_allclose(a[:,:3],x[sheet.triangles.ravel()],atol=1e-7)
        np.testing.assert_allclose(np.linalg.norm(a[:,3:6],axis=1),1,atol=1e-6)
        self.assertEqual(a.shape,(3*len(sheet.triangles),15))
        self.assertEqual(block((0,0,0,.1,.1,.02)).shape,(36,15))

    def test_camera_scale(self):
        p=[.34,-.108,0.]
        for az in [0,75,180,270]:
            for alt in [2,20,90]:
                m=projection(*camera(p,az,alt,.4),aspect=1.5)
                np.testing.assert_allclose(m@np.r_[p,1],[0,0,0,1],atol=1.e-10)
                np.testing.assert_allclose(np.linalg.norm(m[:2,:3],axis=1),[2/.6,2/.4])
