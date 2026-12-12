"""Projection, geometry and provenance of the unassisted spreading starts."""
import unittest
import numpy as np

from robot.loose import start,project,state,check
from robot.textile import rectangle
from scripts.loose_drop import settings,starts


class LooseShape(unittest.TestCase):
    def test_sheet(self):
        c=settings()
        sheet=rectangle(c["mesh"],c["size"])
        fine=rectangle([49,65],c["size"])
        self.assertEqual(len(starts()),12)
        for params in starts():
            a=c|params
            x=start(sheet,a)
            self.assertAlmostEqual(x[:,2].min(),.0095)
            self.assertLess(abs(sheet.strain(x)).max(),.05)
            self.assertLess(project(x,sheet),.90)
            z=start(fine,a).reshape(49,65,3)[::2,::2].reshape(-1,3)
            np.testing.assert_allclose(x-x[0],z-z[0],atol=1e-12)
            np.testing.assert_array_equal(x,start(sheet,a))

    def test_flat_reject(self):
        c=settings()
        sheet=rectangle(c["mesh"],c["size"])
        x=sheet.vertices+[0.,0.,.0015]
        m=state(x,sheet,c,np.zeros_like(x))
        self.assertEqual(m["coverage"],1.)
        self.assertEqual(check(m,c),["coverage","width","flat"])

    def test_global_overfold(self):
        from scripts.bent_drop import starts as overlaps
        c=settings()
        sheet=rectangle(c["mesh"],c["size"])
        for row in overlaps():
            x=start(sheet,c|row)
            y=start(sheet,c|dict(row,flip=not row["flip"]))
            np.testing.assert_allclose(x[:,:2],y[:,:2])
            self.assertAlmostEqual(np.ptp(x[:,2]),.06)
            self.assertAlmostEqual(x[:,2].min(),.0095)
            self.assertLess(abs(sheet.strain(x)).max(),.05)
            self.assertLess(project(x,sheet),.60)
            self.assertLess(np.diff(x[:33,1]).min(),0.)
