from unittest import TestCase
import numpy as np

from cx import box_planes,box_long
from cx.box_native import BAND


class FacePrepass(TestCase):
    def test_binds_typed_geometry(self):
        pos = np.zeros((3,3))
        args = [lambda *args:0,np.array([0]),np.array([1]),np.ones((3,3)),
                np.ones(3),pos,np.tile(np.eye(3).reshape(9),(3,1)),BAND]
        get = box_planes.select(*args)
        self.assertEqual(get(pos).shape,(0,))
        with self.assertRaises(RuntimeError):
            get(pos.copy())
        for index,value in ((1,np.array([-1])),(1,np.array([.1])),(2,np.array([3])),
                            (3,np.ones((3,2))),(3,np.ones((3,3),np.float32)),
                            (4,np.full(3,np.nan)),(5,pos.T),(6,np.zeros((3,8))),(7,-.12)):
            invalid = list(args)
            invalid[index] = value
            with self.assertRaises(RuntimeError):
                box_planes.select(*invalid)
        pos[0,0] = np.inf
        with self.assertRaises(RuntimeError):
            get(pos)

    def test_aggregate_requires_every_hash_and_equal_counts(self):
        rows = [dict(kept=10,frames=64,ordered_hash="one",cpu_us_checked=4.,cpu_us_native=6.+2*(i%2))
                for i in range(box_long.PASSES)]
        self.assertEqual(box_long.pooled(rows)["cpu_ratio"],7./4.)
        with self.assertRaises(RuntimeError):
            box_long.pooled(rows[:-1])
        rows[-1]["ordered_hash"] = "two"
        with self.assertRaises(RuntimeError):
            box_long.pooled(rows)
