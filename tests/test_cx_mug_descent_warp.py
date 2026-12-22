"""Warp on synthetic data and CPU only, against MuJoCo projection and exact ties."""
from importlib.util import find_spec
import os
import unittest

import numpy as np

from tests.test_cx_mug_descent import sample
from cx import mug_descent


@unittest.skipUnless(find_spec("warp") and os.environ.get("CUDA_VISIBLE_DEVICES")=="",
                     "Use the isolated Warp environment with CUDA hidden")
class Projection(unittest.TestCase):
    def test_cpu_warp_against_native(self):
        self.assertEqual(os.environ.get("CUDA_VISIBLE_DEVICES"),"")
        from cx.mug_descent_warp import project
        _,_,y,now,late,_,expected,_ = sample()
        z,p = project(y,now,late,"cpu")
        np.testing.assert_array_equal(p,expected[1])
        rng = np.random.default_rng(610420)
        y = rng.uniform(-1.,1.,size=(913,25))
        y[:,3:7] /= np.linalg.norm(y[:,3:7],axis=1)[:,None]
        y[::2,3:7] *= -1.0001
        now,late = np.arange(457),np.arange(457,913)
        z,p = project(y,now,late,"cpu")
        independent = mug_descent.heights(y)
        delta = independent[now[1:]]-independent[late]
        np.testing.assert_allclose(z,independent,rtol=0.,atol=1.e-8)
        np.testing.assert_allclose(p[:,0],delta,rtol=0.,atol=1.e-8)
        np.testing.assert_array_equal(p[:,1],np.sign(delta)*(abs(delta)>.25))
        for bad in (-1,913):
            late[0] = bad
            with self.assertRaises(RuntimeError):
                project(y,now,late,"cpu")
