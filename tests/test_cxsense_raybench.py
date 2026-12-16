"""Host-side geometry and analysis tests. No simulator, GPU or external fixtures."""
from copy import deepcopy
import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import optics, raybench, raygeometry as geometry
from robot import depth


class Shapes(unittest.TestCase):
    def test_guard_precedes_warp_import(self):
        with patch.dict(os.environ, {"CX_GPU_GUARDED": "0"}):
            with self.assertRaisesRegex(RuntimeError, "cx.device"):
                geometry.device()

    def test_local_bounds_and_rotation(self):
        k = np.array([geometry.TYPES[name] for name in geometry.GEOMS])
        size = np.tile([.10, .20, .30], (6, 1))
        bounds = geometry.half_size(k, size)
        np.testing.assert_allclose(bounds, [[.10, .20, 0.], [.10, .10, .10], [.10, .10, .30],
                                            [.10, .20, .30], [.10, .10, .20], [.10, .20, .30]])
        spin = np.tile(np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]]), (6, 1, 1))
        pos = np.ones((6, 3))
        lo, hi = geometry.boxes(k, size, pos, spin)
        self.assertEqual(lo.dtype, np.float32)
        self.assertTrue(np.all(lo < pos-bounds[:, ::-1]))
        self.assertTrue(np.all(hi > pos+bounds[:, ::-1]))
        with self.assertRaisesRegex(ValueError, "Unsupported"):
            geometry.half_size(k+23, size)
        size[0, 0] = 0.
        with self.assertRaisesRegex(ValueError, "Infinite"):
            geometry.half_size(k, size)

    def test_material_visibility_and_unsupported_flex(self):
        m = SimpleNamespace(geom_rgba=np.ones((4, 4)), geom_matid=np.array([-1, -1, 0, 1]),
                            mat_rgba=np.ones((2, 4)))
        m.geom_rgba[[1, 3], 3] = 0.
        m.mat_rgba[0, 3] = 0.
        self.assertEqual(geometry.visible(m).tolist(), [0, 3])
        m.nflex = 1
        with self.assertRaises(ValueError):
            geometry.visible(m)


class SensorTests(unittest.TestCase):
    def test_noise_matches_original_sensor_on_identical_mock_rays(self):
        seed = 715
        sensor, _ = geometry.source(seed)
        d = np.linspace(.18, 3.6, len(sensor.vec))
        d[::17] = -1.
        def fake_multi(*args):
            args[8][:] = d
        for slot in ("R", "R2"):
            with patch.object(depth.mj, "mj_multiRay", side_effect=fake_multi):
                original = optics.observe(None, None, seed, slot, "nominal")
            new = geometry.exposure(sensor, d, seed, slot, "nominal")
            self.assertEqual(original.digest, new.digest)
        for mode in ("dusk", "glare", "drift"):
            with patch.object(optics, "_cast", return_value=(d.copy(), None)):
                original = optics.observe(None, None, seed, "R2", mode)
            new = geometry.exposure(sensor, d, seed, "R2", mode)
            self.assertEqual(original.digest, new.digest)
        with self.assertRaises(ValueError):
            geometry.exposure(sensor, d, seed, "L", "nominal")

    def test_depth_domain_and_article_disagreements(self):
        a = geometry.Cast(np.array([1., 1., 2., 3., .28, -1.]), np.array([1, 2, 2, 1, 2, -1], np.int32))
        b = geometry.Cast(np.array([1., 1.000002, -1., 3.8, -1., -1.]), np.array([2, 0, -1, 1, -1, -1], np.int32))
        for item in (a, b):
            item.check(6, 3)
        c = SimpleNamespace(cos=np.ones(6))
        diff = raybench.compare(c, np.array([False, False, True]), a, b)
        self.assertEqual((diff["cpu_valid"], diff["gpu_valid"]), (3, 2))
        self.assertEqual(diff["different_mask"], 1)
        self.assertEqual(diff["different_article"], 2)
        self.assertEqual(diff["outside"], 1)
        self.assertAlmostEqual(diff["max_m"], .000002)
        with self.assertRaises(ValueError):
            geometry.Cast(a.distance, b.geometry).check(6, 3)


class GateTests(unittest.TestCase):
    def test_cross_version_and_same_version_are_distinct(self):
        value = dict(cpu_original=0, gpu_original=0, different=0, validity=0)
        c = dict(rays=30, cpu_valid=25, gpu_valid=25, different_mask=0, outside=0,
                 different_article=0, different_label=1, max_m=1.e-11, repeat=True,
                 build_ns=1, model_match=True, state_match=True, images=dict(initial=value))
        accepted = raybench.summarize([c], [dict(same=True)], True)
        self.assertTrue(accepted["retain"])
        self.assertEqual(accepted["label_errors"], 1)
        for field in ("different_article", "outside", "different_mask"):
            self.assertFalse(raybench.summarize([dict(c, **{field: 1})], [dict(same=True)], True)["retain"])
        self.assertFalse(raybench.summarize([dict(c, repeat=False)], [dict(same=True)], True)["retain"])
        self.assertFalse(raybench.summarize([c], [dict(same=True)], False)["retain"])
        old = deepcopy(c)
        old["images"]["initial"].update(cpu_original=47, gpu_original=47)
        out = raybench.summarize([old], [dict(same=True)], True)
        self.assertTrue(out["same_version"])
        self.assertFalse(out["same_archive"])
        self.assertFalse(out["retain"])

    def test_unique_exposures_and_timing(self):
        flat = [name for group in raybench.CASTS.values() for name in group]
        self.assertCountEqual(flat, ("initial", *raybench.SECOND))
        self.assertEqual(len(flat), len(set(flat)))
        self.assertEqual(len(flat), 8)
        self.assertNotIn("outage", flat)
        data = dict(cpu_ns=20_000_000, gpu_ns=10_000_000)
        rows = [dict(task=t, casts=dict.fromkeys(raybench.CASTS, data))
                for t in raybench.refresh.TASKS for _ in range(5)]
        times = raybench.timing(rows)
        self.assertTrue(times["latency_gate"])
        self.assertEqual(times["cuda_faster"], 200)
        self.assertEqual(times["mean_task_saving_ms"], 10.)
        data.update(gpu_ns=10_100_000)
        self.assertFalse(raybench.timing(rows)["latency_gate"])


if __name__ == "__main__":
    unittest.main()
