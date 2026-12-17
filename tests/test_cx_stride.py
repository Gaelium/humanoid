import copy
import unittest
from unittest.mock import patch

from cx import stride


class CompleteClock(unittest.TestCase):
    def test_fixed_steps(self):
        self.assertEqual(stride.RATIOS,[7,5,5,7,5,3,3,5,3,2,2,3])
        for idx in range(12):
            self.assertEqual(stride.index("stride"+str(idx)),idx)
        for key in ("0","stride-1","stride01","stride12","stride1a"):
            with self.assertRaises(RuntimeError):
                stride.index(key)

    def test_unchanged_projection(self):
        row = stride.control(stride.read(stride.ROOT/stride.CONTROL))
        repeated = copy.deepcopy(row)
        repeated["tape"]["file"] = "other.npz"
        repeated["plans"][0]["wall_s"] += 1
        repeated["values"]["plan_cpu_s"] += 2
        self.assertEqual(stride.digest(row),stride.digest(repeated))
        for table,key in (("tape","sha256"),("binding","seed"),("values","strict"),("values","metrics")):
            altered = copy.deepcopy(row)
            altered[table][key] = None
            self.assertNotEqual(stride.digest(row),stride.digest(altered))
        repeated["plans"][0]["command"] = "wrong"
        self.assertNotEqual(stride.digest(row),stride.digest(repeated))

    def test_tier_is_paired_and_inclusive(self):
        rows = [dict(ratio=v,wall_s=w,elapsed_s=w+1,cpu_s=10,eligible=True,
                     files_sha256="f",projection="p")
                for v,w in zip(stride.RATIOS,(130,100,90,120))]
        self.assertTrue(stride.tier(rows,0)["eligible"])
        for modification in (dict(eligible=False),dict(wall_s=130),dict(elapsed_s=170)):
            other = copy.deepcopy(rows)
            other[1].update(modification)
            self.assertFalse(stride.tier(other,0)["eligible"])
        for modification in (dict(projection="x"),dict(ratio=7),dict(files_sha256="g")):
            other = copy.deepcopy(rows)
            other[1].update(modification)
            with self.assertRaises(RuntimeError):
                stride.tier(other,0)

    def test_closed_cannot_advance(self):
        with patch.object(stride,"report",return_value=dict(rows=[],advance=False)), \
             patch.object(stride.join,"launch") as launch:
            with self.assertRaises(RuntimeError):
                stride.launch("stride0")
            launch.assert_not_called()
