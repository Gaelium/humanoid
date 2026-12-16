"""Sensor evidence checks that do not require a Fable checkout."""
import unittest

from cxsense.audit import compare, score, unique, verify
from cxsense.stats import elapsed, paired, wilson


class AuditTests(unittest.TestCase):
    def setUp(self):
        self.key = ("bowl", "nominal", "A")
        self.base = {self.key: dict(seed=17, room="a"*64, image="b"*64, credited=1, run="old")}
        self.row = dict(task="bowl", cell="nominal", mode="A", room="a"*64, image="b"*64, seed="17",
                        executed="1", passed="1", screen_mm="8.00", events="", peak_N="11.124",
                        credited="0", old_run="old", old_credited="1", source="7"*12)

    def test_raw_is_insufficient(self):
        self.assertEqual(score(self.row), 0)
        self.assertEqual(score(dict(self.row, peak_N=10)), 1)
        self.assertEqual(score(dict(self.row, peak_N=1, screen_mm=-1)), 0)
        self.assertEqual(score(dict(self.row, task="cup", peak_N="")), 1)
        self.assertEqual(score(dict(self.row, passed=0, executed=0, peak_N="", events=["refused"])), 0)
        out = compare({self.key: self.row}, self.base)["A"]
        self.assertEqual([out[k] for k in ("before", "after", "raw", "gains", "losses")], [1, 0, 1, 0, 1])

    def test_reject_bad_metrics(self):
        for field, value in (("screen_mm", "nan"), ("events", "collision"), ("peak_N", "inf"),
                             ("executed", "yes"), ("peak_N", -1), ("peak_N", "")):
            with self.subTest(field=field), self.assertRaises(ValueError):
                score(dict(self.row, **{field: value}))

    def test_join_and_precision(self):
        verify({self.key: self.row}, self.base, "7"*64)
        for field, value in (("image", "c"*64), ("room", "bad"), ("seed", 18), ("credited", 1),
                             ("old_run", "wrong"), ("source", "7"), ("peak_N", 10)):
            with self.subTest(field=field), self.assertRaises(ValueError):
                verify({self.key: dict(self.row, **{field: value})}, self.base, "7"*64)
        with self.assertRaises(ValueError):
            verify({}, self.base, "7"*64)
        with self.assertRaises(ValueError):
            unique([self.row, self.row], ("task", "cell", "mode"))

    def test_paired_task_mix(self):
        a = {("cup", "room"): 0, ("bin", "room"): 1}
        b = {("cup", "room"): 1, ("bin", "room"): 0}
        self.assertEqual(paired(a, b)["task_mix95_pp"], [-100., 100.])
        self.assertEqual(paired(a, a)["task_mix95_pp"], [0., 0.])
        self.assertEqual(wilson(67, 75), [.8034, .9450])
        self.assertEqual(elapsed([2, 4, 8])["median"], 4.)
        with self.assertRaises(ValueError):
            elapsed([1, float("nan")])
        with self.assertRaises(ValueError):
            paired({}, b)
