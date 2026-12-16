"""Selection and clock conditions, independent of the physical runs."""
from unittest import TestCase
from collections import Counter

from cx import fast_rooms as fast


class MotionPair(TestCase):
    def test_schedule_is_the_fixed_submatrix(self):
        sample = fast.schedule()
        self.assertEqual(len(sample),56)
        for control,tag in fast.TAGS.items():
            part = [v for k,v in sample.items() if k.startswith(tag+"-")]
            self.assertEqual([flag for job,flag in part],[True,False]*14)
            self.assertTrue(all(j.variant==control and j.modes==("E",) for j,_ in part))
            self.assertEqual(Counter(j.case["task"] for j,_ in part),
                             {t:4 for t in fast.plan_bench.FAMILIES})

    def test_extra_null_and_state_are_not_lost(self):
        left = dict(plan_s=.7, sim_s=4., metrics=dict(initial="A",final="Z"), event_s=None)
        right = dict(left,plan_s=.9, sim_s=2.)
        self.assertFalse(fast.different(left,right,fast.OMIT))
        right["metrics"] = dict(initial="A",final="B")
        del right["event_s"]
        self.assertEqual(fast.different(left,right,fast.OMIT),["event_s","metrics"])
        with self.assertRaises(ValueError):
            fast.validate_tape(dict(executed=False),dict(file="wrong.npz"))

    def test_require_time_and_coverage_for_each_machine(self):
        rows = [dict(key=str(i),task=str(i%7),original=2.,current=1.,
                     reference=dict(wall=2.,cpu=.5),candidate=dict(wall=1.,cpu=.25),executed=1,credited=1,
                     stage="complete",contact=False,available=True,differences=[],control_diff=[],repeat_diff=[])
                for i in range(28)]
        result = fast.summary(rows)
        self.assertTrue(result["advance"])
        self.assertEqual(result["matched_cpu"]["speedup"],2.)
        self.assertEqual(result["wall_minus_cpu_s"],dict(base=42.,variant=21.))
        self.assertFalse(fast.summary(rows[:4])["advance"])
        for change in (dict(available=False),dict(current=3.1),dict(candidate=dict(wall=3.1,cpu=.1)),
                       dict(differences=["metrics"]),dict(control_diff=["rng"]),dict(repeat_diff=["checks"])):
            self.assertFalse(fast.summary([dict(rows[0],**change),*rows[1:]])["advance"])
        same = fast.summary([dict(r,candidate=dict(wall=2.,cpu=.1)) for r in rows])
        self.assertGreater(same["matched_cpu"]["speedup"],4.9)
        self.assertFalse(same["advance"])
