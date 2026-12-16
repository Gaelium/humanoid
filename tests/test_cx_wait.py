"""No driver calls. Validate context selection and comparison boundaries."""
from unittest import TestCase
from cx import cuda_wait as wait, waitbench as study


class Scheduling(TestCase):
    def test_no_reconfiguration(self):
        self.assertEqual(wait.target(8, 0, "block"), 12)
        self.assertEqual(wait.target(8, 0, "auto"), 8)
        for args in [(0, 1, "block"), (4, 0, "auto"), (2, 0, "block"), (0, 0, "spin")]:
            with self.assertRaises(RuntimeError):
                wait.target(*args)
        wait.require_context(4, 12, 1)
        for args in [(4, 0, 1), (4, 4, 0), (0, 1, 1)]:
            with self.assertRaises(RuntimeError):
                wait.require_context(*args)

    def test_comparison(self):
        def sample(stage):
            policy = study.mode(stage)
            wall, cpu = (1., .9) if policy == "auto" else (1.25, .45)
            return dict(stage=stage, policy=dict(policy=policy), equivalent=True,
                        times=[dict(elapsed_s=wall, cpu_s=cpu, integrate_s=.8) for _ in range(study.REPS)])
        data = [sample(s) for s in study.STAGES]
        self.assertTrue(study.score(data)["retain"])
        with self.assertRaises(ValueError):
            study.score(data[:2])
        for stage in data[1:3]:
            for row in stage["times"]:
                row["elapsed_s"] += .001
        self.assertFalse(study.score(data)["retain"])
        data = [sample(s) for s in study.STAGES]
        data[2]["equivalent"] = False
        self.assertFalse(study.score(data)["retain"])
        data[3]["times"][0]["cpu_s"] = float("nan")
        with self.assertRaises(ValueError):
            study.score(data)
