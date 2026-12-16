"""Paired foreground accounting and physically valid region contracts."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

import numpy as np

from cxsense import frontbench as bench, front_cases as source
from robot import depth


def row(i, ordinary="pass", insertion="changed", valid=True, visible=True, near=True):
    states = {"moving": {"M": dict(result=ordinary), "Q": dict(result="pass")},
              "can": {"M": dict(result="changed"), "Q": dict(result=insertion)}}
    return dict(index=i, profile="nominal", phase="Reach", decisions=states,
                fixtures={"can": dict(valid=valid, visible=visible, near=valid and near)})


class Registration(unittest.TestCase):
    def test_dense_control_and_sparse_optical_challenge(self):
        phase = np.array(["start"]+["Approach"]*25+["wait"]*4+["Reach"]*63)
        groups = list(source.jobs(phase).values())
        self.assertEqual(len(groups), 24+62+32)
        self.assertEqual(sum(x[3] for x in groups), 64)
        self.assertEqual(sum(x[4] for x in groups), 8)
        for _, p, i, _, _ in groups:
            self.assertEqual(tuple(phase[i-1:i+1]), (p, p))
        self.assertEqual(len(source.TALL), 4)
        self.assertNotIn("low", source.TALL)

    def test_measured_scale_and_seeded_dropout_are_preserved(self):
        camera = depth.Camera((0., 0., 1.), (1., 0., 1.), 40, 24, 35.)
        sensor = SimpleNamespace(cam=camera, cos=np.ones(40*24), drop=.2, noise=0.)
        d = np.ones(40*24)
        original = source.picture(sensor, d, 182, 42, "nominal").image
        scaled = source.picture(sensor, d, 182, 42, "drift").image
        self.assertGreater((original == 0).sum(), 0)
        np.testing.assert_array_equal(original == 0, scaled == 0)
        self.assertTrue((scaled[scaled > 0] == 1005).all())
        with self.assertRaises(ValueError):
            source.picture(sensor, d, 182, 42, "unseen")


class Accounting(unittest.TestCase):
    def test_consecutive_false_stops_and_delay_cost(self):
        rows = [row(i, answer) for i, answer in enumerate(("pass", "changed", "unknown", "pass", "changed"))]
        summary = bench.ordinary(rows, "M", continuous=True)
        self.assertEqual(summary, dict(n=5, alarms=2, unknown=1, pauses=3, bursts=2, longest=2,
                                       nominal_ms=250, one_extra_ms=100, four_extra_ms=400))
        self.assertNotIn("bursts", bench.ordinary(rows, "M"))
        del rows[2]
        with self.assertRaisesRegex(ValueError, "Discontinuous"):
            bench.ordinary(rows, "M", continuous=True)
        rows[0]["phase"] = "Approach"
        with self.assertRaisesRegex(ValueError, "separate"):
            bench.ordinary(rows, "M")

    def test_excluded_events_never_contribute_to_physical_results(self):
        events = [row(1, "changed"), row(2, insertion="pass"),
                  row(3, valid=False, insertion="pass"), row(4, visible=False, near=False)]
        result = bench.insertion(events, ["can"])
        self.assertEqual((result["physical"], result["excluded"], result["visible"]), (3, 1, 2))
        self.assertEqual(result["new_misses"], 1)
        self.assertEqual((result["gains"], result["losses"]), (1, 1))
        self.assertEqual(result["Q"], dict(changed=2, unknown=0, passed=1, attributed=1))
        close = bench.insertion(events, ["can"], True)
        self.assertEqual(close["physical"], 2)
        self.assertEqual(close["Q"], dict(changed=1, unknown=0, passed=1, attributed=1))
        valid = deepcopy(events)
        valid.pop(2)
        result["excluded"] -= 1
        self.assertEqual(result, bench.insertion(valid, ["can"]))


if __name__ == "__main__":
    unittest.main()
