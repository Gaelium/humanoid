"""Clock-only fixtures for a proposed plate timestep check, without simulating a plate."""
from types import SimpleNamespace
import unittest

from cxsense.step_clock import GRIDS_NS, Grid, cadence


class GridTests(unittest.TestCase):
    def test_scaled_grip_and_poll_ticks(self):
        for ns, factor in zip(GRIDS_NS, (1, 2, 4), strict=True):
            grid = Grid(ns)
            self.assertEqual((grid.grip, grid.end), (54_000*factor, 60_800*factor))
            self.assertEqual((grid.stride, grid.factor, grid.dt), (20*factor, factor, .00025/factor))
            self.assertEqual(cadence(ns), dict(step_ns=ns, outer=20*factor, jaw=4*factor, slot=factor,
                                                apply=8*factor, readers={"a": 0, "b": factor}, jaw_apply=3*factor))

    def test_off_grid_and_unregistered(self):
        for bad in (0, -1, 100_000, 200_000, 500_000, 250_000., True):
            with self.assertRaises(ValueError):
                cadence(bad)
        self.assertEqual(cadence(50_000)["slot"], 5)
        with self.assertRaisesRegex(ValueError, "Unregistered"):
            Grid(50_000)
        for bad in (True, 125., -1):
            with self.assertRaises(ValueError):
                Grid(125_000).index(bad)

    def test_observed_schedule_validation(self):
        for ns in GRIDS_NS:
            grid = Grid(ns)
            wrist = dict(schedule="three", slot_us=250, apply_us=2000, reads=36_480,
                         order=["yaw", "pitch", "roll"])
            readers = {tag: SimpleNamespace(tick=grid.end, out={
                "bus": {"reads": 15_200, "writes": 15_200, "read_us": i*250, "apply_us": 750}
            }) for i, tag in enumerate("ab")}
            grid.buses(wrist, readers)
            with self.assertRaisesRegex(ValueError, "wrist"):
                grid.buses(dict(wrist, reads=36_479), readers)
            with self.assertRaisesRegex(ValueError, "both"):
                grid.buses(wrist, {"a": readers["a"]})
            readers["b"].out["bus"]["read_us"] = 0
            with self.assertRaisesRegex(ValueError, "series"):
                grid.buses(wrist, readers)


if __name__ == "__main__":
    unittest.main()
