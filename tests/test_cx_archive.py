"""Synthetic checks for the Phase 2 development comparison."""
import unittest

from cx import archive, reference, stats


def row(**changes):
    return dict(dict(run="one", task="bowl", seed=2, mode="E", cell="room", room="a"*64, valid=True,
                     robot_overlap_mm=0, executed=1, passed=1, screen_mm=2, peak_N=10), **changes)


class ArchiveTests(unittest.TestCase):
    def test_matching_and_gates(self):
        base = archive.unique([row()])
        for changes, want in (({}, "complete"), (dict(peak_N=10.001), "load"),
                              (dict(screen_mm=-.001), "predicted"), (dict(passed=False), "action"),
                              (dict(valid=False), "invalid"), (dict(robot_overlap_mm=.1), "robot_overlap"),
                              (dict(executed=0, passed=0, peak_N=None, screen_mm=None), "path")):
            item = row(**changes)
            self.assertEqual(archive.match(base, [item], preflight=True)[archive.key(item)]["stage"], want)
        for changes in (dict(peak_N=None), dict(screen_mm="nan"), dict(room="b"*64), dict(error="bad"),
                        dict(planned=1), dict(credited=0, stage="load"), dict(valid=None), dict(seed=5)):
            with self.assertRaises(ValueError):
                archive.match(base, [row(**changes)], preflight=True)
        with self.assertRaises(ValueError):
            archive.match(base, [row(), row()])

    def test_gate_preserves_failures(self):
        r = dict(claimed=True, placed=False, strict=False, declared="", kind="push_wait",
                 strict_events=["place"], delivered=False)
        self.assertTrue(archive.recovery_score(r)["silent"])
        for kind, right in (("removed", True), ("push_reach", False)):
            s = archive.recovery_score(dict(r, claimed=False, declared="absent", kind=kind))
            self.assertEqual(s["right"], right)
            self.assertFalse(s["placed"])
            self.assertFalse(s["silent"])
        with self.assertRaises(ValueError):
            archive.recovery_score(dict(r, strict=True))
        with self.assertRaises(ValueError):
            archive.recovery_score(dict(r, claimed=False))

    def test_stats(self):
        d = stats.paired([1, 0, 1, 0], [0, 1, 1, 1])
        self.assertEqual((d["new"], d["gains"], d["losses"], d["delta"]), (3, 2, 1, .25))
        self.assertLess(d["delta95"][0], .25)
        self.assertGreater(d["delta95"][1], .25)
        self.assertAlmostEqual(stats.wilson(0, 112)[1], .03316, places=4)
        self.assertLess(stats.discordant_interval(0, 0, 1500)[0], 0)
        with self.assertRaises(ValueError):
            stats.paired([0], [])
        with self.assertRaises(ValueError):
            stats.paired([1, 2], [0, 0])

    def test_allowlist_and_csv(self):
        with self.assertRaises(ValueError):
            reference.committed("unknown", "csv", {})
        with self.assertRaises(ValueError):
            reference.saved(".", "../outside", {})
        for a in (b"a,a\n1,2", b"a,b\n1", b"a,b\n1,2,3"):
            with self.assertRaises(ValueError):
                list(reference.records(a))


if __name__ == "__main__":
    unittest.main()
