import multiprocessing as mp
import tempfile
import unittest
from unittest.mock import patch

from robot.storage import Budget, GB, permitted, policy


def reserve_worker(root, ready, release):
    with Budget(root).reserve(55*GB):
        ready.set()
        release.wait(10)


class StorageTest(unittest.TestCase):
    def test_thresholds(self):
        self.assertEqual([policy(n*GB) for n in (79, 80, 90, 100)],
                         ["normal", "reduce", "essential-only", "pause"])
        for n, types in [(79, "obe"), (80, "be"), (90, "e"), (100, "")]:
            for kind in ["optional", "bulk", "essential"]:
                self.assertEqual(permitted(n*GB, kind), kind[0] in types)

    def test_reservations(self):
        with tempfile.TemporaryDirectory() as path:
            b = Budget(path)
            self.assertGreater(b.update()["actual"], 0)
            with patch.object(Budget, "measure", return_value=({"x": GB},
                       {str(b.root.stat().st_dev): 200*GB})):
                ready, release = mp.Event(), mp.Event()
                process = mp.Process(target=reserve_worker, args=(path, ready, release))
                process.start()
                try:
                    self.assertTrue(ready.wait(5))
                    with self.assertRaises(OSError), b.reserve(35*GB):
                        self.fail()
                    with b.reserve(35*GB, "essential") as check:
                        self.assertEqual(check()["projected"], 91*GB)
                finally:
                    release.set()
                    process.join()
                self.assertEqual(process.exitcode, 0)
                self.assertFalse(b.update()["jobs"])

    def test_drive_full(self):
        with tempfile.TemporaryDirectory() as path:
            b = Budget(path)
            with patch.object(b, "measure", return_value=({"x": 10},
                          {str(b.root.stat().st_dev): 2*GB})):
                with self.assertRaises(OSError), b.reserve(2*GB):
                    self.fail()

    def test_lease_cleanup_and_pressure(self):
        from pathlib import Path
        from robot.storage import leased
        with tempfile.TemporaryDirectory() as path:
            b = Budget(path)
            leftover = Path(path)/".local"/"stale.lease"
            leftover.touch()
            self.assertFalse(leased(leftover))
            self.assertFalse(leftover.exists())
            with patch.object(b, "measure", return_value=({"x": 81*GB},
                        {str(b.root.stat().st_dev): 110*GB})):
                with self.assertRaises(OSError), b.reserve(2*GB):
                    self.fail()
                with b.reserve(GB) as check:
                    self.assertEqual(check()["projected"], 82*GB)
                    self.assertTrue(leased(next(b.local.glob("*.lease"))))
                self.assertEqual(b.update()["projected"], 81*GB)
