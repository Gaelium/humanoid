"""Exercise real advisory lock descriptor checks under a private temporary path."""
from copy import deepcopy
import fcntl
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from cx import epoch_lease as lease
from cx.reference import ROOT


def telemetry():
    return [dict(t=i, package=52, worker=44, paused=i%8 != 1, off=.5) for i in range(321)]


class TimeBinding(unittest.TestCase):
    def test_complete_minutes(self):
        rows = telemetry()
        self.assertEqual(5, len(lease.recent(rows, 320)))
        for k, v in (("package", 85), ("worker", 69), ("off", 82)):
            data = list(rows)
            data[152] = dict(rows[152], **{k:v})
            with self.assertRaises(RuntimeError):
                lease.recent(data, 320)
        for short in (rows[21:], rows[:-1], rows[:119]+rows[120:]):
            with self.assertRaises(RuntimeError):
                lease.recent(short, 320)

    def test_contiguous_prior(self):
        rows = telemetry()
        same = lease.aligned(rows, 160., 320.)
        self.assertAlmostEqual(12.5, same["prior"]["unsuspended_pct"])
        self.assertAlmostEqual(0., same["change_pp"])
        for wrong in (rows[1:], rows[:-1], rows[:1]+rows[2:], rows[:159]+rows[160:]):
            with self.assertRaises(RuntimeError):
                lease.aligned(wrong, 160., 320.)

    @unittest.skipUnless(Path("/proc/self/fdinfo").is_dir(), "Linux descriptor status")
    def test_real_file_descriptors(self):
        with TemporaryDirectory(dir=ROOT/".local") as temporary, patch.object(lease, "JOBS", Path(temporary)):
            locked, log = Path(temporary)/"cpu.lock", Path(temporary)/"clock.csv"
            cmd = [os.fsdecode(x) for x in Path("/proc/self/cmdline").read_bytes().split(b"\0")[:-1]]
            lane = min(os.sched_getaffinity(0))
            nice = os.getpriority(os.PRIO_PROCESS, 0)
            with locked.open("x") as owner, log.open("x") as clock:
                fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
                info = lease.bind([owner], clock)
                def check(data, command=cmd):
                    return lease.check(data, command, lane, nice, [locked], log, parent=os.getpid())
                if len(os.sched_getaffinity(0)) == 1 and Path.cwd() == ROOT:
                    self.assertEqual(check(info), os.getpid())
                for field, value in (("boot_sha256", "old"), ("birth", -1), ("pid", 0), ("utc", 0)):
                    with self.assertRaises(RuntimeError):
                        check(dict(info, **{field:value}))
                with self.assertRaises(RuntimeError):
                    check(info, cmd+["wrong"])
                bad = deepcopy(info)
                bad["locks"][0]["fd"] = clock.fileno()
                with self.assertRaises(RuntimeError):
                    check(bad)
                fcntl.flock(owner, fcntl.LOCK_UN)
                with self.assertRaises(RuntimeError):
                    check(info)
