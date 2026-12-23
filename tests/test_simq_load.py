"""The heat tests with pretended sensors and processes: neither the ramp nor the combined load is run here."""
import io
import json
from contextlib import redirect_stdout
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from simq import gpu, load, ramp, store


class Process:
    def __init__(self, ends=10**9):
        self.left = ends

    def poll(self):
        self.left -= 1
        return None if self.left > 0 else 0

    def send_signal(self, s):
        self.left = 0

    def wait(self):
        return 0


class Board:
    temp = 60

    def read(self, pid=None):
        return dict(temp=self.temp, free=5000, power=50., util=99)

    def close(self):
        pass


class Heat(unittest.TestCase):
    def setUp(self):
        self.clock = [1000.]
        self.package, self.count = [70.], [0]
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        home = store.HOME
        self.addCleanup(lambda: setattr(store, "HOME", home))

        def sleep(s):
            self.clock[0] += s
        for p in (mock.patch.object(load.time, "sleep", sleep), mock.patch.object(load.time, "time", lambda: self.clock[0]),
                  mock.patch.object(load, "package_c", lambda: self.package[0]), mock.patch.object(load, "throttles", lambda: {"cpu3/package": self.count[0]}),
                  mock.patch.object(load, "idle", lambda: None), mock.patch.dict(load.os.environ), mock.patch.object(gpu, "HOME", Path(self.tmp.name)),
                  mock.patch.object(gpu, "Board", Board), mock.patch.object(load, "fill", lambda db, repeats=8: 0)):
            p.start()
            self.addCleanup(p.stop)

    def test_stops(self):
        z = load.hold(30, 90, dict(q=Process()), Board())
        self.assertEqual((z["passed"], z["seconds"], z["peak_gpu_c"], len(z["samples"])), (True, 30, 60, 3))
        self.package[0] = 90.
        self.assertEqual(load.hold(30, 90, {})["stopped_by"], "package 90 C")
        self.package[0] = 70.
        self.assertEqual(load.hold(30, 90, dict(q=Process(3)))["stopped_by"], "q ended")
        hot = Board()
        hot.temp = 85
        self.assertEqual(load.hold(30, 90, {}, hot)["stopped_by"], "GPU 85 C")
        with mock.patch.object(load, "throttles", mock.Mock(side_effect=[{"a": 1}, {"a": 1}, {"a": 2}])):
            z = load.hold(30, 90, {})
        self.assertEqual((z["passed"], z["throttled"], z["seconds"]), (False, {"a": 1}, 2))

    def run_main(self, module, *args):
        out = io.StringIO()
        with mock.patch.object(sys, "argv", ["x", *args]), redirect_stdout(out), self.assertRaises(SystemExit) as end:
            module.main()
        return end.exception.code, out.getvalue()

    def test_ramp_keeps_to_its_cpus_and_ends_at_the_first_failure(self):
        started = []

        def start(*a):
            started.append(a)
            if len(started) == 3:
                self.package[0] = 91.
            return Process()
        with mock.patch.object(load, "start", start):
            code, _ = self.run_main(ramp, "--cpus", "16-31", "--minutes", "1")
        self.assertEqual(code, 1)
        z = json.loads(next(Path(self.tmp.name).glob("ramp-*/ramp.json")).read_text())
        self.assertEqual([s["workers"] for s in z["steps"]], [1, 2, 4])
        self.assertEqual([s["passed"] for s in z["steps"]], [True, True, False])
        self.assertTrue(all(16 <= c <= 31 for s in z["steps"] for c in s["cpus"]))
        self.assertIn("--workers", started[0])

    def test_combined(self):
        with mock.patch.object(load, "start", lambda *a: Process()):
            code, text = self.run_main(load, "--cpus", "0", "--minutes", "1")
        self.assertEqual(code, 0, text)
        z = json.loads(next(Path(self.tmp.name).glob("load-*/load.json")).read_text())
        self.assertEqual((z["passed"], z["seconds"], z["workers"], z["cpus"], z["peak_gpu_c"]), (True, 60, 1, [0], 60))
        code, _ = self.run_main(load, "--cpus", "26")
        self.assertIn("both sides", code)
        with mock.patch.object(load, "idle", lambda: "the queue has 3 open jobs"):
            self.assertIn("Not started", self.run_main(load, "--cpus", "0")[0])


if __name__ == "__main__":
    unittest.main()
