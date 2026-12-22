"""The queue: commit pinning, resume after a kill, timeouts, holds and priorities."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]


class Queue(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.home = Path(self.tmp.name) / "simq"
        self.home.mkdir()
        (self.home / "machine.json").write_text(json.dumps(dict(name="test", workers=2, cpus=[])))
        self.env = dict(os.environ, SIMQ_HOME=str(self.home))

    def tearDown(self):
        self.tmp.cleanup()

    def call(self, *a, stdin="", code=0):
        r = subprocess.run([sys.executable, "-m", "simq", *a], cwd=ROOT, env=self.env, input=stdin, capture_output=True, text=True)
        self.assertEqual(r.returncode, code, r.stderr)
        return r.stdout

    def submit(self, name, fn, jobs, track="pkg1", *more):
        return self.call("submit", "--batch", name, "--track", track, "--entry", "simq.testing:" + fn, "--jobs", "-", *more,
                         stdin="\n".join(json.dumps(j) for j in jobs))

    def rows(self, name):
        return [json.loads(x) for x in self.call("results", name).splitlines()]

    def test_runs_exported_commit(self):
        self.submit("a", "echo", [dict(i=i) for i in range(6)])
        self.assertIn("0 jobs added", self.submit("a", "echo", [dict(i=2)]))
        self.call("run", "--until-empty")
        rows = self.rows("a")
        head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
        self.assertEqual([r["record"]["i"] for r in rows], list(range(6)))
        self.assertTrue(all(r["commit"] == head and r["record"]["cwd"].endswith(head) for r in rows))
        self.assertLessEqual(len({r["record"]["pid"] for r in rows}), 2)

    def test_kill_and_resume(self):
        self.submit("k", "nap", [dict(s=.6, i=i) for i in range(6)])
        p = subprocess.Popen([sys.executable, "-m", "simq", "run"], cwd=ROOT, env=self.env, stdout=subprocess.DEVNULL)
        while json.loads(self.call("status", "k"))["done"] < 2:
            time.sleep(.1)
        p.send_signal(signal.SIGKILL)
        p.wait()
        self.call("run", "--until-empty")
        rows = self.rows("k")
        self.assertEqual(sorted(r["record"]["i"] for r in rows), list(range(6)))
        self.assertEqual(json.loads(self.call("status", "k"))["done"], 6)

    def test_timeout_and_hold(self):
        self.submit("t", "nap", [dict(s=30)], "pkg1", "--timeout", "1")
        self.submit("b", "boom", [dict(i=i) for i in range(9)])
        self.call("run", "--until-empty")
        self.assertEqual(self.rows("t")[0]["status"], "timeout")
        s = json.loads(self.call("status", "b"))
        self.assertTrue(s["held"] and 5 <= s["error"] <= 6 and s["queued"] >= 3)
        self.assertIn("boom", self.rows("b")[0]["error"])
        self.call("wait", "b", code=4)

    def test_priority_and_fixed_commit(self):
        self.submit("late", "echo", [dict(i=0)], "pkg6")
        self.submit("early", "echo", [dict(i=0)], "pkg2")
        self.call("run", "--until-empty", "--workers", "1")
        self.assertLess(self.rows("early")[0]["ended"], self.rows("late")[0]["ended"] + .11)
        self.call("submit", "--batch", "late", "--track", "pkg6", "--entry", "simq.testing:echo", "--jobs", "-", "--commit", "HEAD~1", code=1)


if __name__ == "__main__":
    unittest.main()
