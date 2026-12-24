"""The queue: commit pinning, resume after a kill, timeouts, holds and priorities."""
import contextlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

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

    @staticmethod
    def jobs(pid):
        """The children of the queue ``pid`` that run jobs (simq/child.py), not those that unpack a commit."""
        out = []
        for t in Path(f"/proc/{pid}/task").glob("*"):
            with contextlib.suppress(OSError):                  # a thread or a child that has just ended
                for x in (t / "children").read_text().split():
                    if any(word.endswith(b"/child.py") for word in Path(f"/proc/{x}/cmdline").read_bytes().split(b"\0")):
                        out.append(int(x))
        return out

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

    def test_crash_gives_the_reason_and_the_finished_parts(self):
        self.submit("c", "crash", [dict(parts=2, hard=True), dict(parts=0)])
        self.submit("e", "echo", [dict(i=0)])
        self.call("run", "--until-empty", "--workers", "1")
        a, b = self.rows("c")
        self.assertEqual((a["status"], a["record"], a["parts"]), ("error", None, [dict(i=0), dict(i=1)]))
        self.assertRegex(a["error"], "^died: signal SIGSEGV\n(.*\n)*ERROR: could not go on$")
        self.assertEqual((b["parts"], b["error"].split("\n")[0]), ([], "died: signal SIGTERM"))
        self.assertEqual(self.rows("e")[0]["status"], "done")
        self.assertNotIn("parts", self.rows("e")[0])

    def test_stopping_the_queue_puts_the_job_back(self):
        """A stopped service ends the children together with the queue, and they may be gone before it has seen its own signal. The signal goes to the
        process that runs the job. Before that one starts, the queue has others: git and tar unpack the commit, which takes a while on a busy laptop."""
        for first in ("child", "queue"):
            with self.subTest(first=first):
                self.submit(first, "nap", [dict(s=60)])
                p = subprocess.Popen([sys.executable, "-m", "simq", "run", "--workers", "1"], cwd=ROOT, env=self.env, stdout=subprocess.DEVNULL)
                try:
                    end = time.monotonic() + 180.
                    while not (jobs := self.jobs(p.pid)):
                        self.assertIsNone(p.poll(), "the queue ended before the job began")
                        self.assertLess(time.monotonic(), end, "the job did not begin within 180 s")
                        time.sleep(.1)
                    self.assertEqual(json.loads(self.call("status", first))["running"], 1)
                    time.sleep(1.)
                    for pid in (jobs + [p.pid] if first == "child" else [p.pid] + jobs):
                        os.kill(pid, signal.SIGTERM)
                        time.sleep(.3 if first == "child" else 0.)
                    p.wait(30)
                finally:
                    if p.poll() is None:                        # nothing of this test runs on, whatever went wrong
                        for pid in self.jobs(p.pid) + [p.pid]:
                            with contextlib.suppress(ProcessLookupError):
                                os.kill(pid, signal.SIGKILL)
                        p.wait()
                s = json.loads(self.call("status", first))
                self.assertEqual((s["queued"], s["error"], self.rows(first)), (1, 0, []))
                self.call("cancel", first)

    def test_failed_build_is_visible(self):
        """Two commits of a small repository: in the first rig/kernel.c does not compile."""
        repo = Path(self.tmp.name) / "repo"
        for name in ("simq", "native", "rig"):
            (repo / name).mkdir(parents=True)
        for path in (*ROOT.glob("simq/*.py"), ROOT / "native/build.sh", ROOT / "rig/fatal.h", ROOT / "rig/kernel.c"):
            shutil.copy(path, repo / path.relative_to(ROOT))
        good = (repo / "rig/kernel.c").read_text()
        (repo / "rig/planner.c").write_text(good)
        git = ["git", "-c", "user.name=test", "-c", "user.email=test@localhost", "-C", str(repo)]
        subprocess.run([*git, "init", "-q"], check=True)
        self.env["SIMQ_REPO"] = str(repo)
        for name, text in (("bad", "int broken(void) { return missing; }\n"), ("good", good)):
            (repo / "rig/kernel.c").write_text(text)
            subprocess.run([*git, "add", "."], check=True)
            subprocess.run([*git, "commit", "-q", "-m", name], check=True)
            self.submit(name, "echo", [dict(i=0)])
            self.assertNotIn("native", json.loads(self.call("status", name)))       # nothing is known before the export
        self.call("run", "--until-empty")
        for text in (self.rows("bad")[0]["native"], json.loads(self.call("status", "bad"))["native"], json.loads(self.call("wait", "bad"))["native"]):
            self.assertRegex(text, "^NOT BUILT: kernel, .*kernel.c.*error.*missing")
        self.assertEqual((self.rows("bad")[0]["status"], self.rows("good")[0]["native"]), ("done", "ok"))
        self.assertNotIn("native", json.loads(self.call("status", "good")))

    def test_pause_and_resume(self):
        """Also with a queue that knows nothing of a pause: it only looks at batches.held, as every queue since the first one does."""
        from simq import store
        self.submit("first", "nap", [dict(s=1.5, i=i) for i in range(4)])
        self.submit("broken", "echo", [dict(i=1)])
        with patch.object(store, "HOME", self.home):
            db = store.connect()
            db.execute("update batches set held=1 where name='broken'")
            self.assertEqual(store.at_work(), [])
            p = subprocess.Popen([sys.executable, "-m", "simq", "run"], cwd=ROOT, env=self.env, stdout=subprocess.DEVNULL)
            try:
                while json.loads(self.call("status", "first"))["running"] < 2:
                    time.sleep(.05)
                self.assertEqual(store.at_work(), ["2 of its jobs still run", "it is not paused"])
                said = self.call("pause")
                self.assertIn("2 of its jobs still run", said)
                self.assertIn("at rest", said)
                self.assertEqual(store.at_work(), [])
                self.submit("later", "echo", [dict(i=2)])
                (self.home / "paused").rename(self.home / "aside")          # as an older queue sees it
                time.sleep(2.5)
                (self.home / "aside").rename(self.home / "paused")
                at = {n: json.loads(self.call("status", n)) for n in ("first", "later", "broken")}
                self.assertEqual([(at[n]["done"], at[n]["queued"], at[n]["held"]) for n in at], [(2, 2, 2), (0, 1, 2), (0, 1, 1)])
                r = subprocess.run([sys.executable, "-m", "simq", "smoke", "--entry", "simq.testing:echo", "--params", "{}"], cwd=ROOT, env=self.env, capture_output=True, text=True)
                self.assertIn("paused", r.stderr)
                self.call("resume")
                self.call("wait", "first", "--timeout", "60")
                self.call("wait", "later", "--timeout", "60")
                self.assertEqual(json.loads(self.call("status", "broken"))["held"], 1)
            finally:
                p.terminate()
                p.wait()

    def test_priority_and_fixed_commit(self):
        self.submit("late", "echo", [dict(i=0)], "pkg6")
        self.submit("early", "echo", [dict(i=0)], "pkg2")
        self.call("run", "--until-empty", "--workers", "1")
        self.assertLess(self.rows("early")[0]["ended"], self.rows("late")[0]["ended"] + .11)
        self.call("submit", "--batch", "late", "--track", "pkg6", "--entry", "simq.testing:echo", "--jobs", "-", "--commit", "HEAD~1", code=1)

    def test_compare(self):
        def line(i, passed, **more):
            return json.dumps(dict(status="done", record=dict(block="h", index=i, task="mug", cell="item", condition="base", passed=passed,
                                                              events=[] if passed else ["slip"], **more)))
        a, b, c = (Path(self.tmp.name) / n for n in ("a.jsonl", "b.jsonl", "c.csv"))
        a.write_text("\n".join(line(i, 1, end_mm=1.) for i in range(4)))
        run = dict(format="run/1", request=dict(set="h", index=3, task="mug", cell="item"), condition=dict(name="base"), strict=False,
                   events=["drop"], metrics=dict(end_mm=3.))
        b.write_text("\n".join([line(0, 1, end_mm=1.5), line(1, 1), line(2, 0), json.dumps(dict(status="done", record=dict(runs=[run]))),
                                json.dumps(dict(status="timeout", record=None))]))
        c.write_text("task,cell,condition,strict_pass,events,end_mm,block,index\nmug,item,base,1,,1.25,h,0\nmug,item,base,1,,,h,9\n")
        text = self.call("compare", str(a), str(b), code=1)
        self.assertEqual(text.count("DIFFERS"), 2)
        self.assertIn("same verdict 2 of 4 (50.0%", text)
        self.assertIn("difference 2 mm", text)
        self.assertIn("jobs without a result: 0 and 1", text)
        self.assertIn("same verdict 1 of 1 (100.0%", self.call("compare", str(c), str(a)))
        self.call("compare", str(a), str(a))


if __name__ == "__main__":
    unittest.main()
