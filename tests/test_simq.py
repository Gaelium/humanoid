"""The queue: commit pinning, resume after a kill, timeouts, holds, priorities and memory."""
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock
from unittest.mock import patch

from simq import memory, store, worker

ROOT = Path(__file__).resolve().parents[1]


class Home(unittest.TestCase):
    """A queue of its own."""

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


class Queue(Home):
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
        self.assertEqual(json.loads(self.call("wait", "b", code=4))["hold"], s["hold"])
        # Why, and the way out, for whoever looks and for whoever adds to it. A batch that isn't held says nothing of it.
        self.assertIn("HELD: its first five results were all failures", s["hold"])
        self.assertIn("python -m simq retry b lets it go", s["hold"])
        self.assertNotIn("hold", json.loads(self.call("status", "t")))
        said = self.submit("b", "boom", [dict(i=9)]).splitlines()
        self.assertTrue(said[0].startswith("b: 1 jobs added at "), said)
        self.assertEqual(said[1:], ["b is " + s["hold"]])
        self.assertEqual(len(self.submit("t", "nap", [dict(s=31)]).splitlines()), 1)
        self.call("retry", "b")
        now = json.loads(self.call("status", "b"))
        self.assertEqual((now["held"], now["queued"], "hold" in now), (0, 10, False))

    def test_a_batch_that_was_held_by_hand(self):
        """Two lists of 23 December were held by hand, and all their jobs cancelled before one had run. status said that their first five results were all failures."""
        self.submit("x", "echo", [dict(i=i) for i in range(6)])
        self.call("cancel", "x")
        db = sqlite3.connect(self.home / "queue.sqlite", isolation_level=None)
        self.addCleanup(db.close)
        db.execute("update batches set held=1")
        s = json.loads(self.call("status", "x"))
        self.assertEqual((s["held"], s["cancelled"], s["error"], s["hold"]), (1, 6, 0, "HELD by hand: nothing of it has failed. The queue file does not say who did it or why, so ask the lead first. "
                                                                              "python -m simq retry x lets it go, and also queues its 6 cancelled jobs again"))
        self.assertEqual(json.loads(self.call("wait", "x", code=4))["hold"], s["hold"])
        self.assertEqual(self.submit("x", "echo", [dict(i=6)]).splitlines()[1:], ["x is " + s["hold"]])
        # The results in the order in which they ended, then the cancelled jobs. Five failures at the start count as the queue's own hold, also when a job that was still running has ended well since.
        rule, hand = "HELD: its first five results were all failures", "HELD by hand: "
        only = "and the queue itself holds a batch only when the first five all are. "
        for ended, dropped, start, end in (("eeeee", 2, rule, "runs its failed and its cancelled jobs again. If the code has to change, use a new name"), ("etetee", 0, rule, "use a new name"), ("eeeeed", 0, rule, "use a new name"),
                                           ("", 0, hand + "nothing of it has failed. ", "retry x lets it go"), ("dd", 1, hand + "nothing of it has failed. ", "and also queues its 1 cancelled job again"),
                                           ("eeee", 0, hand + "4 of its 4 results are failures, " + only, "and also queues its 4 failed jobs again"),
                                           ("deeeeet", 3, hand + "6 of its 7 results are failures, " + only, "and also queues its 6 failed jobs and its 3 cancelled jobs again")):
            with self.subTest(ended=ended, dropped=dropped):
                db.execute("delete from jobs")
                for i, c in reversed(list(enumerate(ended))):               # the order in the queue is another one
                    db.execute("insert into jobs(batch,key,params,status,ended) values('x',?,'{}',?,?)", (str(i), dict(e="error", t="timeout", d="done")[c], 1000. + i))
                for i in range(dropped):
                    db.execute("insert into jobs(batch,key,params,status) values('x',?,'{}','cancelled')", (f"c{i}",))
                said = json.loads(self.call("status", "x"))["hold"]
                self.assertTrue(said.startswith(start) and said.endswith(end), said)
        self.assertIn("9 requeued", self.call("retry", "x"))
        self.assertNotIn("hold", json.loads(self.call("status", "x")))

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
                self.assertIn("later is HELD with the whole queue, which is paused. It goes on after python -m simq resume, which only the owner or the lead types", self.submit("later", "echo", [dict(i=2)]))
                (self.home / "paused").rename(self.home / "aside")          # as an older queue sees it
                time.sleep(2.5)
                (self.home / "aside").rename(self.home / "paused")
                at = {n: json.loads(self.call("status", n)) for n in ("first", "later", "broken")}
                self.assertEqual([(at[n]["done"], at[n]["queued"], at[n]["held"]) for n in at], [(2, 2, 2), (0, 1, 2), (0, 1, 1)])
                self.assertEqual([("simq resume" in at[n]["hold"], "simq retry" in at[n]["hold"]) for n in at], [(True, False), (True, False), (False, True)])
                self.assertTrue(at["broken"]["hold"].startswith("HELD by hand: nothing of it has failed. "))
                self.assertTrue(at["broken"]["hold"].endswith("python -m simq retry broken lets it go"))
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

    def test_submit_refuses_to_move_a_batch(self):
        """It ignored --priority without a word when the batch existed. Now it says so and changes nothing, whether the batch waits, is half done, held or paused."""
        def again(jobs, *more, code=0):
            r = subprocess.run([sys.executable, "-m", "simq", "submit", "--batch", "b", "--track", "pkg1", "--entry", "simq.testing:echo", "--jobs", "-", *more], cwd=ROOT, env=self.env,
                               input="\n".join(json.dumps(dict(i=i)) for i in jobs), capture_output=True, text=True)
            self.assertEqual(r.returncode, code, r.stderr)
            return r.stdout + r.stderr

        def now():
            db = sqlite3.connect(self.home / "queue.sqlite")
            try:
                return db.execute("select * from batches order by name").fetchall(), db.execute("select * from jobs order by id").fetchall()
            finally:
                db.close()

        def do(q):
            db = sqlite3.connect(self.home / "queue.sqlite", isolation_level=None)
            db.execute(q)
            db.close()
        self.submit("other", "echo", [dict(i=0)], "pkg1", "--priority", "26")
        self.assertIn("3 jobs added", again(range(3), "--priority", "31"))                            # a new batch gets what is asked for
        states = dict(waiting="select 1", half_done="update jobs set status='done' where batch='b' and id%2=0", running="update jobs set status='running' where id=(select max(id) from jobs)",
                      held="update batches set held=1 where name='b'", paused=f"update batches set held={store.PAUSED} where name='b'", all_done="update jobs set status='done' where batch='b'")
        for n, (name, q) in enumerate(states.items(), 3):
            with self.subTest(name):
                do(q)
                before = now()
                for more in (("--priority", "25"), ("--priority", "40"), ("--priority", "0"), ("--priority", "25", "--mem", "500")):
                    said = again([0, 99], *more, code=1)
                    self.assertIn("Batch b exists with priority 31, and submit does not move a batch: only the lead does. Nothing was added.", said)
                    self.assertNotIn("Traceback", said)
                    self.assertEqual(now(), before)                                                    # no job more, no limit changed, nothing requeued or let go
                self.assertIn("1 jobs added", again([0, n], *(("--priority", "31") if n % 2 else ())))         # the same priority, or none
                after = now()
                self.assertEqual((after[0], after[1][:-1], after[1][-1][4]), (before[0], before[1], "queued"))

    def test_submit_refuses_what_a_batch_would_not_take_over(self):
        """--timeout, --note and --exclusive belong to the whole batch, and were ignored without a word when it existed with others."""
        def again(name, jobs, *more, code=0):
            r = subprocess.run([sys.executable, "-m", "simq", "submit", "--batch", name, "--track", "pkg1", "--entry", "simq.testing:echo", "--jobs", "-", *more], cwd=ROOT, env=self.env,
                               input="\n".join(json.dumps(dict(i=i)) for i in jobs), capture_output=True, text=True)
            self.assertEqual(r.returncode, code, r.stderr)
            self.assertNotIn("Traceback", r.stderr)
            return r.stdout + r.stderr

        def now():
            db = sqlite3.connect(self.home / "queue.sqlite")
            try:
                return [db.execute(f"select {what} order by 1").fetchall() for what in ("name, timeout, note, exclusive, priority, held from batches", "id, batch, status from jobs")]
            finally:
                db.close()
        again("plain", [0])                                                            # nothing asked for: the usual values
        again("own", [0], "--timeout", "7200", "--note", "why it runs", "--exclusive")
        self.assertEqual(now()[0], [("own", 7200., "why it runs", 1, 10, 0), ("plain", 900., "", 0, 10, 0)])
        before = now()
        for name, more, words in (("plain", ("--timeout", "7200"), "exists with a timeout of 900 s, and submit does not change that. Nothing was added. Without --timeout the new jobs join it as it is"),
                                  ("plain", ("--note", "x"), "exists without a note, and"), ("plain", ("--exclusive",), "exists to run beside other jobs, not exclusively, and"),
                                  ("own", ("--timeout", "900"), "a timeout of 7200 s"), ("own", ("--note", "x"), 'with the note "why it runs"'), ("own", ("--note", ""), 'with the note "why it runs"'),
                                  ("own", ("--timeout", "60", "--note", "x", "--exclusive"), 'exists with a timeout of 7200 s and with the note "why it runs", and submit does not change that. Nothing was added. '
                                   "Without --timeout and --note the new jobs"),
                                  ("own", ("--timeout", "60", "--mem", "500"), "a timeout of 7200 s")):
            with self.subTest(name, more=more):
                self.assertIn(words, again(name, [0, 1], *more, code=1))
                self.assertEqual(now(), before)                                         # no job more, no limit changed
        self.assertIn("own: 1 jobs added", again("own", [0, 1]))                        # none of them: the batch keeps what it has
        self.assertIn("own: 1 jobs added", again("own", [2], "--timeout", "7200", "--note", "why it runs", "--exclusive"))
        self.assertIn("plain: 1 jobs added", again("plain", [1], "--timeout", "900", "--note", ""))
        self.assertEqual(now()[0], before[0])

    def test_two_agents_who_submit_the_same_new_batch_at_once(self):
        """The second one looked before the first had written, and ended in a traceback of the database. Now it waits, finds the batch and is told in words, or adds its jobs."""
        def race(name, *asked):
            """Both get to the database at the same moment: the file is locked until both wait for it. -> their answers, by the way they ended"""
            go = lambda n, more: subprocess.Popen([sys.executable, "-m", "simq", "submit", "--batch", name, "--entry", "simq.testing:echo", "--jobs", "-", *more], cwd=ROOT, env=self.env,
                                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            db = sqlite3.connect(self.home / "queue.sqlite", isolation_level=None)
            db.execute("begin immediate")
            try:
                both = [go(n, more) for n, more in enumerate(asked)]
                for n, p in enumerate(both):
                    p.stdin.write(json.dumps(dict(i=n)))
                    p.stdin.close()
                    p.stdin = None
                time.sleep(2.)
            finally:
                db.execute("rollback")
                db.close()
            out = [(p.communicate(timeout=90)[0], p.returncode) for p in both]
            self.assertNotIn("Traceback", "".join(x for x, _ in out))
            return sorted(out, key=lambda x: x[1])
        self.submit("first", "echo", [dict(i=0)])                                                       # the file is there
        (won, a), (lost, b) = race("x", ("--track", "pkg1", "--priority", "26"), ("--track", "pkg4", "--priority", "31"))
        self.assertEqual((a, b), (0, 1), (won, lost))
        row, = [json.loads(self.call("status", "x"))]
        self.assertIn(row["priority"], (26, 31))
        self.assertEqual(row["queued"], 1)                                                              # the job of the one, and nothing of the other
        self.assertIn(f"x: 1 jobs added at {row['commit_sha'][:9]}, priority {row['priority']}", won)
        self.assertIn(f"Batch x exists with priority {row['priority']}, and submit does not move a batch", lost)
        answers = race("y", ("--track", "pkg1"), ("--track", "pkg4"))
        row, = [json.loads(self.call("status", "y"))]
        self.assertEqual(([code for _, code in answers], row["queued"], row["priority"]), ([0, 0], 2, store.PRIORITY[row["track"]]))
        other = dict(pkg1="pkg4", pkg4="pkg1")[row["track"]]
        self.assertEqual(sum(f"priority {row['priority']}. The batch belongs to track {row['track']}, not to {other}" in x for x, _ in answers), 1)     # who joined is told whose batch it is, and at which place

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


class Memory(Home):
    """Nothing here takes more than 650 MiB."""

    def test_a_hungry_job_is_stopped_and_its_neighbour_finishes(self):
        self.submit("hungry", "eat", [dict(mib=600, s=60)], "pkg1", "--mem", "200")
        self.submit("fine", "eat", [dict(mib=60, s=4), dict(mib=60, s=0)], "pkg2", "--mem", "200")
        self.call("run", "--until-empty")
        bad, = self.rows("hungry")
        self.assertEqual((bad["status"], bad["record"], bad["parts"]), ("error", None, []))
        self.assertLess(bad["wall_s"], 59)
        self.assertRegex(bad["error"], fr"^memory limit: the job had {bad['peak_mib']} MiB at its peak in 1 process, and its limit is 200 MiB")
        self.assertTrue(200 < bad["peak_mib"] <= 640, bad["peak_mib"])
        for x in self.rows("fine"):
            self.assertEqual((x["status"], x["record"]["adj"]), ("done", memory.ADJ))
            self.assertTrue(60 <= x["peak_mib"] < 200, x["peak_mib"])
        s = json.loads(self.call("status", "hungry"))
        self.assertEqual((s["error"], s["mem_mib"], s["peak_mib"]), (1, 200, bad["peak_mib"]))

    def test_the_limit_of_a_batch_can_be_raised(self):
        job = [dict(mib=300, s=1)]
        self.submit("b", "eat", job, "pkg1", "--mem", "200")
        self.call("run", "--until-empty")
        self.assertIn("0 jobs added", self.submit("b", "eat", job, "pkg1", "--mem", "600"))
        self.assertIn("1 requeued", self.call("retry", "b"))
        self.call("run", "--until-empty")
        self.assertEqual([(x["status"], x["attempt"], x["peak_mib"] >= 300) for x in self.rows("b")], [("done", 2, True)])
        self.submit("small", "eat", [dict(mib=400, s=0), dict(mib=20, s=0)])         # one process: each job has a peak of its own
        self.call("run", "--until-empty", "--workers", "1")
        a, b = self.rows("small")
        self.assertEqual((a["record"]["pid"] == b["record"]["pid"], a["peak_mib"] >= 400, b["peak_mib"] < 100), (True, True, True), (a["peak_mib"], b["peak_mib"]))
        self.call("submit", "--batch", "c", "--track", "pkg1", "--entry", "simq.testing:eat", "--jobs", "-", "--mem", str(memory.MOST + 1), code=1)

    def test_what_a_job_starts_counts_and_ends_with_it(self):
        self.submit("child", "eat", [dict(mib=600, s=60, child=True)], "pkg1", "--mem", "200")
        self.call("run", "--until-empty", "--workers", "1")
        x, = self.rows("child")
        self.assertLess(x["wall_s"], 59)
        self.assertRegex(x["error"], r"^memory limit: the job had \d+ MiB at its peak in 2 processes, and its limit is 200 MiB")
        eaters = lambda: [int(x.split()[0]) for x in (self.home / "logs/worker0.log").read_text().split("eater ")[1:]]
        self.assertFalse(Path(f"/proc/{eaters()[0]}").exists())
        # A job that ends without its child: the next one doesn't pay for that when it is much.
        self.submit("left", "eat", [dict(mib=150, s=60, child=True, leave=True)], "pkg1", "--mem", "300", "--priority", "1")
        self.submit("next", "nap", [dict(s=2)], "pkg1", "--mem", "2000", "--priority", "2")
        self.submit("last", "eat", [dict(mib=20, s=0)], "pkg1", "--mem", "300", "--priority", "3")
        self.call("run", "--until-empty", "--workers", "1")
        (a,), (b,), (c,) = map(self.rows, ("left", "next", "last"))
        self.assertEqual([x["status"] for x in (a, b, c)], ["done"] * 3)
        self.assertTrue(b["peak_mib"] >= 150 and c["peak_mib"] < 100 and a["record"]["pid"] != c["record"]["pid"], (b["peak_mib"], c["peak_mib"]))
        self.assertFalse(Path(f"/proc/{eaters()[1]}").exists())

    def test_an_idle_worker_holds_nothing_and_no_job_runs_on_without_its_worker(self):
        def until(there, s=180.):
            end = time.monotonic() + s
            while bool(jobs := self.jobs(p.pid)) != there and time.monotonic() < end:
                time.sleep(.1)
            return jobs
        self.submit("e", "nap", [dict(s=1)])
        p = subprocess.Popen([sys.executable, "-m", "simq", "run", "--workers", "1"], cwd=ROOT, env=self.env, stdout=subprocess.DEVNULL)
        try:
            self.assertEqual(len(until(True)), 1)
            self.assertEqual(until(False, 20.), [])
            self.assertEqual(self.rows("e")[0]["status"], "done")
            self.submit("n", "nap", [dict(s=60)])
            jobs = until(True)
            time.sleep(1.)
        finally:
            p.kill()
            p.wait()
        time.sleep(1.)
        self.assertEqual((len(jobs), [x for x in jobs if Path(f"/proc/{x}").exists()]), (1, []))

    def test_pages_that_forks_share_count_once(self):
        held, pids = b"x" * (100 * 2**20), [os.getpid()]
        for _ in range(3):
            if not (pid := os.fork()):
                time.sleep(20)
                os._exit(0)
            pids.append(pid)
        try:
            self.assertEqual(sorted(memory.tree(os.getpid())), sorted(pids))
            one = memory.used(pids[:1])
            self.assertGreater(memory.used(pids), 400)
            self.assertLess(memory.used(pids, shared=True), one + 60)
            self.assertIsNone(memory.Watch(os.getpid(), one + 60).look())
        finally:
            for pid in pids[1:]:
                os.kill(pid, signal.SIGKILL)
                os.waitpid(pid, 0)
            del held

    def here(self, free, beside, workers=None):
        """Run the queue in this process until it is empty, on a machine with ``free()`` MiB available, and ``beside`` in a thread. -> its log"""
        out, before = io.StringIO(), [(s, signal.getsignal(s)) for s in (signal.SIGTERM, signal.SIGINT)]
        self.addCleanup(lambda: [signal.signal(*x) for x in before])
        t = threading.Thread(target=beside)
        with mock.patch.object(store, "HOME", self.home), mock.patch.object(memory, "available", free), contextlib.redirect_stdout(out):
            t.start()
            worker.run(workers, until_empty=True)
        t.join()
        return out.getvalue()

    def test_the_floor_holds_back_a_start_and_lets_go(self):
        self.submit("f", "echo", [dict(i=i) for i in range(3)])
        enough = memory.FLOOR + memory.LIMIT            # for one job, and not for two
        free, seen = [enough - 1], []

        def later():
            time.sleep(4.)
            seen.append(json.loads(self.call("status", "f")))
            free[0] = enough
        text = self.here(lambda: free[0], later)
        self.assertEqual((seen[0]["queued"], seen[0]["running"]), (3, 0))
        self.assertRegex(seen[0]["waiting"], f"^{enough - 1} MiB of memory available .* still take 0 and the next one {memory.LIMIT}, and {memory.FLOOR} MiB must remain, since ")
        self.assertNotIn("waiting", json.loads(self.call("status", "f")))
        self.assertEqual((text.count("waiting: "), text.count("jobs start again")), (1, 1), text)
        self.assertEqual([x["status"] for x in self.rows("f")], ["done"] * 3)
        self.assertFalse((self.home / "memory.json").exists())

    def test_jobs_that_start_together_leave_room_for_each_other(self):
        """Four workers and memory for two and a half jobs: at the start none of them has taken anything yet."""
        self.submit("g", "eat", [dict(mib=60, s=2, i=i) for i in range(6)], "pkg1", "--mem", "1000")
        most, seen = [0], []

        def look():
            db = sqlite3.connect(self.home / "queue.sqlite", timeout=60)
            end = time.monotonic() + 180.
            while time.monotonic() < end:
                n, left = db.execute("select sum(status='running'), sum(status in ('running','queued')) from jobs").fetchone()
                if not left:
                    break
                most[0] = max(most[0], n)
                if n == 2 and not seen:
                    time.sleep(1.)
                    seen.append(json.loads(self.call("status", "g")))
                time.sleep(.02)
            db.close()
        text = self.here(lambda: memory.FLOOR + 2500, look, 4)
        self.assertEqual(([x["status"] for x in self.rows("g")], most[0]), (["done"] * 6, 2))
        self.assertIn("MiB must remain", seen[0]["waiting"])
        self.assertEqual((text.count("waiting: "), text.count("jobs start again")), (1, 1), text)      # not once for every job

    def test_every_running_job_counts_up_to_its_own_limit(self):
        def needs(mib, gpu=False, pid=None):
            """The next job starts with so much above the floor and not with less."""
            for free in (mib - 1, mib):
                with mock.patch.object(memory, "available", lambda: 1000 + free):
                    if free < mib:
                        self.assertRaises(memory.Short, store.claim, db, "test", 0, gpu, 1000, pid)
                    else:
                        return store.claim(db, "test", 0, gpu, 1000, pid)
        with mock.patch.object(store, "HOME", self.home), mock.patch.object(memory, "used", lambda pids, shared=False: {7: 1500, 8: 9000, 9: 200}[pids[0]]):
            db = store.connect()
            self.addCleanup(db.close)
            for i, (name, mem, gpu) in enumerate((("a", 2000, 0), ("b", None, 0), ("g", 4000, 3328), ("c", 8000, 0), ("d", 100, 0))):
                store.submit(db, name, "pkg1", "HEAD", "simq.testing:echo", [dict(i=0)], priority=i, gpu=gpu, mem=mem)
            a = needs(2000)
            self.assertEqual((a["batch"], a["mem_mib"]), ("a", 2000))
            store.runs_in(db, a, 7)                                         # has taken 1500 of its 2000
            b = needs(500 + memory.LIMIT)                                   # no process is known of this one yet
            g = needs(500 + memory.LIMIT + 4000, gpu=True)                  # the GPU lane counts the CPU jobs
            store.runs_in(db, b, 8)                                         # over its limit, about to be stopped
            store.runs_in(db, g, 9)
            c = needs(500 + 3800 + 7800, pid=9)                             # and the CPU workers count the GPU job. 200 are left from the job before
            self.assertEqual((b["batch"], g["batch"], c["batch"]), ("b", "g", "c"))
            self.assertRaises(SystemExit, store.submit, db, "c", "pkg1", "HEAD", "simq.testing:echo", [], mem=7999)
            store.submit(db, "c", "pkg1", "HEAD", "simq.testing:echo", [], mem=8100)
            db.execute("update jobs set status='done' where batch!='d'")
            self.assertEqual(needs(100)["batch"], "d")
            self.assertIsNone(store.claim(db, "test", 0, floor=10**6))      # nothing is queued, so nothing waits

    def test_the_file_of_an_older_queue(self):
        """Only the queue itself changes it. Until then everything else works on it as it is, and says so where it can't."""
        def columns():
            return [[r[1] for r in db.execute(f"pragma table_info({t})")] for t in ("batches", "jobs")]

        def add(name, i):               # as an old worktree writes it
            db.execute("insert into batches(name,track,commit_sha,entry,priority,timeout,created,note,exclusive,gpu) "
                       "values(?,'pkg1',?,'simq.testing:echo',10,60,1,'',0,0)", (name, store.commit("HEAD")))
            db.execute("insert into jobs(batch,key,params,status) values(?,'k',?,'queued')", (name, json.dumps(dict(i=i))))
        db = sqlite3.connect(self.home / "queue.sqlite", isolation_level=None)
        self.addCleanup(db.close)
        db.executescript(store.SCHEMA)
        db.execute("alter table batches add column gpu int default 0")
        add("old", 7)
        before = columns()
        self.submit("plain", "echo", [dict(i=8)])
        self.assertEqual(json.loads(self.call("status", "old"))["queued"], 1)
        self.call("submit", "--batch", "limited", "--track", "pkg1", "--entry", "simq.testing:echo", "--jobs", "-", "--mem", "500", code=1)
        self.assertEqual(columns(), before)
        self.call("run", "--until-empty")
        self.assertEqual(columns(), [before[0] + ["mem_mib"], before[1] + ["peak_mib", "pid"]])
        add("later", 9)
        self.call("run", "--until-empty")
        self.assertEqual([self.rows(n)[0]["record"]["i"] for n in ("old", "plain", "later")], [7, 8, 9])


if __name__ == "__main__":
    unittest.main()
