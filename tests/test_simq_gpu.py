"""The GPU lane of the queue with a pretended board: no GPU is touched here."""
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

from simq import gpu, memory, store, worker

ROOT = Path(__file__).resolve().parents[1]
GOOD = dict(temp=50, free=7000, worker=100., util=10, bandwidth=1, power=20., foreign=0, locked=0, cpu=60.)


class Rules(unittest.TestCase):
    def test_start(self):
        self.assertIsNone(gpu.ready(GOOD, 3328))
        for change, word in ((dict(temp=71), "cool"), (dict(temp=85), "temperature"), (dict(free=3327), "memory"), (dict(foreign=1), "Another"),
                             (dict(locked=1), "Another"), (dict(cpu=90.), "package")):
            self.assertIn(word, gpu.ready(dict(GOOD, **change), 3328), change)
        self.assertIn("needs 7500", gpu.ready(GOOD, 7500))

    def watch(self, *changes, times=None):
        with tempfile.TemporaryDirectory() as tmp:
            w = gpu.Watch(Path(tmp))
            clock = iter(times or [w.t0 + .1 * (k + 1) for k in range(len(changes))])
            for c in changes:
                why = w.sample(lambda pid: dict(GOOD, **c), 1, now=lambda: next(clock) if times is None else w.t0 + next(clock))
            return why, w.close(), (Path(tmp) / "gpu.csv").read_text().splitlines()

    def test_limits_and_record(self):
        why, stats, rows = self.watch(dict(temp=84, free=1400), dict(temp=60, power=50.))
        self.assertIsNone(why)
        self.assertEqual((stats["peak_gpu_c"], stats["least_free_mib"], stats["peak_w"], stats["samples"], stats["stopped_by"]), (84, 1400, 50., 2, None))
        self.assertEqual(len(rows), 3)
        for change, word in ((dict(temp=85), "temperature"), (dict(free=1331), "memory"), (dict(foreign=1), "Another"), (dict(locked=1), "lock")):
            self.assertIn(word, self.watch({}, change)[0], change)
        self.assertIn("missed", self.watch({}, {}, times=[.1, 1.2])[0])
        self.assertIsNone(self.watch({}, {}, times=[.1, 1.05])[0])

    def test_rest_on_a_hot_package(self):
        sent, now = [], iter(range(1, 1000))
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(os, "killpg", lambda _, s: sent.append(s)):
            w = gpu.Watch(Path(tmp), 90.)
            for cpu in (80., 91., 88., 85., 80.):
                w.sample(lambda _: dict(GOOD, cpu=cpu), 1, now=lambda: w.t0 + .5 * next(now))
                self.assertIsNone(w.rest(1))
            self.assertEqual((sent, w.resting()), ([signal.SIGSTOP, signal.SIGCONT], 1.))
            for _ in range(1000):
                w.sample(lambda _: dict(GOOD, cpu=95.), 1, now=lambda: w.last + .5)
                if w.rest(1):
                    break
            self.assertIn("120 s of rest", w.why)
            self.assertGreater(w.close()["stopped_s"], 120.)

    def test_failed_reading_ends_the_job(self):
        with tempfile.TemporaryDirectory() as tmp:
            w = gpu.Watch(Path(tmp))
            self.assertIn("monitor failed", w.sample(mock.Mock(side_effect=OSError("gone")), 1))
            w.close()

    def test_lock_is_seen_without_opening_it(self):
        with tempfile.NamedTemporaryFile() as f:
            self.assertFalse(gpu.held([Path(f.name)]))
            fcntl.flock(f, fcntl.LOCK_EX)
            self.assertTrue(gpu.held([Path(f.name), Path("/nowhere")]))

    def test_every_copy_looks_for_the_lock_in_the_same_folder(self):
        """Two lanes on one card if not: from this worktree, and from a copy like the exports that the queue runs, whatever HOME and SIMQ_HOME say."""
        say = "from simq import gpu; print(gpu.HOME, gpu.OWNER, *gpu.LOCKS)"
        with tempfile.TemporaryDirectory() as tmp:
            copy = Path(tmp) / "simq/src" / (40 * "0")
            (copy / "simq").mkdir(parents=True)
            for path in ROOT.glob("simq/*.py"):
                (copy / "simq" / path.name).write_bytes(path.read_bytes())
            got = {subprocess.run([sys.executable, "-B", "-c", say], cwd=cwd, env=dict(os.environ, **more), capture_output=True, text=True, check=True).stdout.strip()
                   for cwd in (ROOT, copy) for more in ({}, dict(HOME=tmp), dict(SIMQ_HOME=tmp))}
        self.assertEqual(got, {" ".join(map(str, (gpu.HOME, gpu.OWNER, *gpu.LOCKS)))})
        self.assertEqual((gpu.HOME.parts[-3:], gpu.OWNER.parts[-2:], len(gpu.LOCKS)), (("claude", "work", "gpu"), ("humanoid", ".local"), 12))

    def test_environment_stays_under_work(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(gpu, "HOME", Path(tmp) / "gpu"):
            env = gpu.environment(tmp)
            for key in "HOME WARP_CACHE_PATH CUDA_CACHE_PATH XDG_CACHE_HOME XDG_DATA_HOME MPLCONFIGDIR NUMBA_CACHE_DIR __GL_SHADER_DISK_CACHE_PATH".split():
                self.assertTrue(env[key].startswith(tmp), key)
            self.assertEqual(env["PYTHONDONTWRITEBYTECODE"], "1")

    def test_cpu_list(self):
        self.assertEqual(worker.cpu_list("3"), [3])
        self.assertEqual(sorted(worker.cpu_list("0,16-31")), [0, *range(16, 32)])


class Lane(unittest.TestCase):
    """The lane itself, in this process, with the ordinary interpreter in place of the GPU one."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        home = Path(self.tmp.name) / "simq"
        home.mkdir()
        (home / "machine.json").write_text(json.dumps(dict(name="test", workers=1, cpus=[], hold_c=200)))
        self.reading = dict(GOOD)
        lane = self

        class Board:
            def read(self, pid=None):
                return dict(lane.reading, **({} if pid is None else lane.during))

            def close(self):
                pass
        self.during = {}
        cpus = sorted(os.sched_getaffinity(0))
        self.pin = (cpus * 2)[-2:]
        before = os.sched_getaffinity(0), [signal.getsignal(s) for s in (signal.SIGTERM, signal.SIGINT)]
        self.addCleanup(lambda: (os.sched_setaffinity(0, before[0]), signal.signal(signal.SIGTERM, before[1][0]), signal.signal(signal.SIGINT, before[1][1])))
        for p in (mock.patch.object(store, "HOME", home), mock.patch.object(gpu, "HOME", Path(self.tmp.name) / "gpu"),
                  mock.patch.object(gpu, "Board", Board), mock.patch.object(gpu, "python", lambda: sys.executable)):
            p.start()
            self.addCleanup(p.stop)
        self.addCleanup(self.tmp.cleanup)
        self.db = store.connect()

    def submit(self, name, fn, jobs, gpu=3328, timeout=60., mem=None):
        store.submit(self.db, name, "pkg1", "HEAD", "simq.testing:" + fn, jobs, timeout, gpu=gpu, mem=mem)

    def states(self, name):
        return [r["status"] for r in self.db.execute("select status from jobs where batch=? order by id", (name,))]

    def test_runs_beside_the_cpu_queue(self):
        self.submit("g", "echo", [dict(i=i) for i in range(2)])
        self.submit("c", "echo", [dict(i=0)], gpu=0)
        self.assertEqual(self.states("g"), ["queued-gpu"] * 2)
        row = store.claim(self.db, "test", 0)
        self.assertEqual(row["batch"], "c")                     # a CPU worker never takes a GPU job
        self.assertIsNone(store.claim(self.db, "test", 0))
        gpu.run(until_empty=True, cpus=self.pin)
        lines = store.results("g")
        self.assertEqual([(x["status"], x["record"]["i"], x["machine"]) for x in lines], [("done", 0, "test-gpu"), ("done", 1, "test-gpu")])
        self.assertEqual(len({x["record"]["pid"] for x in lines}), 2)       # a new process each
        self.assertEqual(lines[0]["gpu"]["peak_gpu_c"], 50)
        self.assertEqual(self.states("c"), ["running"])

    def test_limit_and_timeout_and_crash(self):
        self.submit("t", "nap", [dict(s=30)], timeout=1.)
        gpu.run(until_empty=True, cpus=self.pin)
        self.assertEqual(self.states("t"), ["timeout"])
        self.during = dict(temp=86)
        self.submit("h", "nap", [dict(s=30)])
        t = time.time()
        gpu.run(until_empty=True, cpus=self.pin)
        self.assertLess(time.time() - t, 10)
        line, = store.results("h")
        self.assertEqual((line["status"], line["gpu"]["peak_gpu_c"]), ("error", 86))
        self.assertIn("temperature", line["gpu"]["stopped_by"])
        self.during = {}
        self.submit("b", "boom", [dict(i=0)])
        gpu.run(until_empty=True, cpus=self.pin)
        self.assertIn("boom", store.results("b")[0]["error"])
        self.submit("c", "crash", [dict(parts=1, hard=True)])
        gpu.run(until_empty=True, cpus=self.pin)
        line, = store.results("c")
        self.assertEqual((line["error"].split("\n")[0], line["parts"]), ("died: signal SIGSEGV", [dict(i=0)]))

    def test_memory(self):
        """The limit and the floor of the CPU jobs hold in the lane too."""
        self.submit("m", "eat", [dict(mib=600, s=30)], mem=200)
        self.submit("n", "eat", [dict(mib=60, s=1)], mem=200)
        free, said = iter([memory.FLOOR + 199]), []
        with mock.patch.object(memory, "available", lambda: next(free, memory.FLOOR + 200)), mock.patch.object(gpu, "say", lambda state, **more: said.append((state, more.get("why")))):
            gpu.run(until_empty=True, cpus=self.pin)
        self.assertEqual([s for s, _ in said], ["waiting", "running", "running"])
        self.assertIn("MiB of memory available", said[0][1])
        (m,), (n,) = store.results("m"), store.results("n")
        self.assertRegex(m["error"], f"^memory limit: the job had {m['peak_mib']} MiB at its peak .* 200 MiB")
        self.assertEqual((m["gpu"]["stopped_by"], n["status"], n["record"]["adj"], 60 <= n["peak_mib"] < 200), (None, "done", memory.ADJ, True))

    def test_a_failure_of_the_lane_ends_the_job_at_once(self):
        """No GPU job may run on without its monitor, not even while the lane waits for a signal to stop."""
        seen = []
        self.submit("f", "nap", [dict(s=30)])

        def failing(child, *_):
            seen.append(child.p)
            raise RuntimeError("no monitor")
        with mock.patch.object(gpu, "answer", failing), mock.patch.object(threading.Event, "wait", lambda *_: seen.append(seen[0].poll())):
            gpu.run(until_empty=True, cpus=self.pin)
        self.assertEqual(seen[1], -signal.SIGKILL)
        self.assertIn("no monitor", store.results("f")[0]["error"])

    def test_rest_does_not_count_towards_the_timeout(self):
        store.HOME.joinpath("machine.json").write_text(json.dumps(dict(name="test", workers=1, cpus=[], hold_c=90)))
        self.submit("r", "nap", [dict(s=1.5)], timeout=3.5)
        start = time.time()

        class Hot(dict):
            def __getitem__(self, key):
                return (95. if 1. < time.time() - start < 5. else 60.) if key == "cpu" else dict.__getitem__(self, key)
        with mock.patch.object(gpu.Board, "read", lambda _, pid=None: Hot(GOOD)):
            gpu.run(until_empty=True, cpus=self.pin)
        line, = store.results("r")
        self.assertEqual(line["status"], "done", line)
        self.assertGreater(line["gpu"]["stopped_s"], 3.)

    def test_waits_for_the_board_and_for_exclusive_work(self):
        self.reading = dict(GOOD, foreign=1)
        self.submit("w", "echo", [dict(i=0)])
        seen = []

        def later():
            time.sleep(1.)
            seen.extend([gpu.state(), self.states_elsewhere("w")])
            self.reading = dict(GOOD)
        t = threading.Thread(target=later)
        t.start()
        gpu.run(until_empty=True, cpus=self.pin)
        t.join()
        self.assertEqual(seen[0]["state"], "waiting")
        self.assertIn("Another", seen[0]["why"])
        self.assertEqual((seen[1], self.states("w")), (["queued-gpu"], ["done"]))
        store.submit(self.db, "x", "pkg1", "HEAD", "simq.testing:echo", [dict(i=0)], exclusive=True)
        self.submit("y", "echo", [dict(i=0)])
        self.assertEqual(store.claim(self.db, "test", 0, gpu=True)["batch"], "y")
        self.assertIsNone(store.claim(self.db, "test", 0))      # an exclusive CPU job waits for the GPU job too

    def states_elsewhere(self, name):
        return [r["status"] for r in store.connect().execute("select status from jobs where batch=?", (name,))]


class OldQueue(unittest.TestCase):
    def test_a_queue_made_before_the_lane(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            import sqlite3
            db = sqlite3.connect(home / "queue.sqlite")
            db.executescript(store.SCHEMA)
            db.execute("insert into batches(name,track,commit_sha,entry,priority,timeout,created) values('old','pkg1','x','a:b',10,1,1)")
            db.commit()
            env = dict(os.environ, SIMQ_HOME=tmp)
            out = subprocess.run([sys.executable, "-m", "simq", "status"], cwd=ROOT, env=env, capture_output=True, text=True)
            self.assertEqual(json.loads(out.stdout)["name"], "old", out.stderr)


if __name__ == "__main__":
    unittest.main()
