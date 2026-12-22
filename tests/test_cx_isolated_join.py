from collections import Counter
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from cx import isolated_join as run, isolated_read as audit, epoch_read
from cx import join, join_recovery, interactions, spoon_trial
from cx.reference import sha


class Registry(TestCase):
    def test_exclusive_work_cannot_count_as_overlap(self):
        from cx import overlap
        item = dict(id="solo", kind="cpu", start=5., end=10., isolated=True)
        room = dict(job="task", request=dict(case=dict(task="sink")), execution=overlap.LAUNCH,
                    started=overlap.iso(1.), finished=overlap.iso(5.), wall_s=4., cpu_s=.5)
        self.assertEqual(overlap.attach([room],[item])["counts"], {"none":1})
        with self.assertRaises(RuntimeError):
            overlap.attach([room],[dict(item,start=4.99)])

    def test_exact_order_and_no_task_reuse(self):
        tasks = list(run.groups())
        self.assertEqual(len(set(n for g,n,m in tasks)), len(tasks))
        self.assertEqual(Counter(m for g,n,m in tasks),
                         {"cx.join":36, "cx.join_recovery":55, "cx.interactions":16, "cx.spoon_trial":8})
        for group, name, module in tasks:
            {"cx.join":join, "cx.join_recovery":join_recovery, "cx.interactions":interactions,
             "cx.spoon_trial":spoon_trial}[module].job(name)
        seen = ["join0k", "join0s", "join0i"]
        self.assertEqual(run.pending("stem", seen), [("join0u", "cx.join")])
        for wrong in ([], seen[:-1], seen+["join0s"], seen+["join0m"], seen+["join0u"]):
            with self.assertRaises(RuntimeError):
                run.pending("stem", wrong)
        self.assertEqual(run.pending("wrist", seen+["join0u", "join0m"]), [("join0f","cx.join")])
        with self.assertRaises(RuntimeError):
            run.pending("watch0", seen)

    def test_stop_is_not_success(self):
        with TemporaryDirectory() as root:
            folder = Path(root)
            for p in ("start.json", "thermal.csv"):
                (folder/p).write_bytes(b"unchanged")
            stopped = dict(error="guard", files={p.name:sha(p.read_bytes()) for p in folder.iterdir()})
            raw = json.dumps(stopped).encode()
            (folder/"stopped.json").write_bytes(raw)
            with self.assertRaises(FileNotFoundError):
                audit.reviewed_stop(folder)
            (folder/"review-stop.json").write_text(json.dumps(dict(folder=folder.name, stopped_sha256=sha(raw),
                                                                   reason="review", resume=True)))
            self.assertEqual(stopped, audit.reviewed_stop(folder))
            (folder/"result.json").write_text("{}")
            with self.assertRaises(RuntimeError):
                audit.reviewed_stop(folder)


def line(t, wall=None, package=50., worker=49., guard=47., paused=0, other=.5):
    return f"{t},{wall if wall is not None else t+500.},{package},{worker},{guard},{paused},{other}\n".encode()


class ExclusiveClock(TestCase):
    def test_exact_prefix_survives_later_work(self):
        with TemporaryDirectory() as root:
            p = Path(root)/"clock.csv"
            data = line(1.)+line(1.4)
            p.write_bytes(data+line(1.8))
            seal = dict(bytes=len(data), samples=2, sha256=sha(data))
            self.assertEqual(data, audit.clock_prefix(p, seal))
            for override in (dict(bytes=len(data)+1), dict(samples=1), dict(sha256="wrong")):
                with self.assertRaises(RuntimeError):
                    audit.clock_prefix(p, dict(seal, **override))

    def test_signed_clock_excludes_gaps_and_foreign_times(self):
        first = line(2.)
        good = audit.decode(first+line(2.1)+line(2.35))
        self.assertEqual([r["worker"] for r in good], [49.]*3)
        for bad in (line(3.1), line(2.), line(2.1,wall=500.), line(2.1,package=85.),
                    line(2.1,worker=76.), line(2.1,guard=76.), line(2.1,other=-1.), line(2.1,paused=2)):
            with self.assertRaises(RuntimeError):
                audit.decode(first+bad)

    def test_admission_replays_from_live_encoding(self):
        buf = io.BytesIO()
        with patch.object(run.core_watch, "Lanes"), patch.object(run.quiet, "anchor_for", return_value=None), \
                patch.object(run.device, "external_busy", return_value=False), \
                patch.object(run, "JOBS", Path("/no-such-marker")):
            clock = run.Clock(buf, (), lambda:None, None)
            clock.r = dict(core_worker=51., core_guard=48.)
            clock.anchor = 500.
            clock.load = SimpleNamespace(last=0., previous={})
            with patch.object(run.time, "time", side_effect=lambda:500.+clock.load.last):
                for i in range(1250):
                    clock.load.last = i*.25
                    clock.observe(clock.load.last, 50., 51., True, clock.load)
                self.assertLessEqual(len(clock.recent), 1201)
                now = clock.load.last
                a = run.epoch_lease.recent(list(clock.recent), now)
                b = run.epoch_lease.recent(audit.decode(buf.getvalue()), now)
                self.assertEqual(a, b)
                self.assertEqual(clock.seal()["sha256"], sha(buf.getvalue()))
                clock.load.last = now+.07
                clock.observe(clock.load.last, 50., 51., True, clock.load)
                self.assertLess(clock.recent[0]["t"], clock.load.last-300)
                self.assertGreater(clock.recent[1]["t"], clock.load.last-300)
                self.assertEqual(run.epoch_lease.recent(list(clock.recent), clock.load.last),
                                 run.epoch_lease.recent(audit.decode(buf.getvalue()), clock.load.last))
                with self.assertRaises(RuntimeError):
                    clock.observe(now+.10, 85., 51., False, clock.load)

    def test_transition_duty(self):
        with TemporaryDirectory() as root:
            folder = Path(root)
            path = folder/"thermal.csv"
            text = ("utc,elapsed_s,sample_C,state,rest_s,peak_C\n"
                    "2026-12-17T19:00:00.100+00:00,0.1,53,rest,0,53\n"
                    "2026-12-17T19:00:00.800+00:00,0.8,45,run,0.7,53\n")
            path.write_text(text)
            self.assertAlmostEqual(12.5, epoch_read.transitions(folder)["unsuspended_pct"])
            for broken in (text.replace("0.7,53", "0.2,53"), text.replace("00.800", "01.800"),
                           text.replace(",run,", ",abort,")):
                path.write_text(broken)
                with self.assertRaises(RuntimeError):
                    epoch_read.transitions(folder)
