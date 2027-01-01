"""The two lists beside the one trial of round 9 (plant/aside9.py): the same requests with other hidden errors, and hands that are not what sight takes them for. Made-up results, no physics."""
import contextlib
import copy
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import bodies
from plant import aside9, candidate8, trial9, unused

plain = trial9.plain
RUN = [tuple(k) for k in trial9.known("second")["run"]]


class Lists(unittest.TestCase):
    def test_other_errors(self):
        jobs = aside9.jobs("errors")
        self.assertEqual((len(jobs), {k for *_, k in jobs}), (80, {*RUN}))
        for (what, arm, k), p in jobs.items():
            self.assertEqual((what, p["draw"], p["conditions"], (p["set"], p["index"])), ("errors", 1, ["none", "firstbuild"], k))
            self.assertNotIn("gloss", p)
            self.same(p, arm)

    def test_strange_hands(self):
        jobs, twelve = aside9.jobs("strange"), aside9.twelve()
        self.assertEqual((len(jobs), len(twelve), {k for *_, k in jobs}), (48, 12, {*twelve}))
        for (what, arm, k), p in jobs.items():
            self.assertEqual((p.get("gloss"), p["options"]["sight"].pop("bulk", None)), dict(gloss=(.7, None), bulk=(None, .002))[what])
            self.assertEqual((p["conditions"], "draw" in p), (["firstbuild", "firstbuild-turned"], False))
            self.same(p, arm)
        with self.assertRaises(ValueError):
            aside9.jobs("others")

    def test_the_four_of_the_diagnosis(self):
        jobs = aside9.jobs("why")
        self.assertEqual({k: p["conditions"] for (_, _, k), p in jobs.items()}, {k: [c] for k, c in aside9.WHY.items()})
        self.assertLessEqual({*aside9.WHY}, {*RUN})
        for p in jobs.values():                                 # the very job of the trial, with one of its conditions and a name of its own
            first = next(plain(x) for x in trial9.jobs("second") if (x["set"], x["index"]) == (p["set"], p["index"]) and "wrist" not in x and x["keep"]["arm"] == "second")
            self.assertLess({*p["conditions"]}, {*first["conditions"]})
            self.assertEqual({**p, "conditions": 0, "keep": 0}, {**first, "conditions": 0, "keep": 0})

    def same(self, p, arm):
        """The arm and the robot of the trial, and nothing else"""
        self.assertEqual((p["options"], p["planner"]), tuple(plain(trial9.ARMS[arm])[x] for x in ("options", "planner")))
        self.assertEqual({x: p[x] for x in ("body", "hand", "wrist")}, plain(bodies.DESIGNS["drawn"]))
        self.assertEqual((p["controller"], p["contacts"], p["entry"], p["keep"]["arm"], "study" in p), ("camera", "all", "bodies.trial:one", arm, False))

    def test_the_twelve_follow_the_rule(self):
        task, twelve = trial9.known("second")["task"], aside9.twelve()
        name = lambda k: hashlib.sha256(f"round9|aside|{k[0]}|{k[1]}".encode()).hexdigest()
        self.assertEqual(len({task[f"{k[0]} {k[1]}"] for k in twelve}), 12)
        self.assertEqual(twelve, sorted(twelve, key=name))
        for k in twelve:
            self.assertEqual(k, min((x for x in RUN if task[f"{x[0]} {x[1]}"] == task[f"{k[0]} {k[1]}"]), key=name))
        self.assertLess(max(map(name, twelve)), min(name(min((x for x in RUN if task[f"{x[0]} {x[1]}"] == t), key=name)) for t in {*task.values()} - {task[f"{k[0]} {k[1]}"] for k in twelve}))

    def test_no_file_of_the_trial_is_written_over(self):
        from study18 import record
        files = lambda p: [record.named("run", record.named("program", p["set"], p["index"], p["keep"]["robot"], json.dumps([p["options"], p["planner"]], sort_keys=True), p.get("draw", 0)), p["keep"].get("variant"), c) for c in p["conditions"]]
        every = [x for p in [*map(plain, (p for p in trial9.jobs("second") if "keep" in p)), *aside9.jobs("errors").values(), *aside9.jobs("strange").values(), *aside9.jobs("why").values()] for x in files(p)]
        self.assertEqual(len({*every}), len(every))

    def test_they_name_no_request_that_the_trial_did_not_draw(self):
        for what in ("errors", "strange"):
            self.assertLessEqual({k for *_, k in aside9.jobs(what)}, {*RUN})
        self.assertFalse({*RUN} & {*unused.left()})


class Read(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        (Path(d.name) / "second.json").write_text(json.dumps(dict(trial9.known("second"), batch="t")))
        for p in (mock.patch.object(unused, "NEXT", Path(d.name)), mock.patch.object(trial9, "off", lambda r: r["made"]), mock.patch("score.why.first", lambda r: (0., [(1., 0, "something")]))):
            p.start()
            self.addCleanup(p.stop)

    def ran(self, what, change=lambda variant, arm, n, c: None, status=lambda variant, arm, n: "done"):
        out, order = [], {k: n for n, k in enumerate(dict.fromkeys(k for *_, k in aside9.jobs(what)))}
        for j, ((variant, arm, k), p) in enumerate(aside9.jobs(what).items()):
            runs = []
            for c in p["conditions"]:
                q = dict(dict(ok=True, press=1., off=dict(a=1.), refusal=None), **(change(variant, arm, order[k], c) or {}))
                m = dict(end_s=40., broke=None, press=dict(peak_N=q["press"], push_N=1., phase="Land", thing="table"), step_max_ms=900., extra=dict(sight=5.), frames=dict(planned=1, exposed=[3.], given=1), sight=[dict(t=3., true_mm=dict(a=[0.] * 3, b=[0.] * 3))],
                         controller=dict(sight=dict(looks=[])))
                runs.append(dict(condition=dict(name=c), delivered_with_touch=q["ok"], executed=not q["refusal"], refusal=q["refusal"], cause="none" if q["ok"] else "carrying", request=dict(task="cup", familiar=True, study=True), options=dict(planner={}), metrics=m, hashes=dict(path="x"),
                                 made=q["off"], stepper="c", verdict={}))
            s = status(variant, arm, order[k])
            out.append(dict(job=j, params=p, entry="plant.trial9:one", status=s, attempt=2, commit="c" * 40, record=dict(runs=runs) if s == "done" else None))
        return out

    def told(self, what, got, *more):
        first = {("drawn", arm): {(*k, c): dict(ok=True, press=0., refusal=None, broke=None, cause="none", task="cup", off=dict(a=5. if arm == "r8" else 1.), looks=[], first="") for k in RUN for c in ("none", "firstbuild", "firstbuild-turned")} for arm in ("r7", "r8", "second")}
        first["simple", "r8"] = first["simple", "second"] = first["drawn", "r8"]
        out = io.StringIO()
        with mock.patch.object(trial9, "lines", lambda batch: iter(plain(got))), mock.patch.object(trial9, "rows", lambda step, batch: (copy.deepcopy(first), "t" * 40)), mock.patch.object(trial9.trial8, "checked", lambda *a, **k: None), contextlib.redirect_stdout(out):
            n = aside9.read(what, "x", *more)
        return n, out.getvalue()

    def test_counts_beside_those_of_the_trial(self):
        change = lambda variant, arm, n, c: dict(ok=False, off=dict(a=9.)) if (arm, n, c) == ("r8", 0, "firstbuild") else dict(off={}, ok=False, refusal="no_path") if n == 1 else dict(press=12.) if (arm, n, c) == ("second", 2, "none") else None
        n, said = self.told("errors", self.ran("errors", change), "write")
        z = n["errors firstbuild"]
        self.assertEqual((z["runs"], z["refused"], z["hands"], z["off"], z["delivered"], z["above_10N"]), (40, 1, 39, {"4 mm": [1, 0], "8 mm": [1, 0]}, [38, 39], [0, 0]))
        self.assertEqual((n["errors none"]["above_10N"], n["trial none"]["off"]["4 mm"], n["trial none"]["runs"]), ([0, 1], [40, 0], 40))
        self.assertEqual(len(z["won"]), 1)
        for x in ("NO BAR", "Everything is simulated", "22 N", "nothing can break", "robot as drawn", "(1 without a plan)", "  won cup"):
            self.assertIn(x, said)
        kept = trial9.known("aside")
        self.assertEqual((kept["errors"]["batch"], kept["errors"]["counts"]["errors firstbuild"]["delivered"]), ("x", [38, 39]))
        self.assertNotIn("run", kept)                           # these requests are counted by second.json
        with self.assertRaisesRegex(ValueError, "written already"):
            self.told("errors", self.ran("errors"), "write")

    def test_strange_hands_stand_beside_the_same_twelve(self):
        n, said = self.told("strange", self.ran("strange", lambda variant, arm, n, c: dict(ok=False) if (variant, arm, n) == ("bulk", "second", 3) else None))
        self.assertEqual([*n], [f"{x} {c}" for x in ("trial", "gloss", "bulk") for c in ("firstbuild", "firstbuild-turned")])
        self.assertEqual((n["trial firstbuild"]["runs"], n["bulk firstbuild"]["delivered"], n["gloss firstbuild"]["delivered"]), (12, [12, 11], [12, 12]))
        self.assertIn("  lost cup", said)

    def test_what_cannot_be_read(self):
        good = self.ran("strange")
        for got, why in ((good[:-1], "not finished: 1 of 48"), ([*good[:-1], dict(good[-1], commit="d")], "more than one commit"), (self.ran("errors"), "not in the list strange")):
            with self.assertRaisesRegex(ValueError, why):
                self.told("strange", got)
        n, said = self.told("strange", self.ran("strange", status=lambda variant, arm, n: "error" if (variant, arm, n) == ("gloss", "r8", 0) else "done"))
        self.assertEqual((n["gloss firstbuild"]["runs"], n["bulk firstbuild"]["runs"]), (11, 12))            # left out on both sides, and said so
        self.assertIn("left out on both sides", said)


if __name__ == "__main__":
    unittest.main()
