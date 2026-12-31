"""The tool of round 8 for trials (plant/trial8.py), its plan and the count of unused requests. Made-up results, no physics. Fresh requests are handled by their names alone: none is planned or looked at here."""
from collections import Counter
import contextlib
import dataclasses
import hashlib
import inspect
import io
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest import mock

import control
from control import centre, feel, force, gentle, sight
from plant import candidate7, same8, trial7, trial8, unused
from score import controllers, verdict

BASE = dict(options=candidate7.OPTIONS, planner=candidate7.PLANNER["camera"])
plain = lambda x: json.loads(json.dumps(x))


class Plan(unittest.TestCase):
    def test_candidate_7_is_the_base_and_every_switch_is_one_that_the_code_knows(self):
        self.assertEqual(trial8.arm([]), BASE)
        planner = {*re.findall(r'options\.pop\("(\w+)"', inspect.getsource(controllers._plan)), *controllers.LAST, *inspect.signature(controllers.camera).parameters}
        parts, words = dict(feel=feel, centre=centre, gentle=gentle, sight=sight), {"tasks", "skip", "more"}
        for name, s in trial8.STEPS.items():
            self.assertLessEqual({*s["planner"]}, planner, name)
            for k, v in s["options"].items():
                known = {f.name for f in dataclasses.fields(parts[k].Settings)}
                self.assertLessEqual({*v}, known | words, name)
                for more in v.get("more", {}).values():
                    self.assertLessEqual({*more}, known, name)
            self.assertLessEqual({*(s["planner"].get("force") or {})}, {*inspect.signature(force.tighten).parameters})
            self.assertLessEqual({*s["needs"], *s["after"], *s.get("finds", ())}, {*trial8.STEPS})
            self.assertTrue(s["question"].endswith("?") and s["expected"], name)
        self.assertEqual(plain(trial8.arm(list(trial8.STEPS))), plain({k: same8.EIGHT[k] for k in ("options", "planner")}))       # what plant/same8.py tried on shelves
        self.assertEqual(BASE, dict(options=candidate7.OPTIONS, planner=candidate7.PLANNER["camera"]))                              # and candidate 7 itself stays as it was

    def test_a_shelf_gets_candidate_7_and_what_is_for_bins_reaches_bins_only(self):
        every = trial8.arm(list(trial8.STEPS))
        on = lambda one, task: {k: control.chosen(v, task) for part in ("options", "planner") for k, v in one[part].items()}
        for task in trial8.STEPS["sight"]["tasks"] + ["shelf"]:
            new, old = on(every, task), on(BASE, task)
            odd = {k for k in new.keys() | old.keys() if new.get(k, False) != old.get(k, False)} - {"force", "both", "centre"}       # near is for dishes, both asks last, rest acts on bins: control/force.py, both.py, centre.py
            self.assertEqual(odd, set() if task == "shelf" else {"sight", "edge", "nearer", *["gentle", "pace"] * (task == "bin")}, task)
            self.assertEqual(trial8.looks(every, task), task != "shelf")

    def test_the_bars_word_for_word(self):
        """Those of the brief. THE BAR and the bar of press are those of round 7."""
        b = trial8.PLAN["bar"]
        self.assertTrue(b["text"].startswith(trial7.PLAN["bar"]["text"].split(", and is named so")[0]))
        self.assertTrue(trial7.PLAN["bar"]["press"].endswith(b["press"].strip(".")[1:]))
        self.assertEqual(b["refused"], 'as THE BAR, but in place of "do not rise": of the runs newly delivered at most one in five press above 10 N, and each is named.')
        self.assertEqual(b["turned"], "with the turned camera, on the same 56 requests at mid and firstbuild together, it wins more than it loses against the arm without it.")
        self.assertEqual({k: s.get("bar") for k, s in trial8.STEPS.items()}, dict(sight=None, near=None, nearer="refused", both="refused", bins="press"))
        self.assertEqual([k for k, s in trial8.STEPS.items() if s.get("turned")], ["sight"])
        self.assertIn("4 of 27", b["refused_says"])
        self.assertIn("NOT a new idea", trial8.STEPS["bins"]["extra"])
        self.assertIn("0.30 m farther in is free", trial8.STEPS["nearer"]["extra"])

    def test_which_step_waits_for_which(self):
        s = trial8.STEPS
        self.assertEqual({k: (x["needs"], x["after"]) for k, x in s.items()}, dict(sight=([], []), near=([], ["sight"]), nearer=([], ["sight"]), both=(["sight"], ["nearer"]), bins=([], ["sight"])))
        self.assertFalse({*s["near"]["tasks"]} & {*s["bins"]["tasks"]})
        self.assertEqual(len(s["sight"]["tasks"]) * s["sight"]["each"]["take"], 56)
        self.assertFalse([k for k, x in s.items() if "shelf" in x["tasks"]])


class Same(unittest.TestCase):
    """What the proofs that nothing changed leave out (plant/same7.py, same8.py): clocks, and fields that the older record can't have."""

    def test_a_new_field_is_left_aside_only_where_the_older_record_has_none(self):
        old = dict(plan_s=1., request=dict(claim=2, task="cup"), metrics=dict(frames_lost=149, press=dict(peak_N=3.)))
        new = dict(plan_s=2., request=dict(claim=None, task="cup"), metrics=dict(frames_lost=149, press=dict(peak_N=3., scale=dict(peak_N=1.)), frames=dict(planned=2, exposed=[1.5]), looks_s=[.1, .2], check_s=.3, plan_check_s=.4))
        self.assertEqual(same8.differ(old, new), [])
        self.assertEqual(same8.differ(new, old), [(k, x, "none") for k, x in (("metrics.frames.exposed.0", 1.5), ("metrics.frames.planned", 2), ("metrics.press.scale.peak_N", 1.))])
        self.assertEqual(same8.differ(new, dict(new, metrics=dict(new["metrics"], press=dict(peak_N=3., scale=dict(peak_N=2.)), looks_s=[.3, .4]))), [("metrics.press.scale.peak_N", 1., 2.)])
        self.assertEqual(same8.differ(old, dict(new, metrics=dict(frames_lost=150, press=dict(peak_N=4.)))), [("metrics.frames_lost", 149, 150), ("metrics.press.peak_N", 3., 4.)])

    def test_the_short_list_holds_four_hand_overs(self):
        self.assertEqual([same8.task(k) for k in same8.drawn("off")[:10]].count("handoff"), 4)


class Unused(unittest.TestCase):
    def test_what_has_run_is_not_among_them(self):
        gone, free = unused.run(), unused.left()
        self.assertFalse(gone.keys() & free.keys())
        for step in trial7.STEPS:
            self.assertLessEqual({tuple(k) for k in trial7.known(step).get("run", ())}, gone.keys())
        self.assertLessEqual({tuple(k) for k in candidate7.noted()["joint"]["run"]}, gone.keys())
        self.assertLessEqual(free.keys(), unused.pool().keys())
        self.assertFalse([k for k in free if k[1] in json.loads(trial7.USED.read_text()).get(k[0], ())])

    def test_the_names_without_a_plan(self):
        known, task = [tuple(k) for k in trial8.PLAN["known_without_a_plan"]], unused.pool()
        self.assertEqual((len(known), len({*known})), (34, 34))
        self.assertEqual(Counter(task[k][0] for k in known), dict(spoon=8, mug=6, sink=5, rack=5, cup=4, handoff=3, bin=1, plate=1, palmbrush=1))
        self.assertFalse({*known} & {tuple(k) for step in trial7.STEPS for k in trial7.known(step).get("run", ())})

    def test_a_request_is_found_in_a_job_however_it_is_named(self):
        free = {("fresh7", 5): 0, ("fresh7", 6): 0, ("homesfive", 7): 0}
        job = dict(set="fresh7", index=5, x=[dict(block="fresh7", indices=[6, 9])], requests=[["homesfive", 7], ["homesfive", 8]])
        self.assertEqual({*unused.named(job, free)}, {*free})
        self.assertEqual([*unused.named(dict(set="dev150", index=5), free)], [])


class Fake(unittest.TestCase):
    """A folder of its own for what the tool writes, and results that nobody ran."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        p = mock.patch.object(unused, "OUT", Path(d.name) / "r8")
        p.start()
        self.addCleanup(p.stop)

    def given(self, **batches):
        p = mock.patch("simq.store.results", lambda name: plain(batches[name]))
        p.start()
        self.addCleanup(p.stop)

    def say(self, f, *a):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            f(*a)
        return out.getvalue()

    def stay(self, *steps, out=()):
        unused.OUT.mkdir(exist_ok=True)
        for k in (*steps, *out):
            trial8.save(k, dict(step=k, base=[], run=[], no_plan=[], state="stays" if k in steps else "out", kept=k in steps))

    def planned(self, step, a=lambda k: None, b=lambda k: None, acts=None, more=()):
        """a, b(place in the order) -> refusal of each arm. acts(place) where a step has to differ to act."""
        order, always = trial8.pool(step), trial8.STEPS[step].get("always")
        out = []
        for p in plain(list(trial8.planning(step, *more))):
            rows = []
            for n, i in p["requests"]:
                k = order.index((n, i))
                x, y = a(k), b(k)
                rows.append(dict(set=n, index=i, task=unused.pool()[n, i][0], familiar=True, a=dict(refusal=x), b=dict(refusal=y), acts=[] if x and y else ["refusal"] if x or y else ["path"] if (acts or (lambda k: always))(k) else []))
            out.append(dict(params=p, status="done", record=dict(plans=rows)))
        return out

    def ran(self, step, result, kind="first"):
        """result(side, k, condition) -> what differs from a delivered run without a press."""
        out, both, run = [], plain(trial8.arms(step)[1]), trial8.known(step)["run"]
        for p in plain(list(trial8.jobs(step, kind))):
            side, k, runs = int(p["planner"] == both[1]["planner"] and p["options"] == both[1]["options"]), run.index([p["set"], p["index"]]), []
            for c in p["conditions"]:
                z = dict(dict(ok=True, press=1., refusal=None, broke=None, nearer=False), **(result(side, k, c) or {}))
                task = unused.pool()[p["set"], p["index"]][0]
                sees, farther = trial8.looks(p, task), bool(control.chosen(p["planner"].get("nearer", False), task))
                seen = dict(nearer=dict(on=z["nearer"])) if z["nearer"] else {}
                if sees or farther:
                    seen["frames"] = dict(planned=1 + farther, **(dict(exposed=[3.], given=1) if z["refusal"] is None else {}))
                    seen["sight"] = [dict(t=3., true_mm={})] if z["refusal"] is None else []
                runs.append(dict(condition=dict(name=c), delivered_with_touch=z["ok"], executed=z["refusal"] is None, refusal=z["refusal"], cause="" if z["ok"] else "slip", hashes=dict(path=str(side), final=str(side)),
                                 request=dict(task=task, familiar=k % 2 == 0, study=kind == "again"), metrics=dict(seen, end_s=40. + side, broke=z["broke"], press=dict(peak_N=z["press"], push_N=1., phase="Land", thing="table"))))
            out.append(dict(params=p, status="done", commit="x", attempt=1, entry=trial8.ENTRY[kind], record=dict(runs=runs)))
        return out

    def drawn(self, step, *a, **k):
        self.given(plans=self.planned(step, *a, **k))
        return self.say(trial8.choose, step, "plans")

    def judged(self, step, result, kind="first"):
        self.given(ran=self.ran(step, result, kind))
        a, b = trial8.rows(step, "ran", kind)
        said = self.say(trial8.show, step, a, b, kind)
        state, lines, lost, beside = trial8.judge(step, trial8.counts(a, b))
        return state, [i for i, (good, _) in enumerate(lines) if not good], lines, beside, lost, said


class Draw(Fake):
    def test_nothing_is_planned_while_an_option_is_a_study(self):
        """Until 30 December 2026 sight was one. Since then it may be planned, and no arm of any step holds a study."""
        self.assertEqual([p["step"] for p in trial8.planning("sight")][:1], ["sight"])
        for given in (trial8.arm(list(trial8.STEPS)), trial8.arm([])):
            self.assertFalse(verdict.study(dict(options=dict(given["options"], planner=given["planner"]))))
        with mock.patch.object(verdict, "STUDY", (*verdict.STUDY, "sight")):
            for f in (lambda: list(trial8.planning("sight")), lambda: trial8.choose("sight", "plans")):
                with self.assertRaisesRegex(ValueError, "still a study"):
                    f()

    def test_the_order_and_who_is_in_it(self):
        pool = trial8.pool("sight")
        self.assertEqual(pool, sorted(pool, key=lambda k: hashlib.sha256(f"round8|sight|{k[0]}|{k[1]}".encode()).hexdigest()))
        self.assertEqual({*pool}, {k for k, (task, _) in unused.left().items() if task != "shelf"})
        self.stay("sight")
        self.assertEqual({unused.pool()[k][0] for k in trial8.pool("near")}, {"bowl", "plate"})
        self.assertNotEqual([k for k in pool if k in trial8.pool("near")], trial8.pool("near"))         # each step has an order of its own

    def test_four_of_each_task_and_no_more_than_eight_looked_at(self):
        pool, task = trial8.pool("sight"), unused.pool()
        cups, mugs, bins = ([k for k in pool if task[k][0] == t] for t in ("cup", "mug", "bin"))
        no = {*cups[1:3], *mugs[:6], bins[0]}
        refuse = lambda k: "no_path" if pool[k] in no else None
        self.given(first=self.planned("sight", refuse, refuse), rest=self.planned("sight", refuse, refuse, more=(5, 8)))
        with self.assertRaisesRegex(ValueError, "cup: 3 of 5 looked at so far, 8 may be: python -m plant.trial8 plans sight 5 8"):
            trial8.choose("sight", "first")
        said = self.say(trial8.choose, "sight", "first", "rest")
        z = trial8.known("sight")
        self.assertEqual(z["tasks"], {t: 2 if t == "mug" else 4 for t in trial8.STEPS["sight"]["tasks"]})
        self.assertEqual((z["acts"], z["looked"]), (54, 11 * 4 + 6 + 8 + 5))
        self.assertEqual({tuple(k) for k in z["no_plan"]}, no)
        self.assertEqual([tuple(k) for k in z["run"]], [k for k in pool if [*k] in z["run"]])           # in the order of the rule, so the first 5 are not five of one task
        self.assertIn("it acts on 54 of 63 requests looked at", said)
        with self.assertRaisesRegex(ValueError, "one draw"):
            trial8.choose("sight", "first", "rest")
        jobs = list(trial8.jobs("sight"))
        self.assertEqual(Counter((("sight" in p["options"]), tuple(p["conditions"])) for p in jobs), {(False, ("none", "mid", "firstbuild", "firstbuild-high")): 54, (True, ("none", "mid", "firstbuild", "firstbuild-high", "mid-turned", "firstbuild-turned")): 54})
        self.assertEqual({p["draw"] for p in trial8.jobs("sight", "again")}, {1})
        self.assertEqual({(p["hand"], p["wrist"]["mass"], p["wrist"]["plan"], p["wrist"]["cell"]) for p in trial8.jobs("sight", "drawn")}, {("cad_pair", "drawn", True, "honest")})
        self.assertEqual(len(list(trial8.jobs("sight", "drawn"))), 10)

    def test_a_request_with_a_plan_in_one_arm_only_is_run(self):
        pool = trial8.pool("sight")
        self.drawn("sight", lambda k: "no_path" if k == 0 else None, lambda k: "no_path" if k == 1 else None)
        z = trial8.known("sight")
        self.assertIn([*pool[0]], z["run"])
        self.assertIn([*pool[1]], z["run"])
        self.assertEqual((z["no_plan"], z["why"]["refusal"]), ([], 2))

    def test_too_few_requests(self):
        """near may look at every bowl and plate and act on two; both may find none at all."""
        self.stay("sight")
        said = self.drawn("near", acts=lambda k: k in (3, 50))
        self.assertIn(f"it acts on 2 of {len(trial8.pool('near'))} requests looked at", said)
        self.assertEqual(len(list(trial8.jobs("near"))), 4)
        win = lambda side, k, c: dict(ok=False) if not side and c == "mid" else None
        self.assertEqual(self.judged("near", win)[0], "not shown")
        said = self.say(trial8.read, "near", "ran", "write")
        self.assertIn("NOT SHOWN, fewer than 3 requests. It may stay only if nothing was lost: 0 lost", said)
        self.assertNotIn("near", trial8.kept())
        trial8.keep("near", "yes", "nothing lost")
        self.assertEqual(trial8.kept(), ["sight", "near"])
        self.stay("bins", "nearer")
        self.drawn("both", lambda k: "no_path", lambda k: "no_path")
        trial8.keep("both", "yes", "nothing was lost")
        self.assertEqual((trial8.known("both")["state"], trial8.known("both")["kept"], list(trial8.jobs("both"))), ("not shown", True, []))

    def test_what_was_not_shown_and_lost_something_goes_out(self):
        for where in ("mid", "firstbuild-turned"):
            self.stay("sight")
            trial8.file("near").unlink(missing_ok=True)
            self.drawn("near", acts=lambda k: k < 2)
            self.given(ran=self.ran("near", lambda side, k, c: dict(ok=False) if (side, k, c) == (1, 0, where) else None))
            self.say(trial8.read, "near", "ran", "write")
            self.assertEqual((trial8.known("near")["state"], trial8.known("near")["kept"]), ("not shown", False))
            with self.assertRaisesRegex(ValueError, "lost something"):
                trial8.keep("near", "yes", "because")

    def test_what_has_no_plan_goes_to_nearer_and_what_ran_is_gone_for_all(self):
        known = {tuple(k) for k in trial8.PLAN["known_without_a_plan"]}
        refuse = lambda k: "no_path" if k % 9 == 0 else None
        self.given(plans=self.planned("sight", refuse, refuse, more=(0, 8)))
        self.say(trial8.choose, "sight", "plans")
        z = trial8.known("sight")
        trial8.save("sight", dict(z, state="stays", kept=True))
        with self.assertRaisesRegex(ValueError, "near, bins will find"):
            trial8.pool("nearer")
        self.stay("near", "bins")
        pool = {*trial8.pool("nearer")}
        self.assertEqual(pool, (known | {tuple(k) for k in z["no_plan"]}) - {tuple(k) for k in z["run"]})
        self.assertFalse({tuple(k) for k in z["run"]} & {*trial8.pool("near"), *trial8.pool("bins"), *pool})
        self.assertFalse([k for k in pool if unused.pool()[k][0] == "shelf"])
        self.assertTrue(all(p["refused"] for p in trial8.planning("nearer")))
        self.drawn("nearer", lambda k: "no_path", lambda k: "no_path" if k % 4 else None)
        n = trial8.known("nearer")
        self.assertEqual(n["acts"], len(range(0, len(pool), 4)))
        trial8.save("nearer", dict(n, state="stays", kept=True))
        self.assertEqual({*trial8.pool("both")}, {k for k in pool if unused.pool()[k][0] in ("bowl", "plate", "bin") and [*k] not in n["run"]})

    def test_steps_that_run_at_the_same_time_have_the_same_base(self):
        with self.assertRaisesRegex(ValueError, "near waits for sight"):
            trial8.arms("near")
        self.stay("sight")
        first = self.planned("bins")
        self.stay("near")                       # read while the plans of bins were made
        self.given(plans=first)
        self.say(trial8.choose, "bins", "plans")
        self.assertEqual((trial8.known("bins")["base"], trial8.known("bins")["tasks"], trial8.arms("bins")[1][0]), (["sight"], dict(bin=20), trial8.arm(["sight"])))
        self.assertEqual({len(p["conditions"]) for p in trial8.jobs("bins")}, {6})       # both arms look
        self.stay("nearer")
        self.assertEqual(trial8.arms("both")[0], ["sight", "near", "nearer"])

    def test_without_sight_the_others_go_on_with_edge_and_both_does_not(self):
        self.stay(out=["sight"])
        self.assertIs(trial8.arms("near")[1][1]["planner"]["edge"], True)
        self.drawn("bins")
        self.assertEqual({len(p["conditions"]) for p in trial8.jobs("bins")}, {4})
        self.assertNotIn("turned", str(self.judged("bins", lambda *a: None)[2]))
        self.stay("nearer")
        with self.assertRaisesRegex(ValueError, "only tried on top of sight"):
            trial8.arms("both")


class Bar(Fake):
    def setUp(self):
        super().setUp()
        self.drawn("sight")

    def test_each_part_of_the_bar(self):
        """A win at mid with both cameras, and then one thing more."""
        win = lambda side, k, c: dict(ok=False) if side == 0 and k == 0 and c == "mid" else None
        turned = {"mid-turned": "mid", "firstbuild-turned": "firstbuild"}
        def also(side, k, c, **what):
            return lambda s, i, n: what if (s, i, n) == (side, k, c) else win(s, i, n)
        for result, state, missed in ((win, "stays", []), (lambda *a: None, "out", [0, 6]), (also(1, 1, "firstbuild", ok=False), "out", [0]), (also(1, 1, "none", ok=False), "out", [2]), (also(1, 1, "firstbuild-high", ok=False), "out", [3]),
                                      (also(1, 1, "none", press=11.), "out", [1]), (also(1, 1, "none", press=9.9), "stays", []), (also(1, 1, "firstbuild-high", ok=True, refusal="no_path"), "out", [4]),
                                      (also(1, 1, "mid-turned", ok=False), "out", [6]), (also(1, 1, "firstbuild-turned", ok=True, broke="controller"), "out", [5]), (also(1, 1, "mid-turned", press=30.), "stays", [])):
            got, out, lines, *_ = self.judged("sight", result)
            self.assertEqual((got, out), (state, missed), lines)
        self.assertEqual({*trial8.TURNED.values()}, {*turned})

    def test_the_turned_camera_stands_in_the_same_line_and_the_arm_without_sight_counts_for_both(self):
        result = lambda side, k, c: dict(ok=False) if not side and k < 5 and c == "firstbuild" or side and k < 2 and c == "firstbuild-turned" else dict(press=12.) if side and k == 0 and c == "firstbuild" else None
        *_, lines, _, _, said = self.judged("sight", result)
        self.assertIn("firstbuild: with touch 51 -> 56 of 56 (turned camera 51 -> 54), of these above 10 N 0 -> 1 (turned 0 -> 0)", said)
        self.assertIn("5 won, 0 lost (turned camera 3 won, 0 lost)", lines[0][1])
        self.assertIn("with the turned camera it wins more than it loses at mid and firstbuild together: 3 won, 0 lost", lines[-1][1])
        for word in ("22 N", "nothing can break", "29 forms", "a camera that stands elsewhere", "ASSUMED: (this step) "):
            self.assertIn(word, said)

    def test_a_press_is_named(self):
        said = self.judged("sight", lambda side, k, c: dict(press=17.3) if side and k == 3 and c == "mid" else None)[-1]
        k = trial8.known("sight")["run"][3]
        self.assertRegex(said, f"newly above 10 N: \\w+ {k[0]} {k[1]} \\(17.3 N, Land\\)")

    def test_a_lost_run_and_a_refusal_are_named(self):
        said = self.judged("sight", lambda side, k, c: dict(ok=False) if side and k == 3 and c == "mid" else dict(ok=False, refusal="no_path") if side and k == 4 else None)[-1]
        run = trial8.known("sight")["run"]
        self.assertRegex(said, f" lost: .*{run[3][0]} {run[3][1]} \\(slip\\)")
        self.assertRegex(said, f"newly refused: \\w+ {run[4][0]} {run[4][1]}")

    def test_what_missed_does_not_come_back(self):
        self.given(ran=self.ran("sight", lambda *a: None))
        self.assertEqual(self.say(trial8.read, "sight", "ran", "write").strip().splitlines()[-1], "sight: OUT")
        self.assertEqual((trial8.known("sight")["kept"], trial8.known("sight")["counts"]["mid-turned"]["before"]), (False, 56))
        with self.assertRaisesRegex(ValueError, "one that misses its bar goes out"):
            trial8.keep("sight", "yes", "because")
        with self.assertRaisesRegex(ValueError, "written already"):
            self.say(trial8.read, "sight", "ran", "write")
        self.assertIn("sight   out acts on 56 of 56 kept: False", self.say(trial8.state))

    def test_no_step_stays_unread(self):
        with self.assertRaisesRegex(ValueError, "not read"):
            trial8.keep("sight", "yes", "because")

    def test_a_list_that_is_not_the_steps_is_refused(self):
        batch = self.ran("sight", lambda *a: None)
        self.given(short=batch[:-1], other=[*batch, dict(batch[0], params=dict(batch[0]["params"], index=999))], two=[dict(batch[0], commit="y"), *batch[1:]])
        for name, why in (("short", "not finished: 1 of 112"), ("other", "not in the list"), ("two", "more than one commit")):
            with self.assertRaisesRegex(ValueError, why):
                trial8.rows("sight", name)

    def test_a_run_without_the_check_of_its_frames_is_no_score(self):
        """Every way in which a finished job of the arm with sight can't stand in a count. The arm without it takes no frame and needs none."""
        batch = self.ran("sight", lambda side, k, c: dict(ok=False, refusal="no_path") if k == 1 else dict(ok=False, broke="controller") if k == 2 and c == "mid" else None)
        i = next(i for i, x in enumerate(batch) if "sight" in x["params"]["options"])
        self.given(ran=batch)
        trial8.rows("sight", "ran")
        other = next(x for x in batch if "sight" not in x["params"]["options"])
        self.assertNotIn("frames", other["record"]["runs"][0]["metrics"])
        def spoil(f):
            some = plain(batch)
            f(some[i], some[i]["record"]["runs"][0]["metrics"])
            return some
        for f, why in ((lambda x, m: m.pop("frames"), "none (is a study|looks and has no check of its frames)"), (lambda x, m: m["frames"].update(planned=2), "no check of its frames"), (lambda x, m: m["frames"].pop("exposed"), "0 frames exposed"),
                       (lambda x, m: m["frames"].update(exposed=[3., 5.]), "2 frames exposed, 1 given and 1 with"), (lambda x, m: m["frames"].update(given=2), "1 frames exposed, 2 given"), (lambda x, m: m.pop("sight"), "0 with their true errors"),
                       (lambda x, m: x.update(entry="study17.trial:one"), "ran as study17.trial:one and not as score.run:one"), (lambda x, m: x["record"]["runs"][0]["request"].update(study=True), "none is a study")):
            self.given(ran=spoil(f))
            with self.assertRaisesRegex(ValueError, why + ".*It is no score"):
                trial8.rows("sight", "ran")
        def cut(x, m):                          # the run ended between the exposure and the step that hands the frame over
            m["frames"].update(exposed=[3., 5.])
            m["sight"] *= 2
        self.given(ran=spoil(cut))
        trial8.rows("sight", "ran")

    def test_the_list_with_other_errors_is_a_study_and_nothing_else(self):
        batch = self.ran("sight", lambda *a: None, "again")
        self.given(ran=batch)
        trial8.rows("sight", "ran", "again")
        batch[0]["record"]["runs"][0]["request"]["study"] = False
        self.given(ran=batch)
        with self.assertRaisesRegex(ValueError, "none is no study"):
            trial8.rows("sight", "ran", "again")

    def broken(self, side, attempt=2, result=lambda side, k, c: dict(ok=False) if (side, k, c) == (0, 3, "mid") else None):
        """The list with one job of request 0 without a result."""
        batch, both = self.ran("sight", result), plain(trial8.arms("sight")[1])
        i = next(i for i, x in enumerate(batch) if x["params"]["planner"] == both[side]["planner"] and [x["params"]["set"], x["params"]["index"]] == trial8.known("sight")["run"][0])
        batch[i].update(status="timeout", record=None, attempt=attempt)
        self.given(ran=batch)
        return trial8.judge("sight", trial8.counts(*trial8.rows("sight", "ran")))

    def test_a_broken_job_never_helps_the_step(self):
        self.broken(1, attempt=1)
        with self.assertRaisesRegex(ValueError, "no result after one try: .*simq retry ran"):
            self.say(trial8.read, "sight", "ran")
        state, lines, lost, _ = self.broken(1)
        self.assertEqual((state, lost, lines[5][0]), ("out", 6, False))                    # six conditions of one job
        self.assertIn("6 runs (without the step 0)", lines[5][1])
        state, lines, lost, _ = self.broken(0)
        self.assertEqual((state, lost), ("stays", 0))                                      # the base counts as delivered there, so nothing is won by it
        self.assertIn("1 won, 0 lost (turned camera 1 won, 0 lost)", lines[0][1])
        self.assertIn("(without the step 4)", lines[5][1])                                 # and not six: its runs stand for both cameras
        self.assertEqual(self.broken(0, result=lambda *a: None)[0], "out")

    def test_a_program_of_the_base_that_breaks_is_named_and_the_bar_is_printed_twice(self):
        self.given(ran=self.ran("sight", lambda side, k, c: dict(ok=False, broke="controller") if (side, k, c) == (0, 0, "mid") else None))
        said = self.say(trial8.read, "sight", "ran", "write")
        self.assertIn("as if the programs that broke had delivered too: OUT", said)
        z = trial8.known("sight")
        self.assertEqual((z["state"], z["as_if_these_had_delivered"]["state"], len(z["base_broke"])), ("stays", "out", 1))


class Others(Fake):
    """The bars that are not the one of the step sight."""

    def setUp(self):
        super().setUp()
        self.stay("sight", "near")

    def test_bins_have_the_bar_of_press(self):
        self.drawn("bins")
        press = lambda n: lambda side, k, c: dict(press=20.) if c == "mid" and k < (9 if not side else n) else None
        for n, state in ((6, "stays"), (7, "out")):
            self.assertEqual(self.judged("bins", press(n))[0], state)
        for where, missed in (("firstbuild-high", [0, 3]), ("none", [0, 2]), ("mid-turned", [])):
            self.assertEqual(self.judged("bins", lambda side, k, c: dict(ok=False) if (side, k, c) == (1, 9, where) else press(2)(side, k, c))[1], missed, where)
        self.assertEqual(self.judged("bins", lambda *a: None)[0], "out")                 # nothing to fall
        # a press that nobody could read helps neither side
        batch = self.ran("bins", press(6))
        i = next(i for i, x in enumerate(batch) if "pace" not in x["params"]["planner"] and [x["params"]["set"], x["params"]["index"]] == trial8.known("bins")["run"][0])
        batch[i].update(status="timeout", record=None, attempt=2)
        self.given(ran=batch)
        self.assertIn("by at least a third: 8 to 5", trial8.judge("bins", trial8.counts(*trial8.rows("bins", "ran")))[1][1][1])

    def refused(self, step):
        self.stay("bins")
        self.drawn(step, lambda k: "no_path", lambda k: None if k < 10 else "no_path")

    def test_refused_requests_have_a_bar_of_their_own_and_the_old_sentence_beside_it(self):
        self.refused("nearer")
        self.assertEqual(trial8.known("nearer")["acts"], 10)
        def result(press):                      # 40 runs won, so 8 of them may press
            return lambda side, k, c: dict(ok=False, refusal="no_path") if not side else dict(press=15., nearer=True) if 4 * k + trial8.CONDITIONS.index(c.replace("-turned", "")) < press else dict(nearer=True)
        for press, state, missed in ((0, "stays", []), (8, "stays", []), (9, "out", [1])):
            got, out, lines, beside, *_ = self.judged("nearer", result(press))
            self.assertEqual((got, out, beside), (state, missed, [(press == 0, f"delivered runs above 10 N do not rise: 0 to {press} (turned camera 0 to {sum(4 * k + i < press for k in range(10) for i in (1, 2))})")]), lines)
        self.given(ran=self.ran("nearer", result(8)))
        said = self.say(trial8.read, "nearer", "ran", "write")
        self.assertIn("by the old sentence of the bar, which decides nothing here, MISSED: delivered runs above 10 N do not rise: 0 to 8", said)
        self.assertIn("at most one in five press above 10 N: 8 of 40", said)
        self.assertIn("4 of 27", said)
        self.assertIn("nearer acted on 10 requests. Without them, with touch: none 0 -> 0 of 0", said)
        self.assertRegex(said, "ASSUMED: \\(this step\\) .*0.30 m farther in")
        k = trial8.known("nearer")["run"][1]
        self.assertRegex(said, f"newly delivered and above 10 N: .*{k[0]} {k[1]} \\(15.0 N, Land\\)")
        self.assertEqual((trial8.known("nearer")["kept"], trial8.known("nearer")["old_sentence"]), (True, ["MISSED: delivered runs above 10 N do not rise: 0 to 8 (turned camera 0 to 4)"]))

    def test_a_refused_request_that_loses_nothing_can_still_miss(self):
        self.refused("nearer")
        self.assertEqual(self.judged("nearer", lambda side, k, c: dict(ok=False, refusal=None if side else "no_path"))[1], [0])

    def test_near_names_every_press_above_20(self):
        trial8.file("near").unlink()
        self.drawn("near", acts=lambda k: k < 5)
        said = self.judged("near", lambda side, k, c: dict(press=21. + side, ok=k > 0) if k < 2 and c == "none" else None)[-1]
        self.assertRegex(said, "every run above 20 N without the step: .* none 21.0 N")
        self.assertRegex(said, "every run above 20 N with the step: .*22.0 N \\(not delivered\\)")


class Used(Fake):
    """Planning alone, on requests of the open sets that many have run."""

    def plan(self, step, names, *requests, **more):
        both = [plain(trial8.arm(x)) for x in names]
        return trial8.plans(dict(step=step, requests=[*map(list, requests)], arms=both, **more))["plans"]

    def test_a_shelf_plans_as_candidate_7_and_a_mug_without_edge(self):
        shelf, mug = self.plan("sight", ([], trial8.STEPS), ("dev150", 39), ("dev150", 1))
        self.assertEqual((shelf["task"], shelf["acts"], shelf["a"]["refusal"]), ("shelf", [], None))
        self.assertEqual((mug["task"], mug["a"]["edge"], mug["b"]["edge"]), ("mug", ["ay"], None))
        self.assertTrue(shelf["a"]["edge"])

    def test_the_frame_from_farther_in_is_asked_for_where_there_is_no_plan(self):
        no, yes = self.plan("nearer", (["sight"], ["sight", "nearer"]), ("once02", 57), ("dev150", 0), refused=True)
        self.assertEqual((bool(no["a"]["refusal"]), no["b"]["refusal"], no["acts"][0]), (True, None, "refusal"))
        self.assertEqual((yes["a"]["refusal"], yes["acts"]), (None, []))


if __name__ == "__main__":
    unittest.main()
