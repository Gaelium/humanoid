"""The tool of round 7 for trials (plant/trial7.py) and its plan. Planning alone and made-up results, no physics, and no fresh request is looked at."""
from collections import Counter
import contextlib
import dataclasses
import inspect
import io
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest import mock

from control import centre, feel, force, gentle
from plant import candidate, candidate6, trial7
from score import controllers, sets


class Plan(unittest.TestCase):
    def test_round_6_is_the_base_and_every_switch_is_one_that_the_code_knows(self):
        self.assertEqual(trial7.arm([]), dict(options=candidate.OPTIONS, planner=candidate6.PLANNER["camera"]))
        planner = {*re.findall(r'options\.pop\("(\w+)"', inspect.getsource(controllers._plan)), *controllers.LAST, *inspect.signature(controllers.camera).parameters}
        parts = dict(feel=feel, centre=centre, gentle=gentle)
        for name, s in trial7.STEPS.items():
            self.assertLessEqual({*s["planner"]}, planner, name)
            for k, v in s["options"].items():
                self.assertLessEqual({*v}, {f.name for f in dataclasses.fields(parts[k].Settings)}, name)
            self.assertLessEqual({*(s["planner"].get("force") or {})}, {*inspect.signature(force.tighten).parameters})
            self.assertLessEqual({*s["needs"], *s["after"]}, {*trial7.STEPS})
            self.assertTrue(s["question"].endswith("?") and s["expected"], name)
        every = trial7.arm(list(trial7.STEPS))
        self.assertEqual(every["planner"]["force"], dict(box=20., near=22.))
        self.assertEqual(every["options"]["feel"], dict(beside=.015, net=True, far=True, over=True))
        self.assertEqual({k: v for k, v in every["options"].items() if k == "guard"}, dict(guard=candidate.OPTIONS["guard"]))
        self.assertEqual(candidate.OPTIONS, dict(feel=dict(beside=.015, net=True), centre=True, gentle=True, guard=dict(watch=True)))          # and round 6 itself stays as it was

    def test_what_must_not_be_combined(self):
        needs = {k: s["needs"] for k, s in trial7.STEPS.items()}
        for k in ("far", "both", "shelf"):         # on the second attempt at pressing less, because the first one is out
            self.assertEqual((needs[k], trial7.STEPS[k]["after"]), (["press2"], ["press2"]))
        self.assertEqual((needs["press2"], trial7.STEPS["press2"]["after"], trial7.STEPS["press2"]["bar"]), ([], ["press"], "press"))
        for k in ("near", "over"):
            self.assertIn("far", needs[k])
        self.assertEqual((trial7.STEPS["carton"]["options"], trial7.STEPS["carton"]["planner"]), (dict(centre=dict(share=.03)), dict(force=dict(box=20.))))
        self.assertEqual(trial7.STEPS["loft"]["from"][0]["tasks"], ["scrubber"])

    def test_steps_tried_at_once_touch_different_tasks(self):
        first = [k for k, s in trial7.STEPS.items() if not s["after"]]
        tasks = [t for k in first for t in {t for f in trial7.STEPS[k]["from"] for t in f["tasks"]}]
        self.assertEqual(sorted(first), ["carton", "dry", "loft", "press", "spoon"])
        self.assertEqual(len(tasks), len({*tasks}))
        self.assertTrue(trial7.STEPS["both"]["refused"] and trial7.STEPS["shelf"]["refused"])          # these two act only where far and deeper cannot

    def test_the_rooms_of_the_detector(self):
        rooms = trial7.rooms()
        self.assertEqual((len(rooms), len({s for *_, s in rooms})), (300, 300))
        self.assertEqual(sum(c not in sets.FAMILIAR for _, c, _ in rooms), 204)
        self.assertEqual({*Counter(t for t, *_ in rooms).values()}, {25})
        self.assertTrue(all(75_000_000 <= s < 75_000_300 for *_, s in rooms))
        self.assertGreater(75_000_000, max(s for *_, s in sets.public()) + 1_000_003)


class Fake(unittest.TestCase):
    """A folder of its own for what the tool writes, and results that nobody ran."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        p = mock.patch.object(trial7, "OUT", Path(d.name) / "r7")
        p.start()
        self.addCleanup(p.stop)

    def given(self, batches):
        p = mock.patch("simq.store.results", lambda name: json.loads(json.dumps(batches[name])))
        p.start()
        self.addCleanup(p.stop)

    def say(self, f, *a):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            f(*a)
        return out.getvalue()

    def planned(self, step, acts, *more):
        return [dict(params=p, status="done", record=dict(plans=[dict(set=n, index=i, task="palmbrush", familiar=True, a=dict(refusal=None), b=dict(refusal=None), acts=["path"] * acts(k + p["first"])) for k, (n, i) in enumerate(p["requests"])]))
                for p in json.loads(json.dumps(list(trial7.planning(step, *more))))]

    def ran(self, step, result, kind="first"):
        """result(side, k, condition) -> what differs from a delivered run without a press."""
        out, both = [], trial7.arms(step)[1]
        for p in json.loads(json.dumps(list(trial7.jobs(step, kind)))):
            side, k = int(p["planner"] == both[1]["planner"] and p["options"] == both[1]["options"]), trial7.known(step)["run"].index([p["set"], p["index"]])
            runs = []
            for c in trial7.CONDITIONS:
                z = dict(dict(ok=True, press=1., refusal=None, broke=None), **(result(side, k, c) or {}))
                runs.append(dict(condition=dict(name=c), delivered_with_touch=z["ok"], executed=z["refusal"] is None, refusal=z["refusal"], cause="" if z["ok"] else "slip", hashes=dict(path=str(side), final=str(side)),
                                 request=dict(task="palmbrush", familiar=k % 2 == 0), metrics=dict(end_s=40. + side, broke=z["broke"], press=dict(peak_N=z["press"], push_N=1., phase="Land", thing="table"))))
            out.append(dict(params=p, status="done", commit="x", record=dict(runs=runs)))
        return out


class Draw(Fake):
    def test_the_order_and_who_is_in_it(self):
        pool = trial7.pool("dry")
        self.assertEqual(len(pool), 66)                                 # 40 of the fresh block, 26 of the public homes
        self.assertEqual({sets.request(*k)["task"] for k in pool}, {"palmbrush"})
        used = json.loads(trial7.USED.read_text())
        self.assertFalse([k for k in pool if k[1] in used.get(k[0], ())])
        for k in (("homesfour", 239), ("homesfive", 118), ("homesfive", 298), ("homesfive", 299)):      # run by the judge of the studies
            self.assertIn(k[1], used[k[0]])
        import hashlib
        self.assertEqual(pool, sorted(pool, key=lambda k: hashlib.sha256(f"round7|dry|{k[0]}|{k[1]}".encode()).hexdigest()))
        self.assertTrue(all(sets.request(*k)["cell"] in ("room", "both") for k in trial7.pool("shelf")))
        self.assertEqual({s: len(trial7.pool(s)) for s in ("press", "press2", "beside", "far", "shelf")}, dict(press=180, press2=180, beside=206, far=120, shelf=56))

    def test_the_first_twenty_on_which_it_acts(self):
        pool = trial7.pool("dry")
        self.given(dict(all=self.planned("dry", lambda k: k % 3 == 0), some=self.planned("dry", lambda k: k % 3 == 0, 0, 20)))
        with self.assertRaisesRegex(ValueError, "7 of 20 looked at so far, 66 may be: python -m plant.trial7 plans dry 20 66"):
            trial7.choose("dry", "some")
        said = self.say(trial7.choose, "dry", "all")
        z = trial7.known("dry")
        self.assertEqual([tuple(k) for k in z["run"]], pool[:58:3])
        self.assertEqual((z["looked"], z["acts"], z["could"], z["base"]), (58, 20, 66, []))
        self.assertIn("it acts on 20 of 58 requests looked at (66 could be)", said)
        with self.assertRaisesRegex(ValueError, "one draw"):
            trial7.choose("dry", "all")
        jobs = list(trial7.jobs("dry"))
        self.assertEqual((len(jobs), {tuple(p["conditions"]) for p in jobs}), (40, {("none", "mid", "firstbuild", "firstbuild-high")}))
        self.assertEqual([p["planner"].get("dry", False) for p in jobs], [False, True] * 20)
        self.assertEqual({p["draw"] for p in trial7.jobs("dry", "again")}, {1})
        drawn = list(trial7.jobs("dry", "drawn"))
        self.assertEqual((len(drawn), {(p["hand"], p["wrist"]["mass"], p["wrist"]["plan"], p["wrist"]["cell"]) for p in drawn}), (10, {("cad_pair", "drawn", True, "honest")}))

    def test_a_request_that_ran_for_one_step_is_not_fresh_for_the_next(self):
        trial7.OUT.mkdir()
        first = trial7.pool("far")[:5]
        trial7.save("press", dict(step="press", base=[], run=first, kept=True))
        self.assertFalse({*first} & {*trial7.pool("far")})
        self.assertEqual(len(trial7.pool("far")), 115)

    def test_a_step_waits_for_what_it_needs(self):
        with self.assertRaisesRegex(ValueError, "press2 waits for press"):
            trial7.arms("press2")
        trial7.keep("press", "no", "a test")
        with self.assertRaisesRegex(ValueError, "only tried on top of press2"):
            trial7.arms("far")
        trial7.keep("press2", "yes", "a test")
        base, (a, b) = trial7.arms("far")
        self.assertEqual((base, a["options"]["gentle"], b["options"]["feel"].get("far"), a["options"]["feel"].get("far")), (["press2"], trial7.STEPS["press2"]["options"]["gentle"], True, None))
        with self.assertRaisesRegex(ValueError, "beside waits for dry"):
            trial7.arms("beside")
        trial7.keep("press2", "no", "a test")
        with self.assertRaisesRegex(ValueError, "only tried on top of press2"):
            trial7.arms("far")

    def test_a_step_that_acts_on_nothing_is_not_shown(self):
        self.given(dict(plans=self.planned("dry", lambda k: False)))
        self.say(trial7.choose, "dry", "plans")
        trial7.keep("dry", "yes", "nothing was lost")
        self.assertEqual((trial7.known("dry")["state"], trial7.known("dry")["kept"], list(trial7.jobs("dry"))), ("not shown", True, []))

    def test_the_base_is_what_had_stayed_when_the_planning_was_asked_for(self):
        self.given(dict(plans=self.planned("dry", lambda k: True)))
        trial7.keep("press", "yes", "read while the plans of dry were made")
        self.say(trial7.choose, "dry", "plans")
        self.assertEqual((trial7.known("dry")["base"], trial7.arms("dry")[1][0]), ([], trial7.arm([])))


class Bar(Fake):
    def read(self, result, step="dry", acts=lambda k: True, kind="first"):
        if not trial7.known(step):
            self.given(dict(plans=self.planned(step, acts)))
            self.say(trial7.choose, step, "plans")
        self.given(dict(ran=self.ran(step, result, kind)))
        a, b = trial7.rows(step, "ran", kind)
        said = self.say(trial7.show, step, a, b, kind)
        return *trial7.judge(step, trial7.counts(a, b)), said

    def test_each_part_of_the_bar(self):
        lose = lambda *where: lambda side, k, c: dict(ok=False) if (side, k, c) in where else None
        for result, state, part in ((lose((0, 0, "firstbuild")), "stays", None), (lose(), "out", 0), (lose((0, 0, "firstbuild"), (1, 1, "mid")), "out", 0),
                                    (lose((0, 0, "firstbuild"), (0, 1, "mid"), (1, 2, "none")), "out", 2), (lose((0, 0, "firstbuild"), (1, 1, "firstbuild-high")), "out", 3),
                                    (lose((0, 0, "firstbuild"), (1, 1, "firstbuild-high"), (0, 2, "firstbuild-high")), "stays", None),
                                    (lambda side, k, c: dict(ok=False) if (side, k, c) == (0, 0, "mid") else dict(press=11.) if (side, k, c) == (1, 4, "none") else None, "out", 1),
                                    (lambda side, k, c: dict(ok=False) if (side, k) == (0, 0) else dict(ok=False, refusal="no_path") if (side, k) == (1, 5) and c == "firstbuild-high" else None, "out", 4),
                                    (lambda side, k, c: dict(ok=False) if (side, k) == (0, 0) else dict(ok=False, broke="controller") if (side, k, c) == (1, 5, "firstbuild-high") else None, "out", 5)):
            got, lines, lost, _ = self.read(result)
            self.assertEqual(got, state, lines)
            if part is not None:
                self.assertEqual([i for i, (good, _) in enumerate(lines) if not good], [part], lines)

    def test_a_press_counts_only_where_the_run_is_delivered_and_one_from_a_refused_request_is_named(self):
        *_, said = self.read(lambda side, k, c: dict(ok=False, press=50.) if k == 3 else dict(ok=False, refusal="no_path") if (side, k) == (0, 0) else dict(press=12.) if k == 0 else None)
        self.assertIn("firstbuild: with touch 18 -> 19 of 20, of these above 10 N 0 -> 1", said)
        self.assertRegex(said, "of these without a plan before: palmbrush .* \\(12.0 N, Land\\)")
        self.assertIn("22 N", said)
        self.assertIn("nothing can break", said)

    def test_the_press_step_has_a_bar_of_its_own(self):
        press = lambda n: lambda side, k, c: dict(press=20.) if c == "mid" and k < (9 if not side else n) else None
        for n, state in ((6, "stays"), (7, "out")):
            self.assertEqual(self.read(press(n), "press")[0], state)
        self.assertEqual(self.read(lambda side, k, c: dict(ok=False) if (side, k, c) == (1, 9, "firstbuild-high") else press(2)(side, k, c), "press")[0], "out")
        self.assertEqual(self.read(lambda *a: None, "press")[0], "out")                 # nothing to fall

    def test_fewer_than_three_requests(self):
        result = lambda side, k, c: dict(ok=False) if not side and c == "firstbuild" else None
        self.assertEqual(self.read(result, acts=lambda k: k < 2)[0], "not shown")
        said = self.say(trial7.read, "dry", "ran", "write")
        self.assertIn("NOT SHOWN, fewer than 3 requests", said)
        self.assertNotIn("kept", trial7.known("dry"))
        self.assertEqual(trial7.kept(), [])
        trial7.keep("dry", "yes", "nothing lost")
        self.assertEqual(trial7.kept(), ["dry"])

    def test_what_missed_does_not_come_back(self):
        self.read(lambda side, k, c: None)
        self.assertEqual(self.say(trial7.read, "dry", "ran", "write").strip().splitlines()[-1], "dry: OUT")
        self.assertEqual((trial7.known("dry")["kept"], trial7.known("dry")["counts"]["mid"]["before"]), (False, 20))
        with self.assertRaisesRegex(ValueError, "missed its bar"):
            trial7.keep("dry", "yes", "because")
        with self.assertRaisesRegex(ValueError, "written already"):
            self.say(trial7.read, "dry", "ran", "write")
        self.assertIn("dry     out acts on 20 of 20 kept: False", self.say(trial7.state))

    def test_a_job_without_a_result_is_broken_and_a_list_that_is_not_the_steps_is_refused(self):
        self.read(lambda side, k, c: dict(ok=False) if (side, k) == (0, 0) else None)
        batch = self.ran("dry", lambda side, k, c: dict(ok=False) if (side, k) == (0, 0) else None)
        batch[3].update(status="timeout", record=None)
        self.given(dict(ran=batch, short=batch[:-1], other=[*batch, dict(batch[0], params=dict(batch[0]["params"], index=999))], two=[dict(batch[0], commit="y"), *batch[1:]]))
        state, lines, _ = trial7.judge("dry", trial7.counts(*trial7.rows("dry", "ran")))
        self.assertEqual((state, lines[-1][0]), ("out", False))
        for name, why in (("short", "not finished: 1 of 40"), ("other", "not in the list"), ("two", "more than one commit")):
            with self.assertRaisesRegex(ValueError, why):
                trial7.rows("dry", name)

    def test_a_job_of_the_base_without_a_result_never_helps_the_step(self):
        """Found by the separate reader of the foundation: it counted as a win."""
        def ran(step, result, **how):
            batch = self.ran(step, result)
            both = trial7.arms(step)[1]
            i = [i for i, x in enumerate(batch) if x["params"]["planner"] == both[0]["planner"] and x["params"]["options"] == both[0]["options"]][0]     # request 0, base arm
            batch[i].update(status="timeout", record=None, **how)
            self.given(dict(ran=batch))
        self.read(lambda *a: None)
        ran("dry", lambda *a: None, attempt=1)
        with self.assertRaisesRegex(ValueError, "no result after one try: .*simq retry ran"):
            self.say(trial7.read, "dry", "ran")
        for result, won in ((lambda *a: None, 0), (lambda side, k, c: dict(ok=False) if (side, k, c) == (1, 1, "mid") else None, 0), (lambda side, k, c: dict(ok=False) if (side, k, c) == (0, 1, "mid") else None, 1)):
            ran("dry", result, attempt=2)
            state, lines, _ = trial7.judge("dry", trial7.counts(*trial7.rows("dry", "ran")))
            self.assertEqual(state, "stays" if won else "out", lines)
            self.assertIn(f"{won} won", lines[0][1])
        said = self.say(trial7.read, "dry", "ran")
        self.assertIn("broken without the step: ", said)
        press = lambda n: lambda side, k, c: dict(press=20.) if c == "mid" and k < (9 if not side else n) else None
        self.read(press(6), "press")
        ran("press", press(6), attempt=2)
        state, lines, _ = trial7.judge("press", trial7.counts(*trial7.rows("press", "ran")))
        self.assertIn("by at least a third: 8 to 5", lines[1][1])           # the pair counts on neither side
        self.assertEqual(state, "stays")

    def test_a_program_of_the_base_that_breaks_is_named_and_the_bar_is_printed_twice(self):
        self.read(lambda *a: None)
        self.given(dict(ran=self.ran("dry", lambda side, k, c: dict(ok=False, broke="controller") if (side, k, c) == (0, 0, "mid") else None)))
        said = self.say(trial7.read, "dry", "ran", "write")
        self.assertIn("as if the programs that broke had delivered too: OUT", said)
        z = trial7.known("dry")
        self.assertEqual((z["state"], z["as_if_these_had_delivered"]["state"], len(z["base_broke"])), ("stays", "out", 1))

    def test_what_is_taken_for_true_stands_beside_the_numbers(self):
        said = self.read(lambda *a: None)[-1]
        self.assertIn("ASSUMED: (this step) the switch dry takes the proportions", said)
        self.assertIn("ASSUMED: the switch tops takes", said)

    def test_the_other_two_lists_are_read_without_a_bar(self):
        said = self.read(lambda side, k, c: None, kind="first")[-1]
        said = self.read(lambda side, k, c: dict(ok=False) if (side, k, c) == (1, 0, "mid") else None, kind="again")[-1]
        self.assertIn("other hidden errors, a study", said)
        self.assertIn("mid: with touch 20 -> 19 of 20", said)
        self.assertIn("5 requests", self.read(lambda side, k, c: None, kind="drawn")[-1])

    def test_their_counts_stand_beside_the_outcome_and_are_written_once(self):
        self.read(lambda side, k, c: dict(ok=False) if (side, k, c) == (0, 0, "mid") else None)
        self.say(trial7.read, "dry", "ran", "write")
        self.given(dict(more=self.ran("dry", lambda side, k, c: dict(ok=False) if (side, k, c) == (1, 1, "firstbuild") else None, "again")))
        self.say(trial7.look, "dry", "again", "more")
        self.assertNotIn("again", trial7.known("dry"))
        self.say(trial7.look, "dry", "again", "more", "write")
        trial7.note("dry", "the", "pad on the stock")
        z = trial7.known("dry")
        self.assertEqual((z["kept"], z["counts"]["mid"]["before"], z["again"]["counts"]["firstbuild"]["after"], z["again"]["requests"], z["again"]["other_state"], z["notes"]), (True, 19, 19, 20, 80, ["the pad on the stock"]))
        self.assertEqual(z["again"]["counts"]["firstbuild"]["lost"], [z["run"][1]])
        with self.assertRaisesRegex(ValueError, "written already"):
            self.say(trial7.look, "dry", "again", "more", "write")


class Acts(unittest.TestCase):
    """What counts as a change, on open development requests."""

    def test_names_of_what_differs(self):
        a = dict(refusal=None, path="p", effort=5., notes="n", feels=None, edge=None)
        self.assertEqual(trial7.differs(a, dict(a)), [])
        self.assertEqual(trial7.differs(a, dict(a), True), ["settings"])
        self.assertEqual(trial7.differs(a, dict(a, effort=22., notes="m"), True), ["effort", "notes"])
        refused = dict(a, refusal="no_path", path=None)
        self.assertEqual(trial7.differs(refused, dict(refused, notes="other"), True), [])
        self.assertEqual(trial7.differs(refused, a), ["refusal", "path"])

    def plan(self, step, *requests, base=()):
        both = [trial7.arm(base), trial7.arm([*base, step])]
        s = trial7.STEPS[step]
        return trial7.plans(json.loads(json.dumps(dict(step=step, requests=requests, arms=both, **{k: True for k in ("always", "sees", "refused") if s.get(k)}))))["plans"]

    def test_a_brush_that_goes_higher_and_the_stored_way_without(self):
        from robot.home_layout import FULL
        self.assertEqual(FULL[14], "palmbrush")
        x, = self.plan("dry", ("dev150", 14))
        self.assertTrue(x["acts"])
        self.assertNotEqual(x["a"]["path"], x["b"]["path"])
        self.assertEqual((x["task"], x["a"]["refusal"], x["b"]["refusal"]), ("palmbrush", None, None))

    def test_a_dish_that_gets_a_place_to_feel_at(self):
        """once03 2: no place close beside the bowl is free. far changes nothing in the program, only where the hand feels."""
        x, y = self.plan("far", ("once03", 2), ("dev150", 2), base=("press",))
        self.assertEqual((x["acts"], x["a"]["feels"]["why"], x["b"]["feels"]["far"]), (["feels"], "no checked place beside the dish", True))
        self.assertEqual(x["a"]["path"], x["b"]["path"])
        self.assertEqual(y["acts"], [])

    def test_the_estimate_is_asked_first_where_a_step_only_sees_more(self):
        x, y = self.plan("beside", ("once03", 11), ("dev150", 0))
        self.assertNotIn("same_estimate", x)
        self.assertEqual((y["same_estimate"], y["acts"]), (True, []))

    def test_the_detector_against_the_true_room(self):
        c = sets.request("once03", 11)
        x, = trial7.returns(dict(rooms=[[c["task"], c["cell"], c["seed"]]]))["returns"]
        found = [sum(f["found"] for f in x[k]["faces"]) for k in ("before", "after")]
        self.assertEqual((x["seen"], found[1] - found[0], x["after"]["false"]), (True, 1, 0))
        text = io.StringIO()
        with mock.patch("simq.store.results", lambda batch: [dict(status="done", record=dict(returns=[x]))]), contextlib.redirect_stdout(text):
            trial7.detector("b")
        old = {f["sign"] for f in x["before"]["faces"] if f["found"]}
        new, = [f for f in x["after"]["faces"] if f["found"] and f["sign"] not in old]
        for word in (f"sideways by at most {abs(new['error_y_mm']):.1f} mm", "Only the sideways place is judged", f"up to {abs(new['error_x_mm']):.0f} mm beside the true front end", f"leaves out at most {new['unmodeled_mm']:.1f} mm"):
            self.assertIn(word, text.getvalue())


if __name__ == "__main__":
    unittest.main()
