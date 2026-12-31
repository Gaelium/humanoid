"""Films: the replay must be the scored run, rules come before pictures, every frame says simulated, words agree with the record, real films
find their trials and are never written over. One second of physics, twice, and films of a few pictures made up here. No GPU."""
import ast
import base64
import contextlib
import copy
import datetime
import importlib
import inspect
import io
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

import mujoco as mj
from PIL import Image, ImageDraw
import numpy as np

import control
from bodies import cost
from control import force
import film as package
from film.__main__ import main as package_main
from film import beside, board, check, claim, clip, design, draw, hand as hands, look, match, mock, pairs, pick, proof, reel, replay as again, shoot, view, words
from plant import candidate, candidate6, candidate7, candidate8, trial9
from rig import g7 as sim, record
from robot.home import state_hash
from score import closed, conditions, controllers, leaks, press, sets, verdict, way
from simq import store
from tests.test_score_verdict import run as made
import bodies

ROOT = Path(__file__).resolve().parents[1]
PUSH = dict(t=12.3, phase="Release", part="alpad", held=False)
UTC = datetime.timezone.utc
CLAIM = "score/results/claim-r6.json"          # the claim that the films quote, as film/shots.json names it


def not_scored_yet():
    """film/shots.json as it was until 29 December 2026: the newest design with an entry that names its commit, a controller that is told the room, no drawn wrist, and clips that no list has counted."""
    plan = pick.shots()
    plan["who"]["new"] = dict(batch="film-new81", controller="known", body="outboard155", hand="cad_pair", commit="2d914fbd8d87cc35e44958197fe629e9e4463c42", options=dict(candidate.OPTIONS, planner=candidate.PLANNER["known"]),
                              label="newest controller, not verified, not scored yet", unscored=True)
    for name in ("mug", "plate", "drawer", "handoff"):
        c = plan["clips"][f"8-new-{name}"]
        c.pop("count_also")
        c.update(count_first=150, uncounted=["new"])
    return plan


def film(path, seconds=1., at=None, size=(64, 48)):
    """A made-up film: a grey that changes."""
    out = clip.ff.write_frames(str(path), size, fps=10, codec="libx265" if path.suffix.lower() == ".hevc" else "libx264", quality=None, macro_block_size=2,
                               output_params=["-loglevel", "error"] + (["-x265-params", "log-level=none"] if path.suffix.lower() == ".hevc" else []) + (["-metadata", f"creation_time={at}"] if at else []))
    out.send(None)
    for n in range(round(10 * seconds)):
        out.send(np.full((size[1], size[0], 3), 20 * n % 250, np.uint8).tobytes())
    out.close()
    return path


class Hands(unittest.TestCase):
    """film/hand.py: is the hand of a film still today's? The code of two commits is asked, each in a process of its own."""
    OLD, NEW = "050c90012263795ece80a1f4a9fcc7d1571f00a4", "2d914fbd8d87cc35e44958197fe629e9e4463c42"       # integration on both sides of the repair of the printed hand

    def test_the_four_films_of_the_hand_before_its_repair_are_found(self):
        """8-new-mug, -plate, -drawer and -handoff of 26 December 2026 were called true by film check while they showed a hand that opened 2.3 mm too little."""
        r = dict(body="outboard155", hand="cad_pair")
        for commit, words_ in ((self.OLD, ["1 mm a side short of 104 mm it asks its jaws for 107.0 mm, and then it was 104.0 mm"]), (self.NEW, [])):
            said = hands.aged(commit, r)
            self.assertEqual(len(said), len(words_), said)
            for x, y in zip(said, words_):
                self.assertIn(y, x)
                self.assertIn("shows the hand cad_pair of commit 050c90012", x)
        old, new = (hands.asked(str(store.HOME / "src" / c), **r) for c in (self.OLD, self.NEW))
        self.assertEqual((old["settings"], [k for k in new if new[k] != old[k]]), (new["settings"], ["opening"]))     # the closing times alone would have found nothing
        self.assertEqual(hands.aged(self.OLD, dict(r, hand="broad")), [])
        batches = [store.HOME / "results" / f"{b}.jsonl" for b in ("film-new02", "film-new81")]
        if not all(p.is_file() for p in batches):
            self.skipTest("the queue on this machine has no results of the eight runs, so only the two commits were asked")
        for b, n in (("film-new02", 1), ("film-new81", 0)):                         # the real records of the four films, and those of the runs that took their place
            for index in (1, 18, 22, 25):
                line, record_ = shoot.find(dict(batch=b, controller="known", index=index, condition="firstbuild"))
                self.assertEqual(len(hands.aged(line["commit"], record_)), n, (b, index))

    def test_every_way_in_which_a_hand_can_age_is_named(self):
        new = hands.asked(str(ROOT), "outboard155", "cad_pair")
        self.assertEqual(({*new}, {*new["settings"]}), ({"settings", "shape", "drive", "closing", "opening"}, {"variant", "closing"}))
        self.assertEqual(hands.differs(new, json.loads(json.dumps(new))), [])
        none, other = ({k: x for k, x in new["settings"].items() if k != "closing"}, dict(new["settings"], closing=dict(new["settings"]["closing"], slow_m_s=.009)))
        for change, why in ((dict(settings=none), "as closing: start_s 0.1, .* and then it was nothing"), (dict(settings=other), "slow_m_s 0.0065.* and then it was .*slow_m_s 0.009"), (dict(shape=new["shape"].replace("1400", "1500")), "mass or spring"),
                            (dict(drive=dict(new["drive"], force=31.5)), "motor force"), (dict(closing=new["closing"][1:]), "while it closes"), (dict(opening=new["opening"][:1]), "way to open"), (dict(opening=None), "then it was nothing")):
            said = hands.differs(dict(new, **change), new)
            self.assertEqual(len(said), 1, change)
            self.assertRegex(said[0], why)
        self.assertRegex(hands.differs(hands.asked(str(ROOT), "outboard155", "a hand of tomorrow"), new)[0], "nobody can tell what the hand was or is: .*a hand of tomorrow")
        self.assertEqual([*hands.asked(str(ROOT), "outboard155", "broad")], ["settings"])
        wrist = json.dumps(bodies.DESIGNS["drawn"]["wrist"])                                        # the robot as drawn: its boxes, its weight and the errors of its sensor
        drawn = hands.asked(str(ROOT), "outboard155", "cad_pair", wrist)
        self.assertEqual(({*drawn} - {*new}, {k: x for k, x in drawn.items() if k != "wrist"}, hands.differs(drawn, drawn)), ({"wrist"}, new, []))
        for k in ("unit", "sensor", "cell"):
            self.assertRegex(" ".join(hands.differs(dict(drawn, wrist=dict(drawn["wrist"], **{k: "other"})), drawn)), "^another wrist: ")


class Repeats(unittest.TestCase):
    def test_the_observer_changes_nothing(self):
        r = sets.request(sets.DEV, 1)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        e, final = conditions.Errors(conditions.CONDITIONS["firstbuild"], 5), []
        world, watch = e.world(r["room"]), again.Observer()
        for seen in ((), (watch,)):
            bot = sim.G7Robot(dict(prog.c, mode="A", seed=6), prog, world=world, zero=e.zero, play=e.play, observers=seen, build=conditions.builder(e, r["room"], world))
            player, reading = control.make(prog, bot.spec, bot.kin), bot.connect()
            bot.enable()
            while bot.i * bot.dt < 1.:
                reading = bot.step(player.step(reading))
            final.append((state_hash(bot.v), dict(bot.mon.events), bot.v.qacc_warmstart.tobytes()))
        self.assertEqual(final[0], final[1])
        self.assertEqual(len(watch.t), 200)
        self.assertEqual([p for p, _ in watch.phases], ["Stand by", "Approach"])
        self.assertEqual(watch.q[-1].shape, (bot.m.nq,))

    def job(self, change=None):
        old = made()
        old["hashes"] = dict(initial="1" * 64, final="2" * 64)
        new = copy.deepcopy(old)
        if change:
            change(new)

        def fake(kind, job, tmp):
            for name in ("model.mjb", "take.npz"):
                (tmp / name).write_text(name)
            return dict(record=new, about=dict(goal=[0, 0, 0]))
        with tempfile.TemporaryDirectory() as d, patch.object(shoot, "replay", fake):
            out = Path(d) / "take"
            p = dict(ref=dict(batch="x", controller="known", index=0, condition="none"), commit="0" * 40, root=d, out=str(out), record=old, run={})
            try:
                said = shoot.job(p)
                return said, json.loads((out / "take.json").read_text()), sorted(os.listdir(d)), shoot.job(p)
            except shoot.Differs as why:
                return str(why), None, sorted(os.listdir(d)), None

    def test_a_take_is_kept_only_if_the_final_state_is_the_same(self):
        said, take, there, second = self.job()
        self.assertTrue(said["same_final_state"] and take["same_final_state"] and take["simulated"] and second["already"])
        self.assertEqual((there, take["compared"]["hashes"]), (["take"], 2))
        self.assertGreater(take["compared"]["values"], 40)
        self.assertTrue(self.job(lambda r: (r.update(plan_s=9., sim_s=9.), r["metrics"].update(order=3, step_max_ms=7., step_max_at="Lift", steps_s=2., make_s=.1)))[0]["same_final_state"])      # clocks may differ
        self.assertEqual({*shoot.FREE}, {"plan_s", "sim_s", "metrics.order", "metrics.step_max_ms", "metrics.step_max_at", "metrics.steps_s", "metrics.make_s", "metrics.check_s", "metrics.plan_check_s",
                                              *(f"metrics.looks_s.{n}" for n in range(12))})        # and nothing else
        for change, name in ((lambda r: r["hashes"].update(final="3" * 64), "final"), (lambda r: r["hashes"].pop("final"), "final"), (lambda r: r["hashes"].update(more="1"), "more"),
                             (lambda r: r.update(cause="carrying"), "cause"), (lambda r: r["event_s"].update(slip=1.), "event_s"),
                             # all that the labels speak about, not only hashes and verdicts
                             (lambda r: r["metrics"].update(end_mm=99.), "metrics.end_mm"), (lambda r: r["metrics"]["observed"].update(accident_s=3.), "observed.accident_s"),
                             (lambda r: r["metrics"].update(first_loss=[8., "Lift", ""]), "first_loss"), (lambda r: r["condition"].update(zero_mrad=1), "condition.zero_mrad"),
                             (lambda r: r["request"].update(familiar=False), "request.familiar"), (lambda r: r.update(options=dict(feel=True)), "options.feel")):
            said, take, there, _ = self.job(change)
            self.assertIn(name, said)
            self.assertEqual((take, there), (None, []))         # nothing is left to draw from

    def test_a_record_without_a_final_state_is_no_ground_for_a_clip(self):
        old = made()
        self.assertIn("the record has no final state", shoot.compare(old, copy.deepcopy(old))[0])

    def test_a_changed_take_is_not_drawn(self):
        old = made()
        old["hashes"] = dict(final="2")
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "model.mjb").write_text("x")
            take = dict(record=old, same_final_state=True, mujoco="3.3.7", compared=dict(values=9), files={"model.mjb": "0"})
            for bad, why in ((take, "was changed"), (dict(take, same_final_state=False), "not a replay"), (dict(take, mujoco="3.7.0"), "not a replay")):
                (d / "take.json").write_text(json.dumps(bad))
                with self.assertRaisesRegex(SystemExit, why):
                    draw.Take(d)


    def test_a_replay_writes_only_into_an_empty_folder(self):
        """film/replay.py asks before it loads anything, and film/shoot.py hands it such a folder with the job lying elsewhere."""
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "new" / "deep").mkdir(parents=True), (d / "full").mkdir(), (d / "file").write_text("x"), (d / "door").symlink_to(d / "new" / "deep")
            (d / "full" / "take.json").write_text("precious")
            for name in ("full", "file", "door", "new"):
                (d / "job.json").write_text(json.dumps(dict(root=str(ROOT), out=str(d / name), run={}, mujoco="3.3.7")))
                with self.subTest(name), patch.object(sys, "argv", ["replay.py", "scored", str(d / "job.json")]), self.assertRaisesRegex(SystemExit, "not an empty folder"):
                    again.main()
            self.assertEqual((d / "full" / "take.json").read_text(), "precious")
            self.assertEqual((again.empty(d / "new" / "deep"), again.empty(d / "more" / "x").is_dir()), (d / "new" / "deep", True))

            def runs(command, **kw):
                job = json.loads(Path(command[-1]).read_text())
                again.empty(Path(job["out"]))
                (Path(job["out"]) / "said.json").write_text('{"about": 1}')
                return SimpleNamespace(returncode=0)
            with patch.object(shoot.subprocess, "run", runs):
                self.assertEqual(shoot.replay("scored", dict(root=str(d)), d / "new" / "deep"), dict(about=1))
            self.assertEqual(os.listdir(d / "new" / "deep"), [])

    def test_a_joined_batch_is_not_filmed_and_the_tool_says_what_is(self):
        """base03: the runs of base02 with hits from a later scan. No commit writes such a record."""
        r = made(hits=[])
        x = dict(entry="score.run:one", batch="base03", status="done", commit="0" * 40, params=dict(index=0, controller="known", conditions=["none"]), record=dict(runs=[r]), made=dict(rows=["base02", "0" * 40], hits=[], judged="1" * 40))
        ref = dict(batch="base03", controller="known", index=0, condition="none")
        with patch.object(shoot, "lines", lambda batch: [x]), self.assertRaises(SystemExit) as why:
            shoot.order(ref)
        for text in ("base03 cannot be filmed", "those of base02, whose scorer wrote no list of hits", "a batch that the new scorer ran", "the same run of base02", "old rule", "end card"):
            self.assertIn(text, str(why.exception))
        with patch.object(pick.table, "unfinished", lambda names: 0), patch.object(pick.table, "lines", lambda name: [x]), self.assertRaisesRegex(SystemExit, "cannot be filmed"):
            pick.runs(ref, "none")
        with patch.object(shoot, "lines", lambda batch: [{k: v for k, v in x.items() if k != "made"}]):
            self.assertEqual(shoot.find(ref)[1], r)

    def two_sets(self):
        """p3j-r6 in small: the numbers of once01 and dev150 are the same."""
        out = []
        for n, name in enumerate(("once01", "dev150")):
            for i in (3, 4):
                r = made(hits=[], end_mm=float(10 * n + i))
                r["request"].update(set=name, index=i)
                r["hashes"] = dict(final=f"{name} {i}")
                out.append(dict(entry="score.run:one", batch="b", status="done", commit="0" * 40, params=dict(set=name, index=i, controller="known", conditions=["none"]), record=dict(runs=[r])))
        return out

    def test_a_batch_with_two_sets_of_requests_is_asked_which(self):
        """python -m film shoot --run p3j-r6/camera/4/firstbuild said "2 jobs fit", and nothing one could write told them apart. A count over that batch went over whichever set stood last in it."""
        rows, name = self.two_sets(), "b/known/4/none"
        table = SimpleNamespace(unfinished=lambda names: 0, load=lambda names: ([r for x in rows for r in x["record"]["runs"]], []), lines=lambda name: rows)
        with patch.object(shoot, "lines", lambda batch: rows), patch.object(pick, "table", table):
            for call in (lambda: shoot.find(shoot.parse(name)), lambda: pick.runs(shoot.parse(name), "none")):
                with self.assertRaisesRegex(SystemExit, "dev150 and (of )?once01.* [Ss]ay which: "):
                    call()
            places = {shoot.folder(shoot.parse(name))}
            for n, of in enumerate(("once01", "dev150")):
                ref = shoot.parse(f"{name}/{of}")
                line, r = shoot.find(ref)
                self.assertEqual((line["params"]["set"], r["hashes"]["final"]), (of, f"{of} 4"))
                self.assertEqual({i: x["hashes"]["final"] for i, x in pick.runs(ref, "none").items()}, {i: f"{of} {i}" for i in (3, 4)})
                places.add(shoot.folder(ref))
            self.assertEqual(len(places), 3)                                                    # neither take lies where the other one does
            with self.assertRaisesRegex(SystemExit, "0 jobs fit"):
                shoot.find(shoot.parse(name + "/homesfive"))
            plan = dict(set=sets.DEV, clips=dict(x=dict(of=["w"], condition="none", rule=dict(first=0), count_first=150)), who=dict(w=dict(batch="b", controller="known", options={}, set="dev150")))
            with patch.object(pick, "choose", lambda rule, sides: [4]), patch.object(pick, "rule", lambda *b: None):
                (ref,), = pick.answer("x", plan)
                self.assertEqual((ref["set"], ref["final"], ref["count"]), ("dev150", "dev150 4", [2, 2]))
                self.assertEqual(shoot.find(ref)[1]["hashes"]["final"], ref["final"])               # what the rule picks can be shot
                del plan["who"]["w"]["set"]
                with self.assertRaisesRegex(SystemExit, "Say which"):
                    pick.answer("x", plan)
        rows = rows[:2]                                                                         # one set: nothing changes, also not where its take lies
        with patch.object(shoot, "lines", lambda batch: rows):
            self.assertEqual((shoot.find(shoot.parse(name))[1]["hashes"]["final"], shoot.folder(shoot.parse(name)).name), ("once01 4", "known-0004-none"))
        with self.assertRaisesRegex(SystemExit, "/SET behind it"):
            shoot.parse(name + "/dev150/x")

    def test_the_contacts_of_two_sets_are_not_mixed(self):
        rows, seen, real, asked = self.two_sets(), [], proof.Run, []
        runs = [dict(r, commit=x["commit"]) for x in rows for r in x["record"]["runs"]]
        kept = [dict(status="done", record=dict(ref=dict(controller="known", options={}, index=i, condition="none", set=of), differs=[], contacts=[], about={}, whose=(of, i))) for of in ("dev150", "once01") for i in (3, 4)]
        with patch("score.table.load", lambda names: (runs, [])), patch("score.table.lines", lambda name: kept), patch("score.table.unfinished", lambda names: 0), patch.object(pick, "rule", lambda *b: None), \
                patch.object(proof, "Run", lambda r, found=None: seen.append(((r["request"]["set"], r["request"]["index"]), found["whose"])) or real(r, found)), contextlib.redirect_stdout(io.StringIO()):
            proof.main("b", "c")
            for r in runs:
                r["metrics"]["interference"] = ["alpad", "surface"]
            with patch.object(shoot, "order", lambda ref: asked.append(ref) or dict(out=1)), patch.object(shoot, "submit", lambda *a: None):
                proof.submit("b", "c")
        self.assertEqual((len(seen), [a for a, b in seen]), (4, [b for a, b in seen]))
        self.assertEqual([(x["set"], x["index"]) for x in asked], [a for a, _ in seen])


class Hidden(unittest.TestCase):
    def test_no_controller_can_import_films(self):
        """Tried from inside the closed process that runs every planner and controller, by name and by path."""
        self.assertNotIn("film", closed.LINKS)
        ways = dict(name="import film", path=f"import sys; sys.path.insert(0, {str(ROOT)!r}); import film", file=f"open({str(ROOT / 'film' / 'replay.py')!r})",
                    films=f"import os; os.listdir({str(package.WORK / 'films')!r})")
        with tempfile.TemporaryDirectory() as d:
            for name, code in ways.items():
                (Path(d) / "sly.py").write_text(f"def plan():\n    {code}\n")
                with self.subTest(name), patch.dict(closed.LINKS, {"sly.py": Path(d) / "sly.py"}), closed.Closed() as box:
                    with self.assertRaisesRegex(closed.Broken if name == "name" else leaks.Leak, "No module named 'film'" if name == "name" else "closed to it"):
                        box.plan("sly:plan", (), {})

    def test_nothing_on_the_robot_side_uses_films(self):
        for name in (*closed.LINKS, "score"):
            for path in [ROOT / name] if name.endswith(".py") else (ROOT / name).glob("*.py"):
                if not path.exists():                           # controllers.py is a link to score/controllers.py
                    continue
                if (name, path.name) == ("robot", "film.py"):
                    continue
                for node in ast.walk(ast.parse(path.read_text())):
                    names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ""] if isinstance(node, ast.ImportFrom) and not node.level else []
                    self.assertFalse([n for n in names if n.split(".")[0] == "film"], path)


def batch(*runs):
    """{index: record}, one text per run: "" delivered, else the cause; "!" refused"""
    out = {}
    for i, said in enumerate(runs):
        r = made() if not said else made(refusal="no_path") if said == "!" else made([("collision", 9.)], interference=["apalm", said])
        r["request"].update(index=i, familiar=i % 2 == 0, task="spoon" if i % 3 == 0 else "mug")
        r["hashes"] = dict(final=str(i))
        out[i] = r
    return out


class Picks(unittest.TestCase):
    def test_first_requests_all_shown(self):
        side = batch("", "table", "!", "", "table")
        self.assertEqual(pick.choose(dict(first=4), dict(a=side)), [0, 1, 2, 3])
        self.assertEqual(pick.choose(dict(first=4, familiar=False), dict(a=side)), [1, 3])
        with self.assertRaises(pick.Waits):
            pick.choose(dict(first=6), dict(a=side))
        self.assertEqual(pick.count(side, 3), [1, 3])

    def test_first_that_fits(self):
        side = batch("", "!", "upper_unit", "table", "")
        want = lambda **z: pick.choose(dict(first_where=dict(a=z)), dict(a=side))
        self.assertEqual(want(executed=True, delivered_with_touch=False), [2])
        self.assertEqual(want(delivered_with_touch=True), [0])
        self.assertEqual(want(hit="table"), [3])
        self.assertEqual(want(hit="floor"), [])
        after = batch("", "", "", "", "")
        rule = dict(first_where=dict(task="spoon", a=dict(delivered_with_touch=False), b=dict(delivered_with_touch=True)))
        self.assertEqual(pick.choose(rule, dict(a=side, b=after)), [3])
        for wrong in (dict(best_looking=1), dict(first_where=dict(a=dict(pretty=True))), dict(first_where=dict(c={}))):
            with self.assertRaises(ValueError):
                pick.choose(wrong, dict(a=side))

    def test_how_common_the_leading_cause_is(self):
        rs = {i: dict(delivered_with_touch=i > 5, cause="none" if i > 5 else "reaching" if i % 2 else "refusing" if i else "carrying") for i in range(9)}
        plan = dict(who=dict(a={}))
        with patch.object(pick, "runs", lambda who, condition: rs), patch.object(pick, "shots", lambda: plan):
            clip_ = dict(of=["a"], condition="firstbuild", rule=dict(first_where=dict(a=dict(cause="leading"))))
            self.assertEqual(pick.common(clip_), [3, 6])
            self.assertIsNone(pick.common(dict(clip_, rule=dict(first_where=dict(a=dict(cause="reaching"))))))
            self.assertIsNone(pick.common(dict(clip_, rule=dict(first=3))))

    def test_a_list_that_holds_a_part_of_the_set(self):
        """Only the spoons, or only the first requests, are run again for a clip. The request it shows is still the first one of the whole set, or there is none."""
        before, all_ = batch("", "!", "!", "!", ""), batch("", "table", "", "", "")
        rule = dict(first_where=dict(a=dict(delivered_with_touch=False), b=dict(delivered_with_touch=True)))
        some = lambda *n: {i: all_[i] for i in n}
        self.assertEqual(pick.choose(rule, dict(a=before, b=some(0, 1, 2))), [2])
        for part, n in ((some(2, 3), 1), (some(1, 4), 2)):                          # that one may have been the first
            with self.assertRaisesRegex(pick.Waits, f"request {n} may be the first"):
                pick.choose(rule, dict(a=before, b=part))
        spoon = dict(first_where=dict(rule["first_where"], task="spoon"))
        self.assertEqual(before[3]["request"]["task"], "spoon")
        self.assertEqual(pick.choose(spoon, dict(a=before, b=some(3))), [3])        # the other tasks are not asked for
        self.assertEqual((pick.count(before, 5), pick.count(before, 5, "spoon"), pick.count(before, 3, "spoon")), ([2, 5], [1, 2], [1, 1]))
        told = words.told(dict(count=[8, 10], count_task="spoon", label="feeling alone"), dict(made()["condition"], pos_mm=10.))
        self.assertEqual(told, "8 of 10 spoon requests delivered by this controller with these errors (feeling alone)")

    def test_a_pick_is_not_changed(self):
        with tempfile.TemporaryDirectory() as d:
            p = dict(clip="x", rule=1, runs=[[dict(index=1)]], rules_commit="a", rules_date="b")
            pick.keep(p, Path(d))
            self.assertEqual(pick.keep(dict(p, rules_commit="c"), Path(d)), p)
            with self.assertRaisesRegex(SystemExit, "runs"):
                pick.keep(dict(p, runs=[[dict(index=2)]]), Path(d))

    def test_rules_must_be_committed(self):
        with tempfile.TemporaryDirectory() as d, patch.object(pick, "ROOT", Path(d)), patch.object(pick, "SHOTS", Path(d) / "film" / "shots.json"):
            git = lambda *a: subprocess.run(["git", "-C", d, "-c", "user.name=t", "-c", "user.email=t@t", *a], check=True, capture_output=True)
            git("init")
            (Path(d) / "film").mkdir()
            pick.SHOTS.write_text("{}")
            with self.assertRaises(SystemExit):
                pick.fixed()
            git("add", ".")
            git("commit", "-m", "rules")
            self.assertEqual(len(pick.fixed()[0]), 40)
            pick.SHOTS.write_text('{"a": 1}')
            with self.assertRaises(SystemExit):
                pick.fixed()

    def test_the_name_of_a_batch_is_all_that_stays_open(self):
        """fill writes it once, for a batch that is what the entry asks for, and the rule of the clip keeps its date."""
        def record(i, controller="known", options=None, hits=(), condition="firstbuild"):
            r = made(hits=list(hits)) if hits is not None else made()
            r["request"].update(set=sets.DEV, index=i)
            r["condition"]["name"] = condition
            return dict(r, controller=controller, options=options or {}, commit="0" * 40, machine="m")
        feel, every = dict(feel=dict(beside=.015)), dict(feel=True, centre=True, planner=dict(roomy=True))
        batches = dict(one=[record(i, options=feel) for i in range(150)] + [record(i, "camera", feel) for i in range(150)], old=[record(i, options=feel, hits=None) for i in range(150)], short=[record(i, options=feel) for i in range(149)],
                       all=[record(i, options=every) for i in range(150)], two=[record(i, options=o) for i in range(150) for o in (feel, dict(feel=True))], cold=[record(i, options=feel, condition="none") for i in range(150)])
        plan = dict(who=dict(feel=dict(batch=None, controller="known", steps=["feel"], waits="x"), all=dict(batch=None, controller="known", steps=["feel", "centre", "roomy"], list="all", waits="x")),
                    clips={"3": dict(kind="single", of=["feel"], condition="firstbuild", rule=dict(first=1), count_first=150), "2": dict(kind="single", of=["all"], condition="firstbuild", rule=dict(first=1), count_first=1)})
        table = SimpleNamespace(unfinished=lambda names: 5 * ("running" in names), load=lambda names: (batches[names[0]], []), lines=lambda name: [dict(commit="0" * 40, ended=2e9, wall_s=9.)])
        with tempfile.TemporaryDirectory() as d, patch.object(pick, "ROOT", Path(d)), patch.object(pick, "SHOTS", Path(d) / "film" / "shots.json"), patch.object(pick, "table", table), contextlib.redirect_stdout(io.StringIO()):
            git = lambda *a: subprocess.run(["git", "-C", d, "-c", "user.name=t", "-c", "user.email=t@t", *a], check=True, capture_output=True)
            git("init")
            (Path(d) / "film").mkdir()
            pick.SHOTS.write_text(json.dumps(plan))
            git("add", "."), git("commit", "-m", "rules")
            rules = pick.fixed("3")
            for pair, why in (("feel=running", "5 jobs that are not finished"), ("feel=old", "old rule for hits"), ("feel=short", "1 of 150 requests are missing"), ("feel=all", "has no runs of known"), ("all=one", "is to be all, which was fixed"), ("feel=two", "several versions"),
                              ("feel=cold", "has no runs of known"), ("known=one", "write WHO=BATCH"), ("feel", "write WHO=BATCH")):
                with self.subTest(pair), self.assertRaisesRegex(SystemExit, why):
                    pick.fill([pair])
            self.assertEqual(pick.shots(), plan)
            pick.fill(["feel=one", "all=all"])
            self.assertEqual(pick.shots(), dict(plan, who=dict(feel=dict(plan["who"]["feel"], batch="one"), all=dict(plan["who"]["all"], batch="all"))))
            with self.assertRaisesRegex(SystemExit, "first batch stays"):
                pick.fill(["feel=two"])
            with self.assertRaisesRegex(SystemExit, "not committed"):
                pick.fixed("3")
            git("commit", "-am", "names")
            self.assertEqual(pick.fixed("3"), rules)                                # the name of a batch makes the rule no younger
            self.assertNotEqual(pick.fixed(), rules)
            said = pick.shots()
            said["who"]["feel"].update(label="feeling alone", aside="112 under another rule")
            pick.SHOTS.write_text(json.dumps(said))
            git("commit", "-am", "words")
            self.assertEqual(pick.fixed("3"), rules)                                # nor do the words on the card
            later = pick.shots()
            later["clips"]["3"]["rule"] = dict(first=2)
            pick.SHOTS.write_text(json.dumps(later))
            git("commit", "-am", "another rule")
            self.assertNotEqual(pick.fixed("3"), rules)
            self.assertEqual(pick.fixed("2"), rules)
            self.assertEqual([len(pick.runs(later["who"][n], "firstbuild")) for n in ("feel", "all")], [150, 150])

    def test_a_batch_that_is_changed_by_hand_is_refused_or_makes_the_rule_younger(self):
        """After its results are known, another list with the same steps, or another baseline, would be a choice. Written into shots.json by hand and committed, neither passes for the old rule."""
        plan = dict(who=dict(known=dict(batch="base", controller="known", options={}, label="baseline"), all=dict(batch=None, controller="known", steps=["feel"], list="wanted", waits="x")),
                    clips={"1": dict(kind="single", of=["known"], condition="none", rule=dict(first=1), count_first=1), "2": dict(kind="single", of=["all"], condition="none", rule=dict(first=1), count_first=1)})
        runs = [dict(made(hits=[]), options=dict(feel=True)), made(hits=[])]
        table = SimpleNamespace(unfinished=lambda names: 0, load=lambda names: (runs, []), lines=lambda name: [dict(commit="0" * 40, ended=2e9, wall_s=9.)])
        with tempfile.TemporaryDirectory() as d, patch.object(pick, "ROOT", Path(d)), patch.object(pick, "SHOTS", Path(d) / "film" / "shots.json"), patch.object(pick, "table", table):
            git = lambda *a: subprocess.run(["git", "-C", d, "-c", "user.name=t", "-c", "user.email=t@t", *a], check=True, capture_output=True)

            def commit(**who):
                now = json.loads(json.dumps(plan))
                for name, more in who.items():
                    now["who"][name].update(more)
                pick.SHOTS.write_text(json.dumps(now))
                git("add", "."), git("commit", "--allow-empty", "-m", "by hand")
                return now
            git("init")
            (Path(d) / "film").mkdir()
            commit()
            rules = pick.fixed("1"), pick.fixed("2")
            now = commit(all=dict(batch="wanted", waits="y"), known=dict(label="verified"))         # the open field, and what a batch is called
            self.assertEqual((pick.fixed("1"), pick.fixed("2"), len(pick.runs(now["who"]["all"], "none"))), (*rules, 1))
            now = commit(all=dict(batch="better"))
            for take in (lambda: pick.runs(now["who"]["all"], "none"), lambda: pick.make("2", now)):
                with self.assertRaisesRegex(SystemExit, "is to be wanted, which was fixed before its results, and film/shots.json names better"):
                    take()
            commit(known=dict(batch="easier"))
            self.assertNotEqual(pick.fixed("1"), rules[0])
            self.assertEqual(pick.fixed("2"), rules[1])
            commit(all=dict(batch="better", list="better"))
            self.assertNotEqual(pick.fixed("2"), rules[1])

    def test_the_note_says_how_old_the_rule_is(self):
        """Also for a pick from before rule_first, as that of clip 1: its rule was committed 16 minutes after the first run of base02 began."""
        began = dict(base02=datetime.datetime.fromisoformat("2026-12-22T23:08:51-06:00").timestamp(), later=datetime.datetime.fromisoformat("2026-12-23T09:00:00+00:00").timestamp())
        z = dict(clip="x", kind="single", speed=1, rule=dict(first=1), rules_commit="2" * 40, rules_date="2026-12-22T23:24:50-06:00", results=dict(base02="0", later="0"),
                 runs=[[dict(who="known", batch="base02", controller="known", index=0, condition="none", options={}, count=[1, 2])]])
        r, noted, out = made(), {}, io.StringIO()
        take = type("T", (dict,), dict(first=None, moments=[]))(record=r, same_final_state=True, commit="0" * 40)
        film = SimpleNamespace(note=lambda **more: noted.update(more) or dict.fromkeys(("file", "seconds", "bytes", "event_at", "card_at", "board")))
        lines = lambda name: [dict(ended=began[name] + 9., wall_s=9.), dict(ended=began[name] + 99., wall_s=9.)]
        with patch.object(pick.table, "lines", lines), patch.object(pick, "picked", lambda name: z), patch.object(pick, "fixed", lambda name=None: None), patch.object(pick, "rule", lambda *names: 0), \
                patch.object(pick, "shots", lambda: dict(who=dict(known={}), quiet=[], clips={"x": {}})), patch.object(draw, "Take", lambda folder: take), patch.object(proof, "clip", lambda *a: []), patch.object(pick, "apart", lambda name, plan: {}), \
                patch.object(draw, "drawing", lambda quiet: contextlib.nullcontext(SimpleNamespace(peak_c=0, least_free=0, held=0))), patch.object(draw, "single", lambda *a: (film, {})), \
                patch.object(pick, "make", lambda name, plan: z), patch.object(pick, "keep", lambda p: p), contextlib.redirect_stdout(out):
            draw.main(SimpleNamespace(do="draw", clip="x", run=[], stills=None))
            pick.main(["x"])
        self.assertEqual((noted["picked"]["rule"], noted["picked"]["rule_first"], noted["picked"]["first_run"]), (dict(first=1), dict(base02=False, later=True), dict(base02="2026-12-22T23:08:51-06:00", later="2026-12-23T03:00:00-06:00")))
        self.assertEqual(noted["picked"]["age"], "The rule is younger than the runs of base02: committed 2026-12-22T23:24:50-06:00, first run began 2026-12-22T23:08:51-06:00; "
                                                 "The rule is older than the runs of later: committed 2026-12-22T23:24:50-06:00, first run began 2026-12-23T03:00:00-06:00")
        self.assertIn(", younger than the runs of base02\n", out.getvalue())

    def test_the_limit_beside_a_count_is_worked_out_from_the_runs(self):
        """The cards of clips 2 and 5 said 112 of 150, a number typed in by hand from an audit of three objects. The runs themselves say fewer."""
        def record(i, press=None, good=True, final=None, condition="firstbuild", options=None):
            r = made() if good else made([("place", 16.)], end_mm=90.)
            r["request"].update(set=sets.DEV, index=i)
            r["condition"]["name"] = condition
            r["hashes"] = dict(final=final or f"{i:064d}")
            if press is not None:
                r["metrics"]["press"] = dict(peak_N=press, push_N=press)
            return dict(r, controller="known", options=options or {}, commit="0" * 40, machine="m")
        batches = dict(count=[record(i, good=i != 3) for i in range(5)], a=[record(0, 10.), record(1, 10.1), record(0, 50., condition="none")], b=[record(1, 10.1), record(2, 2.), record(3, 99., good=False), record(4, 0.)],
                       other=[record(4, 0., final="f" * 64)], old=[record(4)], set_=[record(4, 0., options=dict(feel=True))])
        who = dict(batch="count", controller="known", options={}, aside="{gentle} if so", pressed=["a", "b"])
        table = SimpleNamespace(unfinished=lambda names: 0, load=lambda names: (copy.deepcopy(batches[names[0]]), []), lines=lambda name: [])
        with patch.object(pick, "table", table):
            self.assertEqual(pick.aside(who, "firstbuild"), "3 if so")                  # 0, 2 and 4: a press at the limit is allowed, and the run that failed counts nowhere
            self.assertEqual([pick.aside(dict(who, aside=x), "firstbuild") for x in ("", "as it stands")], ["", "as it stands"])
            for pressed in (["a"], ["a", "other"]):
                with self.assertRaisesRegex(pick.Waits, r"in 2 of the 4 delivered runs: requests \[2, 4\]"):
                    pick.aside(dict(who, pressed=pressed), "firstbuild")
            batches["b"] = batches["b"][:3]
            for lacks in ("other", "old", "set_"):                                      # another end, no measure, other switches: not the same run
                with self.assertRaisesRegex(pick.Waits, r"in 1 of the 4 delivered runs: requests \[4\]"):
                    pick.aside(dict(who, pressed=["a", "b", lacks]), "firstbuild")
        every = pick.shots()["who"]
        self.assertTrue(all("{gentle}" in w["aside"] and w["pressed"] and not re.search(r"\d", w["aside"].replace("more than 10 N", "")) for w in every.values() if w.get("aside")))      # no count is typed in
        plan = dict(who=dict(all=who), clips=dict(x=dict(of=["all"])))
        self.assertEqual(pick.deciding(plan, "x"), pick.deciding(dict(plan, who=dict(all=dict(who, aside="", pressed=["c"]))), "x"))     # and it is no part of the rule

    def test_a_pair_is_counted_by_one_rule(self):
        hit = dict(kind="room", part="abeltcase", thing="upper_unit", start=4.5, end=4.502, peak_N=261.)
        new, before = {0: made(hits=[hit]), 1: made(hits=[])}, {0: made(), 1: made([("place", 16.)])}
        with patch.object(pick.table, "load", lambda names: (list(dict(new=new, before=before)[names[0]].values()), [])):
            self.assertEqual((pick.rule("new"), pick.rule("before"), pick.rule("new", "before")), (None, 0, 0))
        self.assertEqual([pick.count(s, 9) for s in pick.by_one_rule(dict(a=new, b=before), 0).values()], [[2, 2], [1, 2]])
        self.assertEqual([pick.count(s, 9) for s in pick.by_one_rule(dict(a=new), None).values()], [[1, 2]])
        # base03 beside base04: the one doesn't know how the object was moved, so neither count asks for it
        far = dict(way.NOTHING, pushed_mm=35.)
        latest = {0: made(hits=[], way=far, press=press.NOTHING), 1: made(hits=[], way=way.NOTHING, press=press.NOTHING), 2: made(hits=[hit], way=far, press=press.NOTHING), 3: made(refusal="no_path")}
        with patch.object(pick.table, "load", lambda names: (list(dict(new=new, before=before, latest=latest)[names[0]].values()), [])):
            self.assertEqual([pick.rule(*x) for x in (("latest",), ("new", "latest"), ("before", "latest"), ("before", "new", "latest"))], [None, 1, 0, 0])
        self.assertEqual([[pick.count(s, 9) for s in pick.by_one_rule(dict(a=new, b=latest), n).values()] for n in (None, 1, 0)], [[[1, 2], [1, 4]], [[1, 2], [2, 4]], [[2, 2], [3, 4]]])
        self.assertTrue(pick.fits(dict(new[0], metrics=dict(new[0]["metrics"], interference=None)), dict(hit="upper_unit"), None))

    def test_the_runs_of_a_new_design_are_chosen_before_they_are_made(self):
        """The first familiar request of a task is known without any result, so the runs are ordered by the rule and not the rule by the runs."""
        plan = not_scored_yet()
        jobs = pick.jobs("new", plan)
        self.assertEqual([(j["index"], sets.identity(sets.DEV, j["index"])["task"]) for j in jobs], [(1, "mug"), (18, "plate"), (22, "drawer"), (25, "handoff")])
        for j in jobs:
            same = [i for i, r in enumerate(sets.dev()) if r["task"] == sets.identity(sets.DEV, j["index"])["task"] and sets.identity(sets.DEV, i)["familiar"]]
            self.assertEqual((j["index"], j["conditions"], j["body"], j["hand"]), (min(same), ["firstbuild"], "outboard155", "cad_pair"))
        wrist = pick.shots()["who"]["new"]["options"]["wrist"]
        plan["who"]["new"]["options"]["wrist"] = wrist                                             # in a job it stands beside the options: there score.run:one looks for it
        self.assertEqual([(j["wrist"], "wrist" in j["options"], pick.table.options(j) == plan["who"]["new"]["options"]) for j in pick.jobs("new", plan)], [(wrist, False, True)] * 4)
        del plan["who"]["new"]["options"]["wrist"]
        self.assertFalse([j for j in jobs if "wrist" in j])
        with self.assertRaisesRegex(SystemExit, "names no commit"):
            pick.jobs("known", plan)
        who, clip_ = plan["who"]["new"], plan["clips"]["8-new-mug"]
        r = dict(made(hits=[]), controller="known", options=who["options"], body=who["body"], hand=who["hand"], commit=who["commit"])
        r["request"].update(set=sets.DEV, index=1)
        r["condition"]["name"] = "firstbuild"
        with tempfile.TemporaryDirectory() as d, patch.object(pick, "table_path", lambda batch: Path(d) / "x"):
            with patch.object(pick.table, "unfinished", lambda names: 0), self.assertRaisesRegex(pick.Waits, "has not run yet"):
                pick.runs(who, "firstbuild")
            (Path(d) / "x").write_text("")
            for change, why in (({}, None), (dict(hand="broad"), r"another hand \(broad\)"), (dict(commit="0" * 40), "another commit"), (dict(body="outboard155_flat"), "another body")):
                table = SimpleNamespace(unfinished=lambda names: 0, load=lambda names: ([dict(r, **change)], []), lines=lambda name: [])
                with patch.object(pick, "table", table), patch.object(pick, "lists_of", lambda who: []):
                    if why:
                        with self.assertRaisesRegex(SystemExit, why):
                            pick.runs(who, "firstbuild")
                    else:
                        (ref,), = pick.answer("8-new-mug", plan)
                        self.assertEqual((ref["index"], ref["count"], ref["unscored"]), (1, [0, 0], True))
                        with patch.object(pick, "lists_of", lambda who: ["p9-all"]), self.assertRaisesRegex(SystemExit, "called not scored yet, and p9-all has counted"):
                            pick.answer("8-new-mug", plan)
        with self.assertRaisesRegex(pick.Waits, "request 1 is not in the batch"):
            pick.choose(clip_["rule"], dict(new={18: r}))

    def test_a_list_that_counts_the_new_design_is_found(self):
        """Then "not scored yet" is not true any more: film/check.py asks for the count."""
        who = not_scored_yet()["who"]["new"]
        options = dict(who["options"])
        job = dict(set=sets.DEV, controller="known", conditions=["firstbuild"], body=who["body"], hand=who["hand"], planner=options.pop("planner"), options=options)
        with tempfile.TemporaryDirectory() as d, patch.object(pick.table, "unfinished", lambda names: 0):
            with patch.object(store, "HOME", Path(d)):
                db = store.connect()
                lists = dict(whole=(range(40), {}), short=(range(5), {}), old_hand=(range(40), dict(hand="broad")), other=(range(40), dict(options={})), twice=([1] * 40, {}))
                for name, (some, change) in lists.items():
                    for n, i in enumerate(some):
                        db.execute("insert into jobs(batch, key, params, status) values(?, ?, ?, 'done')", [name, f"{n}", json.dumps(dict(job, index=i, **change))])
                own = {k: v for k, v in job.items() if k != "body"}                       # a list that names no body means outboard155
                for i in range(40):
                    db.execute("insert into jobs(batch, key, params, status) values('no_body', ?, ?, 'done')", [f"{i}", json.dumps(dict(own, index=i))])
                self.assertEqual(pick.lists_of(who), ["no_body", "whole"])
                db.close()

    def test_the_plan(self):
        plan = pick.shots()
        named = {n: w["batch"] for n, w in plan["who"].items() if "steps" in w}
        self.assertEqual({*named}, {"all", "feel", "cabinet"})                      # the open fields, and nothing else
        self.assertEqual({n: plan["who"][n]["list"] for n in named}, dict(all="p3d-steps", feel="film-feel01", cabinet="film-rears01"))
        self.assertEqual({k: (c["count_first"], c.get("count_task")) for k, c in plan["clips"].items() if k[:2] in ("3-", "4-")}, {"3-feeling": (150, "spoon"), "4-cabinet-failure": (150, None), "4-cabinet-fixed": (150, None)})
        self.assertEqual({k: c["uncounted"] for k, c in plan["clips"].items() if "uncounted" in c}, {"4-cabinet-fixed": ["cabinet"]})
        self.assertEqual({k: (c["rule"], c["condition"], c["count_first"], c["count_also"]) for k, c in plan["clips"].items() if "count_also" in c}, {f"8-new-{t}": (dict(first_of=t, familiar=True), "firstbuild", 60, "none") for t in ("mug", "plate", "drawer", "handoff")})
        self.assertEqual({k: c["of"] for k, c in plan["clips"].items() if k[0] in "25"}, {"2-grid-familiar": ["all"], "2-grid-unfamiliar": ["all"], "5-still-failing": ["all"]})      # decided by the lead, 23 December
        self.assertEqual((plan["who"]["all"]["controller"], plan["clips"]["4-cabinet-fixed"]["of"], plan["who"]["cabinet"]["steps"]), ("known", ["camera", "cabinet"], ["cabinet", "rears"]))
        for n, jobs in dict(all="steps", feel="feel15", cabinet="rears").items():    # the lists of package 3 hold what the entries ask for, on all of dev150
            rows = [json.loads(x) for x in (ROOT / "plant" / "jobs" / f"{jobs}.jsonl").read_text().splitlines()]
            rows = [x for x in rows if x["controller"] == plan["who"][n]["controller"]]
            self.assertEqual((sorted(x["index"] for x in rows), {pick.fits_steps(plan["who"][n]["steps"], dict(x.get("options", {}), planner=x.get("planner", {}))) for x in rows}), (list(range(150)), {True}), n)
            self.assertTrue(all({c["condition"] for c in plan["clips"].values() if n in c["of"]} <= {*x["conditions"]} for x in rows))
        for n in range(2, 6):                                                       # clips 2 to 5 of the film plan
            self.assertTrue([k for k in plan["clips"] if k.startswith(f"{n}-")], n)
        self.assertEqual({c["condition"] for k, c in plan["clips"].items() if k[0] in "1235"}, {"firstbuild"})
        self.assertEqual({c["condition"] for k, c in plan["clips"].items() if k[0] == "4"}, {"none"})
        one, two = plan["clips"]["4-cabinet-failure"], plan["clips"]["4-cabinet-fixed"]
        self.assertEqual((one["rule"], one["condition"]), (two["rule"], two["condition"]))              # the same request, whatever the fixed version does with it
        self.assertEqual({k: c["rule"] for k, c in plan["clips"].items() if c["kind"] == "arm"}, {**{f"6-mock-{x}": dict(first_try=x, hidden_arm=mock.HIDDEN) for x in ("block", "spoon", "plate")}, "6-mock-fault": dict(first_try="injected fault")})
        self.assertEqual({k for k, c in plan["clips"].items() if c["kind"] == "arm"}, {*json.loads(mock.LIST.read_text())["clips"]})
        for name, c in plan["clips"].items():
            self.assertIn(c["kind"], ("single", "pair", "pairs", "grid", "arm", "design"), name)
            self.assertLessEqual({*c["of"]}, {*plan["who"]}, name)
        self.assertEqual({k: (c["rule"], c["of"], c["condition"], c["count_first"]) for k, c in plan["clips"].items() if k in ("9-newest-familiar", "9-newest-unfamiliar", "9-before-after")},      # the 30 requests of clips 1 and 2
                         {"9-newest-familiar": (dict(first=30, familiar=True), ["newest"], "firstbuild", 30), "9-newest-unfamiliar": (dict(first=30, familiar=False), ["newest"], "firstbuild", 30), "9-before-after": (dict(first=6), ["original", "newest"], "firstbuild", 30)})
        self.assertEqual({k for k, c in plan["clips"].items() if c.get("verified")}, {k for k in plan["clips"] if k[0] == "9"})
        self.assertEqual([(plan["who"][n]["batch"], plan["who"][n]["controller"]) for n in ("original", "newest")], [("base04", "camera"), ("p3j-r6", "camera")])
        self.assertEqual((plan["who"]["original"].get("options"), plan["who"]["newest"]["options"]), ({}, {**candidate.OPTIONS, "planner": candidate6.PLANNER["camera"]}))       # the controller of the claim
        self.assertEqual({c["verified"] for c in (*plan["clips"].values(), plan["reel"]) if c.get("verified")}, {CLAIM})
        self.assertEqual({k: {*c} for k, c in plan["clips"].items() if c["kind"] == "design"}, {"8-new-design": {"kind", "of", "room", "about"}})        # no rule, no condition, no count
        for part in plan["reel"]["parts"]:
            self.assertTrue(part["clip"] in plan["clips"], part)
        new = plan["who"]["new"]
        self.assertEqual((dict(new["options"], wrist=0), {k: new[k] for k in ("body", "hand")}, new["options"]["wrist"]), (dict(plan["who"]["newest"]["options"], wrist=0), {k: bodies.DESIGNS["drawn"][k] for k in ("body", "hand")}, bodies.DESIGNS["drawn"]["wrist"]))
        self.assertTrue("simpler robot only" in new["label"] and "unscored" not in new)                 # the same controller on the robot as drawn, and the claim about it is about the other robot
        for who in plan["who"].values():                        # two separate agents reproduced it (STATUS.md, 23 December)
            if who.get("batch") == "base02":
                self.assertEqual(who["label"], "baseline")


class Pictures(unittest.TestCase):
    def test_texts_fit_and_every_frame_says_simulated(self):
        seen, pill = [], draw.pill
        with patch.object(draw, "pill", lambda *a, **k: (seen.append(a[3]), pill(*a, **k))[1]):
            for task in words.TASKS:
                for name, c in conditions.CONDITIONS.items():
                    r = made(task=task)
                    r.update(condition=record.clean(vars(c)) if not isinstance(c, dict) else c, controller="camera", options=dict(feel=True, retry=True))
                    r["condition"].setdefault("name", name)
                    picture, d = clip.canvas()
                    draw.header(d, words.TASKS[task], f"{words.room(r).capitalize()}, camera controller, {words.errors(r['condition'], True)}, baseline", "picture stopped", "12.3 s of 45.6 s")
                    draw.side(d, r, None)
        self.assertEqual({*seen}, {"SIMULATED"})
        self.assertEqual(len(seen), len(words.TASKS) * len(conditions.CONDITIONS))
        with self.assertRaisesRegex(ValueError, "No room"):
            clip.put(d, 0, 0, "word " * 200, 40, width=600)

    def test_words(self):
        self.assertEqual(words.hit("blpad", "surface", [], "mug"), ("The right fingers hit the table", "hit the table"))
        self.assertEqual(words.hit("upper_unit", "aupper", [], "mug")[0], "The left upper arm hit the wall cabinet")
        self.assertEqual([words.hit(*x, [], "bowl")[1] for x in (("leftmast", "aupper"), ("aupper", "leftmast"))], ["hit the robot body"] * 2)         # it said "hit the something"
        self.assertEqual({words.thing(g, [], "mug") for g in proof.BASE}, {"robot body"})
        self.assertEqual([words.hit("alpad", g, [], t)[1] for g, t in (("surface", "shelf"), ("draining_board", "rack"), ("sill", "drawer"))], ["hit the shelf", "hit the draining board", "hit the cabinet"])
        self.assertEqual(words.reason(made(refusal="no_path"), []), "The robot did not move.")
        self.assertEqual(words.cause(made(refusal="no_path")), "Cause: refusing, it found no safe way")
        self.assertEqual([words.added(dict(options=o)) for o in ({}, dict(feel=True), dict(feel=dict(beside=.015), centre=True, planner=dict(wide=True)))],
                         ["", "Added: the robot feels for the table", "Added: the robot feels for the table, centres the hands and searches longer"])
        watching = dict(options=dict(guard=dict(watch=True)))
        self.assertEqual((words.added(watching), words.added(dict(options=dict(guard=True)))), (f"Added: the robot {words.WATCHES}", f"Added: the robot {words.STEPS['guard']}"))     # one that only watches stops nothing
        for r in (*(dict(options=dict(candidate.OPTIONS, planner=p)) for p in (*candidate.PLANNER.values(), *candidate6.PLANNER.values())), *(dict(options=dict(z.OPTIONS, planner=z.PLANNER["camera"])) for z in (candidate7, candidate8)), watching):       # the line under a grid, also with every switch of a candidate
            line, on = draw.told_added(clip.canvas()[1], r), [words.plain(k, v) for k, v in words.switches(r["options"]).items()]
            told = [x for x in on if x in line]
            self.assertTrue(told and told == on[:len(told)], line)                          # the first ones, and how many are left out
            left = len(on) - len(told)
            self.assertEqual(line.endswith(f", and {left} more step" + "s" * (left > 1)), left > 0, line)
            self.assertEqual("more step" in line, left > 0, line)
            clip.put(clip.canvas()[1], 24, 0, line + ".", 28, width=clip.W - 48)
        for few in ("fingers closed on nothing", "no firm grip at first", "ended too early", "hit unseen cabinet", "brushed unseen cabinet", "touched unseen cabinet", "hit the canister", "hit the draining board", "hit the cabinet below", "hit the right upper arm", "did not get a firm grip", "nearly tipped over",
                    "turned the wrong way", "did not stand still", "found no safe way", "pushed, not carried", "pushed without a grip", "dragged, not carried", "turned on the table", "let go off its goal"):
            draw.strip(clip.canvas(size=(372, 222))[1], (372, 222), False, few)
        none, some = (conditions.CONDITIONS[name].record() for name in ("none", "firstbuild"))
        self.assertEqual(words.told(dict(count=[15, 30]), some), "15 of 30 requests delivered by this controller with these errors")
        self.assertEqual(words.told(dict(count=[93, 150], label="baseline"), none), "93 of 150 requests delivered by this controller with no errors injected (baseline)")
        for name, c in conditions.CONDITIONS.items():
            r = made(end_mm=5., acquired_ms=120.)
            r["condition"] = c.record()
            take, right, wrong = self.take(r), *(f"1 of 2 requests delivered by this controller with {x}" for x in (("no errors injected", "these errors") if name == "none" else ("these errors", "no errors injected")))
            self.assertEqual((words.said(take, [], self.ref)["count"], proof.clip(take, self.ref)), (right, []), name)
            self.assertIn(right + ".", [row[0] for row in draw.last_card(type("T", (dict,), dict(moments=[]))(take), self.ref)])
            with patch.object(words, "told", lambda *_: wrong):
                self.assertEqual(proof.clip(take, self.ref), [f"count: {wrong}"])

    def take(self, r, touches=(), hands="a", article=("cup",)):
        return dict(record=r, touches=[(t, a, b, [0., 0., 1.]) for t, a, b in touches], about=dict(article=list(article), hands=list(hands), phases=r["metrics"]["observed"]["phases"] if r["executed"] else []), ref=dict(batch="x", index=0), commit="0" * 40)

    def test_the_part_that_was_not_seen_turns_red_in_the_picture_only(self):
        light = np.array([.9, .9, .8, 1.], dtype=np.float32).round(2).tolist()
        m = mj.MjModel.from_xml_string('<mujoco><worldbody><geom name="wall" type="box" size="1 .1 1" rgba=".9 .9 .8 1"/><geom name="upper" type="box" size=".3 .1 .3" pos="0 .3 1" rgba=".9 .9 .8 1"/></worldbody></mujoco>')
        v, scene = mj.MjData(m), mj.MjvScene(m, 50)
        mj.mj_forward(m, v)
        mj.mjv_updateScene(m, v, mj.MjvOption(), None, view.camera((0, 0, 0), 3., (90, -20)), mj.mjtCatBit.mjCAT_ALL, scene)
        draw.tint(scene, m.geom("upper").id)
        color = {m.geom(g.objid).name: g.rgba.round(2).tolist() for g in scene.geoms[:scene.ngeom] if g.objtype == mj.mjtObj.mjOBJ_GEOM}
        self.assertEqual(color["wall"], light)
        self.assertGreater(color["upper"][0], color["upper"][1] + .25)
        self.assertEqual(m.geom("upper").rgba.round(2).tolist(), light)

    def test_words_on_a_pair_of_pictures(self):
        """The label stays in the picture and clear of the ring and the step, a meant touch is told in green, and nothing runs into the line at the foot."""
        picture, seen = Image.new("RGB", draw.HALF), []
        with patch.object(draw, "pill", lambda d, x, y, text, size, *_: seen.append((x, y, d.textlength(text, font=clip.face(size, True)) + 28))):
            for spot in ((512, 126), (40, 300), (900, 300), (474, 600), (474, 30), (10, 10)):
                draw.Eye.mark(SimpleNamespace(size=draw.HALF), picture, spot, "wall cabinet the robot had not seen")
                x, y, wide = seen[-1]
                self.assertTrue(8 <= x and x + wide <= draw.HALF[0] - 8 and draw.STEPS <= y <= draw.HALF[1] - 58 - 39, (spot, seen[-1]))
                self.assertFalse(x < spot[0] + 35 and x + wide > spot[0] - 35 and y < spot[1] + 35 and y + 39 > spot[1] - 35, (spot, seen[-1]))
        felt = dict(t=10.1, text="The left hand feels for the table: 6.0 N, 10 N is allowed", at=(), bad=False, missed="", short="", brief=False)
        lost = dict(felt, t=8.2, text="The left hand did not get a firm grip on the spoon", bad=True)
        fake = type("Fake", (dict,), dict(end=20., step=lambda self, t: "carry", marked=()))
        r = made(task="spoon", end_mm=2., acquired_ms=120.)
        r["condition"] = conditions.CONDITIONS["firstbuild"].record()
        takes = [fake(record=dict(r, options=o), about=dict(phases=[]), commit="0" * 40) for o in ({}, dict(feel=True))]
        for take, z in zip(takes, (lost, felt)):
            take.moments, take.first = [z], z if z["bad"] else None
        eye = SimpleNamespace(picture=lambda *a: Image.new("RGB", draw.HALF), camera=lambda t: None, cam=None, now=lambda t: None, close=lambda: None, size=draw.HALF)
        cam, drawn, put = SimpleNamespace(azimuth=0, elevation=0, distance=1.), [], clip.put
        with patch.object(draw.view, "choose", lambda *a: (cam, 1., 1)), patch.object(draw, "Eye", lambda *a: eye), patch.object(draw, "roll", lambda out, clock, frame, *a, **k: [frame(t, False) for t in (5., 11., 20.)]), \
                patch.object(draw, "put", lambda d, x, y, text, size, color=clip.WHITE, *a, **k: drawn.append((text, color, y, put(d, x, y, text, size, color, *a, **k))) or drawn[-1][3]):
            draw.pair(takes, [dict(count=[0, 10], label="baseline"), dict(count=[9, 10], label="feeling alone, count not yet checked")], "x.mp4")
        told = [(text, color) for text, color, *_ in drawn if " s: " in text]
        self.assertEqual(told, [(f"8.2 s: {lost['text']}", draw.RED), (f"10.1 s: {felt['text']}", draw.TEAL), (f"8.2 s: {lost['text']}", draw.RED)])      # at 5 s nothing yet, and at the end the verdict stands there
        foot = {y for text, _, y, _ in drawn if text.startswith("The robot is not told")}
        self.assertLessEqual(max(low for text, _, _, low in drawn if " s: " in text), min(foot))

    def test_a_grip_that_never_was_is_not_called_lost(self):
        for held, event, t, text in ((0., True, 6.7, "The left hand did not get a firm grip on the mug"), (90., True, 6.7, "The left hand did not get a firm grip on the mug"),
                                     (120., False, 8., "The left hand lost its grip on the mug")):
            r = made([("acquire", 6.7)] * event + [("pair", 12.), ("lift", 12.), ("place", 16.)], first_loss=[t, "Lift", ""], acquired_ms=held, end_mm=200., carry_fraction=.1)
            z, = words.moments(self.take(r))
            self.assertEqual((z["text"], z["t"], z["at"]), (text, t, ["a"]))        # and the ring goes to the hand, not to the middle of the mug
        self.assertEqual(words.cause(r), "Cause: carrying, it went wrong between the grip and the release")
        r = made([("acquire", 6.7), ("pair", 12.), ("lift", 12.), ("place", 16.)], first_loss=[6.7, "Lift", "b"], acquired_ms=0., end_mm=200.4, task="bowl", carry_fraction=0.)
        z, = words.moments(self.take(r, hands="ab", article=["wall0"]))
        self.assertEqual((z["text"], z["short"], z["at"]), ("The left hand did not get a firm grip on the bowl", "did not get a firm grip", ["a"]))
        self.assertEqual(words.reason(r, [z]), "The left hand did not get a firm grip on the bowl. The bowl ended 200 mm from its goal, 25 mm is allowed.")
        self.assertEqual(words.cause(r), "Cause: gripping, it did not get a firm grip")
        r["metrics"]["first_loss"] = [6.7, "Lift", ""]
        self.assertEqual([words.moments(self.take(r, hands="ab"))[0][k] for k in ("text", "at")], ["The hands did not get a firm grip on the bowl", ["a", "b"]])
        r = made([("pair", 12.), ("place", 16.)], first_loss=[9.1, "Yield", "a"], acquired_ms=120., end_mm=200., task="handoff", carry_fraction=.5)       # the second hand loses what it held
        r["metrics"]["observed"]["windows"] = dict(r["metrics"]["observed"]["windows"], share=9.)
        self.assertEqual(words.moments(self.take(r, hands="ab"))[0]["text"], "The right hand lost its grip on the box")

    def loose(self, r, hands="a", article=("cup",), **contacts):
        """-> (sentences about the grip, what film/proof.py says of a run in which only they could be wrong)"""
        take, ref = self.take(r, hands=hands, article=article, **contacts), dict(count=[1, 2], batch="x", controller="known", options={}, index=0, condition="none")
        return [z["text"] for z in words.moments(take) if "grip" in z["text"]], proof.clip(take, ref)

    def test_a_tick_without_contact_is_no_lost_grip(self):
        """Request 70 of base02, known, firstbuild: 50 ms without contact in 21.75 s of carrying, and 7 s later the open hand hits the table. The film had
        stopped at the first of these ticks and said that the hand lost its grip on the box."""
        w = dict(grip=12.78, take=14.48, share=29.46, release=36.23, stop=41.23)
        r = made([("collision", 36.425), ("slip", 36.23)], task="handoff", interference=["blpad", "surface"], first_loss=[29.55, "Yield", ""], acquired_ms=120., overlap_ms=150., clear_s=14.42,
                 carry_fraction=.9977, end_mm=12.3)
        r["metrics"]["observed"].update(windows=w, touches=[dict(start=36.4282, end=38.09, hand="b", peak_N=9.4, deliberate=False, geom="blpad")])
        r["cause"] = "releasing"
        take = self.take(r, [(36.43 + .005 * n, "blpad", "surface") for n in range(9)], "ab", ["box"])
        z, = words.moments(take)
        self.assertEqual((z["text"], z["t"]), ("The right fingers hit the table with up to 9 N", 36.425))
        self.assertEqual(words.reason(r, [z]), "The right fingers hit the table with up to 9 N. The end state is right, but that alone counts as a failure.")
        self.assertEqual(proof.clip(take, dict(count=[1, 2])), [])
        # film/proof.py finds the old sentence by the numbers of the hold
        found = proof.Run(r, dict(contacts=proof.spans([(t, a, b, *p) for t, a, b, p in take["touches"]]), about=take["about"]))
        self.assertFalse(proof.judge(found, "", "The right hand lost its grip on the box"))
        self.assertFalse(proof.few(found, "lost its grip"))
        with patch.object(words, "hold", lambda r, who: "lost"):
            self.assertTrue(any("lost its grip" in x for x in proof.clip(take, dict(count=[1, 2]))))

    W = dict(grip=5., take=6., share=20., release=30., stop=32.)

    def track(self, *gaps, lies=False, drops=16., bits=3):
        """metrics.track of a run of 30 s whose object is carried at 862 mm. gaps: (from, to) in s, without both fingers of any hand on it; it goes down by ``drops`` mm in the first of them. -> as score/way.py writes it"""
        t = np.arange(0., 31., .005)
        rows = np.c_[t, np.zeros((len(t), 2)), np.full(len(t), .862), np.zeros(len(t)), np.ones(len(t)), np.full(len(t), bits), np.full(len(t), -1.)]
        for n, (a, b) in enumerate(gaps):
            inside = (t >= a - 1e-6) & (t < b - 1e-6)
            rows[inside, 6] = 32 * lies
            if n == 0:
                rows[:, 3] -= 1e-3 * drops * np.clip((t - a) / (b - a), 0., 1.)
        return base64.b64encode(zlib.compress(rows.astype("<f4").tobytes())).decode()

    def slid(self, task="handoff", events=(), drift=16.4, track=None, **more):
        """-> (take, its moments) of a run with a slip that no verdict counts"""
        r = made([("slip", 30.), *events], task=task, **dict(dict(drift_mm=drift, end_mm=5., acquired_ms=120., overlap_ms=150., clear_s=14., carry_fraction=.997), **more))
        r["metrics"]["observed"]["windows"] = dict(self.W, share=20. if task == "handoff" else None)
        if track:
            r["metrics"]["track"] = track
        take = self.take(r, hands="ab" if task == "handoff" else "a", article=("box" if task == "handoff" else task,))
        return take, words.moments(take)

    def test_what_fell_and_was_caught_is_told(self):
        """Request 25 of p3l-drawn-r6: as the first hand let go, the box fell 16 mm between the fingers of the second one. The card said "No collision and no drop", and no caption told of it."""
        ref, fall = dict(count=[1, 2]), "When the first hand let go, the second one did not hold the box firmly: it fell 16 mm and was caught"
        rule_ = "The scoring rule does not count that as a drop"
        take, z = self.slid(track=self.track((20.1, 20.16)))
        self.assertEqual([(round(x["t"], 3), x["text"], x["short"], x["bad"], x["at"], x["caught"]) for x in z], [(20.1, fall, "fell and was caught", False, ["article"], True)])
        self.assertTrue(words.reason(take["record"], z).startswith(f"No collision. {fall}. {rule_}. How hard the box was pressed"), words.reason(take["record"], z))
        self.assertEqual((take["record"]["delivered_with_touch"], proof.clip(take, ref)), (True, []))
        for wrong in (None, (None, "The box slipped 16.4 mm in the grip", "slipped in the grip", False), (20.1, fall.replace("16", "12"), "fell and was caught", True), (21., fall, "fell and was caught", True),
                      (20.1, "The grip on the box failed for a moment: it fell 16 mm and was caught", "fell and was caught", True)):          # nothing at all, too little, too few mm, at another time, another reason
            with patch.object(words, "slipped", lambda r: wrong):
                self.assertTrue(proof.clip(take, ref), wrong)
        short = "The grip on the mug failed for a moment: it fell 16 mm and was caught"
        for task, track, text in (("mug", self.track((8., 8.05)), short), ("mug", self.track((8., 8.03), (8.04, 8.05)), short),
                                  ("mug", self.track((8., 8.05), drops=7.), None), ("mug", self.track((8., 8.05), drops=60.), None),          # less than a slip; and more than it moved in the hand, so the hand went down too
                                  ("mug", self.track((8., 8.05), lies=True), None), ("mug", self.track((4., 5.)), None), ("mug", self.track((29., 31.)), None),      # it lay on something; before the grip; never held again
                                  ("mug", None, None)):                                     # a record from before the ticks were kept
            take, z = self.slid(task, track=track)
            r, slide = take["record"], "The mug slipped 16 mm in the grip"
            self.assertEqual([x["text"] for x in z], [text] * bool(text))
            self.assertTrue(words.reason(r, z).startswith(f"No collision. {text}. {rule_}. " if text else f"No collision and no drop. {slide}. "), words.reason(r, z))
            self.assertEqual(proof.clip(take, ref), [], (task, text))
            for x, good in (("No collision and no drop", not text), (rule_, bool(text)), (slide, not text), ("No collision, no drop, and nothing was pressed too hard", False)):
                self.assertIs(proof.judge(proof.Run(r), "", x), good, x)
        r = self.slid("drawer", open_result=140.)[0]["record"]                                                            # a press of 0 N, and still a slip
        self.assertEqual(words.pressed(r), "No collision and no drop. The drawer slipped 16 mm in the grip. Nothing was pressed too hard")
        self.assertEqual(words.slipped(made([], task="handoff")), None)
        # a run that failed: told in red where no lost grip says it already
        take, z = self.slid(track=self.track((20.1, 20.16)), events=[("place", 31.)], end_mm=60.)
        self.assertEqual(([(x["text"], x["bad"], x["counts"]) for x in z], words.reason(take["record"], z), proof.clip(take, ref)), ([(fall, True, False)], f"{fall}. The box ended 60 mm from its goal, 25 mm is allowed.", []))
        take, z = self.slid(track=self.track((20.1, 20.16)), events=[("pair", 30.), ("place", 31.)], end_mm=60., first_loss=[20.1, "Yield", ""], carry_fraction=.6)
        self.assertEqual([x["text"] for x in z], ["The right hand lost its grip on the box"])

    def test_the_real_hand_over_that_was_filmed_without_a_word_on_its_fall(self):
        path = store.HOME / "results" / "p3l-drawn-r6.jsonl"
        if not path.is_file():
            self.skipTest("the queue on this machine has no results of p3l-drawn-r6")
        _, r = shoot.find(dict(batch="p3l-drawn-r6", controller="camera", index=25, condition="firstbuild", set="dev150"))
        t, text, _, fell = words.slipped(r)
        self.assertEqual((round(t, 2), text, fell), (27.52, "When the first hand let go, the second one did not hold the box firmly: it fell 16 mm and was caught", True))
        self.assertAlmostEqual(r["metrics"]["drift_mm"], 16.08, delta=.01)

    def test_what_fell_and_was_caught_is_amber_and_stops_the_picture(self):
        z = dict(bad=False, caught=True)
        self.assertEqual([draw.tone(x) for x in (z, dict(z, bad=True), dict(bad=False), dict(bad=True))], [clip.AMBER, clip.RED, clip.TEAL, clip.RED])
        source = inspect.getsource(draw.Take.__init__)
        self.assertIn('or next((z for z in self.moments if z["caught"]), None)', source)
        self.assertIn('(z["bad"] or z["caught"]) and z["at"]', source)

    def test_no_word_beside_the_picture_touches_the_line_of_the_run(self):
        """The small line under "What went wrong" stood on the progress bar, and in 8-new-drawer the red mark covered a part of it."""
        for options in ({}, dict(candidate.OPTIONS, planner=candidate.PLANNER["camera"]), dict(candidate.OPTIONS, planner=candidate6.PLANNER["camera"]), pick.shots()["who"]["new"]["options"], *(dict(z.OPTIONS, planner=z.PLANNER["camera"]) for z in (candidate7, candidate8))):
            for name in ("firstbuild", "firstbuild-high", "none"):
                r = made(task="mug")
                r.update(options=options, controller="camera", condition=conditions.CONDITIONS[name].record())
                for shown in ([], [dict(t=13.1, short="did not get a firm grip", bad=True)], [dict(t=13.1, short="did not get a firm grip", bad=True)] * 9):
                    picture, d = clip.canvas()
                    before = np.asarray(picture).copy()
                    self.assertLessEqual(draw.side(d, r, shown), draw.LOW)
                    self.assertTrue((np.asarray(picture)[draw.LOW:] == before[draw.LOW:]).all(), (options, name))

    def test_a_grip_is_lost_only_when_a_check_of_the_scorer_says_so(self):
        base = dict(first_loss=[8., "Transfer", ""], acquired_ms=120., overlap_ms=0., clear_s=2., carry_fraction=.95, end_mm=60.)
        lost, late, none = (f"The left hand {x}" for x in ("lost its grip on the mug", "did not get a firm grip on the mug at first", "did not get a firm grip on the mug"))
        fell = lambda t: dict(t=t, held=True, phase="Transfer", fall_mm=20.)
        for events, more, want in (((), {}, []), (("pair",), dict(carry_fraction=.6), [lost]), (("lift",), dict(clear_s=0.), [lost]),
                                   (("lift",), dict(clear_s=0., carry_fraction=.999), []),                              # request 136, camera: never up, but held but for one tick
                                   ((), dict(drop=fell(8.2)), [lost]), ((), dict(drop=fell(11.)), []),                   # it fell 3 s later: another moment
                                   (("acquire",), dict(first_loss=[6.7, "Lift", ""], acquired_ms=0.), [late]),           # request 5, known, mid: held 96 % of the way
                                   (("acquire", "pair"), dict(first_loss=[6.7, "Lift", ""], acquired_ms=0., carry_fraction=.85), [late]),
                                   (("acquire", "pair", "lift"), dict(first_loss=[6.7, "Lift", ""], acquired_ms=0., carry_fraction=.1, clear_s=0.), [none]),
                                   ((), dict(first_loss=[6.75, "Lift", ""]), []), (("pair",), dict(first_loss=[6.75, "Lift", ""], carry_fraction=.1), [late])):
            r = made([(e, 12.) for e in events] + [("place", 16.)], **dict(base, **more))
            with self.subTest(events=events, more=more):
                self.assertEqual(self.loose(r), (want, []))
        r = made([("acquire", 6.7), ("pair", 12.), ("open", 16.)], task="drawer", open_result=40., **dict(base, first_loss=[6.7, "Pull", ""], acquired_ms=0., carry_fraction=.5))
        self.assertEqual(self.loose(r, article=["knob0"]), (["The left hand did not get a firm grip on the drawer"], []))                         # there is no lift to speak of

    def test_only_what_is_drawn_is_up_to(self):
        c = conditions.CONDITIONS["firstbuild"].record()
        self.assertEqual(words.errors(c), "errors of a first build: scene shifted by 10 mm, 6 mm higher, joints off by up to 0.3 degrees, slack 0.9 degrees, grip friction at 70%")
        low = dict(c, low_mm=-6.)                                                               # the scene lower than the robot thinks
        self.assertIn("6 mm lower", words.errors(low))
        self.assertTrue(proof.errors_right(low, words.errors(low)))
        a, b = (conditions.Errors(conditions.CONDITIONS["firstbuild"], seed) for seed in (1, 2))
        self.assertTrue(all(np.isclose(np.hypot(*e.shift[:2]), .010) and np.isclose(e.shift[2], .006) and np.ptp(np.abs(e.zero)) > .001 and np.abs(e.zero).max() <= .005 for e in (a, b)))

    def test_the_force_is_that_of_the_hand_that_hit(self):
        """Request 48 of base02, known: the right hand came down first, with 6.3 N, the left one 80 ms later with 9.0 N."""
        r = made([("collision", 8.85), ("place", 16.)], interference=["blpad", "surface"], end_mm=32.8, task="bowl")
        r["metrics"]["observed"]["touches"] = [dict(start=8.7955, end=9.376, hand="b", peak_N=6.34, deliberate=False), dict(start=8.8782, end=9.384, hand="a", peak_N=9.03, deliberate=False)]
        rows = [(8.855 + .005 * n, "blpad", "surface") for n in range(5)] + [(8.88, "alpad", "surface")]
        for _ in range(2):                                                          # in whatever order the record lists them
            self.assertEqual([z["text"] for z in words.moments(self.take(r, rows, "ab"))], ["The right fingers hit the table with up to 6 N"])
            r["metrics"]["observed"]["touches"].reverse()
            r["metrics"]["observed"]["touches"][0]["start"] = 8.86                  # and when both hands are down by then
        r["metrics"]["interference"] = ["bupper", "side_return"]                    # an arm has no force on record
        self.assertEqual(words.moments(self.take(r, [(8.855 + .005 * n, "bupper", "side_return") for n in range(5)], "ab"))[0]["text"], "The right upper arm hit the side panel")
        r["metrics"]["observed"]["touches"][1]["peak_N"] = 10.4
        self.assertEqual([z["text"] for z in words.moments(self.take(r, rows, "ab"))][1], "The left fingers pressed on the table with 10.4 N, 10 N is allowed")     # not "10 N, 10 N is allowed"

    def test_a_light_touch_with_a_hand_that_was_not_open_enough_is_no_hit(self):
        """Request 1 of film-new02: the hand felt for the edge of the table with 0.8 N and had opened 101.6 of the planned 104 mm. The film said that the fingers hit the table, and another
        one calls 0.9 N allowed."""
        def run(**change):
            r = made([("collision", 8.85)], interference=["alpad", "surface"], end_mm=4.9, acquired_ms=120.)
            touch = dict(start=8.8523, end=9.214, hand="a", peak_N=.814, deliberate=False, geom="arnose", phase="+feel edge", fault="shut", open_mm=101.554)
            r["metrics"]["observed"]["touches"] = [dict(touch, **change)]
            return r, self.take(r, [(8.855 + .005 * n, "alpad", "surface") for n in range(70)])
        for phase, where in (("+feel edge", "the edge of the table"), ("+feel", "the table")):
            r, take = run(phase=phase)
            z, = words.moments(take)
            text = f"The left hand felt for {where} with 0.8 N, but it was more than 2 mm less open than planned"
            self.assertEqual((z["text"], z["short"], z["bad"], z["counts"], z["at"]), (text, "hand not open enough", True, True, [[0., 0., 1.]]))
            self.assertEqual(words.reason(r, [z]), f"{text}. The scoring rule counts such a touch as a collision, however light it is. The end state is right, but that alone counts as a failure.")
            self.assertEqual(proof.clip(take, self.ref), [])
            clip.put(clip.canvas()[1], 24, 1010, f"18.8 s: {text}", 40, bold=True, width=clip.W - 48)
            with patch.object(words, "ajar", lambda z: False):                                 # the words of before
                self.assertTrue(any("hit the table with up to 1 N" in x for x in proof.clip(take, self.ref)))
        for change, said in ((dict(fault="speed"), "hit the table with up to 1 N"), (dict(phase="Enter"), "hit the table with up to 1 N"), (dict(peak_N=12.4), "hit the table with up to 12 N")):      # these are hits
            r, take = run(**change)
            self.assertIn(said, words.moments(take)[0]["text"])
            self.assertEqual(proof.clip(take, self.ref), [], change)
            with patch.object(words, "ajar", lambda z: True):
                self.assertTrue(any("less open than planned" in x for x in proof.clip(take, self.ref)), change)

    def test_a_part_the_camera_missed_is_named_however_short_the_contact(self):
        """Request 6 of base02, camera: the forearm brushes the wall cabinet for 10 ms at most, then the robot nearly tips over."""
        r = made([("tip", 5.885)], interference=["abeltcase", "upper_unit"], unseen=["upper_unit"], pose=dict(meets=True), task="scrubber", end_mm=2.3)
        self.assertEqual(r["cause"], "seeing")
        z = words.moments(self.take(r, [(5.82, "abeltcase", "upper_unit"), (5.825, "abeltcase", "upper_unit"), (5.835, "abeltcase", "upper_unit")]))
        self.assertEqual([(x["t"], x["text"], x["at"], x["missed"]) for x in z], [(5.82, "The left forearm touched the wall cabinet, which the robot had not seen", [[0., 0., 1.]], "wall cabinet"),
                                                                                    (5.885, "The robot came close to tipping over", [], "")])
        self.assertEqual(words.reason(r, z), "The left forearm touched the wall cabinet, which the robot had not seen. The robot came close to tipping over. The end state is right, but that alone counts as a failure.")
        self.assertEqual((words.cause(r), words.short(r, z)), ("Cause: seeing, the robot had not seen the wall cabinet", "touched unseen cabinet"))
        hard = made([("collision", 5.83)], interference=["abeltcase", "upper_unit"], unseen=["upper_unit"], pose=dict(meets=True))
        z = words.moments(self.take(hard, [(5.6, "abeltcase", "upper_unit"), *((5.835 + .005 * n, "abeltcase", "upper_unit") for n in range(5))]))
        self.assertEqual([(x["t"], x["text"]) for x in z], [(5.6, "The left forearm hit the wall cabinet, which the robot had not seen")])      # brushed and hit: one event, at its first touch
        fine = made(interference=["aupper", "side_return"], end_mm=5.)
        z = words.moments(self.take(fine, [(5.6, "aupper", "side_return")]))
        self.assertEqual(([x["bad"] for x in z], words.reason(fine, z)), ([False], "No collision and no drop. How hard the mug was pressed on its support was not recorded. The mug ended 5 mm from its goal, 25 mm is allowed. "
                                                                                   "The left upper arm touched the side panel, too briefly to count."))
        fine = made(interference=["aupper", "side_return"], end_mm=5., hits=[])         # a newer record knows that it was no hard hit either
        self.assertIn("The left upper arm brushed the side panel, too briefly and too lightly to count.", words.reason(fine, words.moments(self.take(fine, [(5.6, "aupper", "side_return")]))))

    def test_a_hard_hit_alone_has_its_own_sentence(self):
        """Requests 74 and 149 of base03, known, firstbuild, and one with a cabinet that the camera missed. No 20 ms in one piece, so no accident is on record."""
        hit = lambda part, thing, start, ms, force: dict(kind="room", part=part, thing=thing, phase="Reach", start=start, end=start + ms / 1e3, pressed_ms=ms, looks=0, peak_N=force, Ns=.4, counted=False)
        fine = "The end state is right, but that alone counts as a failure."
        r = made(hits=[hit("abeltcase", "upper_unit", 4.58325, 1.5, 260.62), hit("aupper", "side_return", 4.9, 1., 40.)], end_mm=5.)
        self.assertEqual((r["delivered"], r["delivered_with_touch"], r["cause"]), (True, False, "reaching"))
        z, = words.moments(self.take(r))                                    # no look of the take fell into it
        self.assertEqual((z["t"], z["text"], z["short"], z["at"], z["bad"], z["counts"], z["missed"]),
                         (4.58325, "The left forearm hit the wall cabinet with 261 N, 10 N is allowed", "hit the wall cabinet", [], True, True, ""))
        self.assertEqual((words.reason(r, [z]), words.short(r, [z])), (f"{z['text']}. {fine}", "hit the wall cabinet"))
        self.assertEqual(words.cause(r), "Cause: reaching, it went wrong before the hand closed")
        r = made(hits=[hit("aupper", "side_return", 4.98925, 2.5, 10.04)], interference=["aupper", "side_return"], end_mm=5.)
        z, = words.moments(self.take(r, [(4.9, "aupper", "side_return"), (4.99, "aupper", "side_return")]))
        self.assertEqual((z["t"], z["text"], z["at"]), (4.98925, "The left upper arm hit the side panel with 10.04 N, 10 N is allowed", [[0., 0., 1.]]))
        for met, looks in ((None, []), (["abeltcase", "upper_unit"], [(4.585, "abeltcase", "upper_unit")])):        # between two looks, and seen by one: told once
            r = made(hits=[hit("abeltcase", "upper_unit", 4.58325, 1.5, 260.62)], interference=met, unseen=["upper_unit"], pose=dict(meets=True), end_mm=5.)
            z, = words.moments(self.take(r, looks))
            self.assertEqual((z["text"], z["missed"]), ("The left forearm hit the wall cabinet, which the robot had not seen, with 261 N, 10 N is allowed", "wall cabinet"))
            self.assertEqual((r["cause"], words.cause(r), words.short(r, [z])), ("seeing", "Cause: seeing, the robot had not seen the wall cabinet", "hit unseen cabinet"))
        r = made(hits=[hit("leftmast", "aupper", 89.91, 3., 121.2)], end_mm=5., acquired_ms=120.)                                      # the arm and a post of its own robot: request 9 of dev150 with the second candidate
        take = self.take(r)
        z, = words.moments(take)
        self.assertEqual((z["text"], z["short"], proof.clip(take, self.ref)), ("The left upper arm hit the robot body with 121 N, 10 N is allowed", "hit the robot body", []))
        old = verdict.by_the_old_rule(made(hits=[hit("abeltcase", "upper_unit", 4.58325, 1.5, 260.62)], end_mm=5.))
        self.assertEqual((words.moments(self.take(old)), words.cause(old)), ([], ""))

    ref = dict(count=[1, 2], batch="x", controller="known", options={}, index=0, condition="none")

    def struck(self, *hits, events=(), looks=(), hands="a", **more):
        """A made-up run with these hits (part, thing, start, ms, N), judged by the rules of today. -> (its take, its moments)"""
        rows = [dict(kind="article" if b == "cup" else "room", part=a, thing=b, phase="Reach", start=t, end=t + ms / 1e3, pressed_ms=ms, looks=0, peak_N=n, Ns=.4, counted=False) for a, b, t, ms, n in hits]
        take = self.take(made(events, hits=rows, **dict(dict(end_mm=5., acquired_ms=120., clear_s=1., carry_fraction=1.), **more)), looks, hands)
        return take, words.moments(take)

    def test_a_hard_hit_is_told_whatever_else_went_wrong(self):
        """And film/proof.py lets each of these runs through: a hit alone, a hit and a wrong end, a hit before and after an accident, and one that the camera had missed."""
        case, unit = ("abeltcase", "upper_unit", 4.58325, 1.5, 260.62), "The left forearm hit the wall cabinet with 261 N, 10 N is allowed"
        far = "The mug ended 60 mm from its goal, 25 mm is allowed."
        for more, reason in ((dict(), f"{unit}. The end state is right, but that alone counts as a failure."),
                             (dict(events=[("place", 16.)], end_mm=60.), f"{unit}. {far}"),
                             (dict(drop=dict(t=9., held=True, phase="Transfer", fall_mm=14.)), f"{unit}. The end state is right, but that alone counts as a failure."),
                             (dict(events=[("tip", 4.)], tip_mm=20.), f"The robot came close to tipping over. {unit}. The end state is right, but that alone counts as a failure.")):
            take, z = self.struck(case, **more)
            self.assertEqual((words.reason(take["record"], z), [x["text"] for x in z if x["hard"]]), (reason, [unit]))
            self.assertEqual(proof.clip(take, self.ref), [], more)
        # an accident elsewhere: both are told. The same limb on the same thing: one event, told once
        table = [(9. + .005 * k, "apalm", "surface") for k in range(6)]
        take, z = self.struck(case, events=[("collision", 9.)], looks=table, interference=["apalm", "surface"])
        self.assertEqual(([x["text"] for x in z], proof.clip(take, self.ref)), ([unit, "The left hand hit the table"], []))
        late = ("abeltcase", "upper_unit", 11., 1.5, 260.62)
        take, z = self.struck(late, events=[("collision", 9.)], looks=table, interference=["apalm", "surface"])
        self.assertEqual((words.reason(take["record"], z), proof.clip(take, self.ref)), (f"The left hand hit the table. {unit}. The end state is right, but that alone counts as a failure.", []))
        take, z = self.struck(("apalm", "surface", 9.001, 30., 80.), late, events=[("collision", 9.)], looks=table, interference=["apalm", "surface"])
        self.assertEqual(([x["text"] for x in z], proof.clip(take, self.ref)), (["The left hand hit the table"], []))
        # a part that the camera missed, and no look of the monitor in it: the cause is seeing without an entry under interference
        for more in (dict(), dict(events=[("place", 16.)], end_mm=60.)):
            take, z = self.struck(case, interference=None, unseen=["upper_unit"], pose=dict(meets=True), **more)
            self.assertEqual((take["record"]["cause"], words.cause(take["record"]), z[0]["missed"]), ("seeing", "Cause: seeing, the robot had not seen the wall cabinet", "wall cabinet"))
            self.assertEqual(proof.clip(take, self.ref), [])
        # the first contact with a part that the camera missed is no brush when it is the second hard hit of the run
        side = ("aupper", "side_return", 4., 1., 40.)
        take, z = self.struck(side, ("abeltcase", "upper_unit", 4.58325, 8., 260.62), looks=[(4.585, "abeltcase", "upper_unit")], interference=None, unseen=["upper_unit"], pose=dict(meets=True))
        self.assertEqual([x["text"] for x in z], ["The left upper arm hit the side panel with 40 N, 10 N is allowed", "The left forearm hit the wall cabinet, which the robot had not seen, with 261 N, 10 N is allowed"])
        self.assertEqual(proof.clip(take, self.ref), [])
        # wheels, the base, and two fingers on each other
        for hit, text in ((("righttire", "panel-1", 9., 30., 44.6), "The right wheel hit the cabinet below with 45 N, 10 N is allowed"), (("box", "floor", 9., 30., 300.2), "The robot body hit the floor with 300 N, 10 N is allowed"),
                          (("alpad", "arpad", 9., 3., 22.9), "The left fingers closed on nothing with 23 N, 10 N is allowed"), (("acarrier", "cup", 9., 3., 218.), "The left hand hit the mug with 218 N, 10 N is allowed")):
            take, z = self.struck(hit)
            self.assertEqual(([x["text"] for x in z], proof.clip(take, self.ref)), ([text], []))

    def test_a_hard_hit_that_is_the_accident_is_on_the_card_too(self):
        """Request 1 of p3c-full30, camera, mid: the grip is lost, the object falls, then the left wheel hits the cabinet below with 1,040 N. The card told of the grip and the fall alone."""
        gone = dict(drop=dict(t=9., held=True, phase="Transfer", fall_mm=14.), first_loss=[8.9, "Transfer", ""], carry_fraction=.5)
        wheel = [(12.505 + .005 * k, "lefttire", "panel-1") for k in range(6)]
        for more, events, looks, last in ((dict(end_mm=60.), [("pair", 12.), ("place", 16.)], wheel, "The mug ended 60 mm from its goal, 25 mm is allowed"), (dict(), [("pair", 12.)], wheel, "The end state is right, but that alone counts as a failure"),
                                          (dict(), [("pair", 12.)], [(11.8, "lefttire", "panel-1"), *wheel], "The end state is right, but that alone counts as a failure")):          # and one that chatters first
            take, z = self.struck(("lefttire", "panel-1", 12.501, 30., 1040.), events=[*events, ("collision", 12.5)], looks=looks, interference=["lefttire", "panel-1"], **gone, **more)
            self.assertEqual((words.reason(take["record"], z), [(x["t"], x["text"]) for x in z if x["hard"]]),
                             (f"The left hand lost its grip on the mug. The mug fell 14 mm. The left wheel hit the cabinet below. {last}.", [(12.5 if looks is wheel else 11.8, "The left wheel hit the cabinet below")]))
            self.assertEqual(proof.clip(take, self.ref), [])
            with patch.object(words, "moments", lambda take: [dict(x, hard=False) for x in z]):         # the card of before: film/proof.py has to miss the hit
                self.assertEqual([x.split(":")[0] for x in proof.clip(take, self.ref)], ["tells of the hard hit"])
        # told first anyway: once is enough
        take, z = self.struck(("lefttire", "panel-1", 12.501, 30., 1040.), events=[("collision", 12.5)], looks=wheel, interference=["lefttire", "panel-1"])
        self.assertEqual((words.reason(take["record"], z), proof.clip(take, self.ref)), ("The left wheel hit the cabinet below. The end state is right, but that alone counts as a failure.", []))

    def test_a_card_tells_of_a_press_that_no_verdict_counts(self):
        """Requests 18 and 25 of film-new02: delivered, with 12.33 N on the table for 0.25 ms. The card said that nothing was pressed too hard."""
        hard = "No collision and no drop. The mug pressed on the table with up to 12 N, above 10 N for 0.25 ms. That is not gentle, but it fails no run. The mug ended 5 mm from its goal, 25 mm is allowed."
        for peak, text in ((12.33, hard), (10.004, hard.replace("up to 12 N", "up to 10.004 N")), (9.96, "No collision, no drop, and nothing was pressed too hard. The mug ended 5 mm from its goal, 25 mm is allowed.")):
            take, z = self.moved(pressed=dict(peak_N=peak, over_ms=.25 * (peak > 10.), thing="surface"))
            self.assertEqual((take["record"]["delivered_with_touch"], words.reason(take["record"], z), proof.clip(take, self.ref)), (True, text, []))
            for other in ("No collision, no drop, and nothing was pressed too hard", "No collision and no drop. How hard the mug was pressed on its support was not recorded"):
                if other not in text:
                    with patch.object(words, "pressed", lambda r: other):
                        self.assertTrue(proof.clip(take, self.ref), other)
        take, z = self.moved(pressed=dict(peak_N=16.9, over_ms=367.25, thing="surface"))                 # a quarter of a thousandth is nothing for a card once it is long
        self.assertIn("up to 17 N, above 10 N for 367 ms. That", words.reason(take["record"], z))
        self.assertEqual(proof.clip(take, self.ref), [])
        for ms, good in ((366, False), (367, True), (368, False)):
            self.assertIs(proof.judge(proof.Run(take["record"]), "", f"The mug pressed on the table with up to 17 N, above 10 N for {ms} ms"), good)
        for wrong in ("The mug pressed on the table with up to 13 N, above 10 N for 0.25 ms", "The mug pressed on the table with up to 12 N, above 10 N for 2 ms", "The mug pressed on the dish rack with up to 12 N, above 10 N for 0.25 ms",
                      "The cup pressed on the table with up to 12 N, above 10 N for 0.25 ms"):
            self.assertIs(proof.judge(proof.Run(self.moved(pressed=dict(peak_N=12.33, over_ms=.25, thing="surface"))[0]["record"]), "", wrong), False, wrong)
        self.assertEqual(words.pressed(self.moved(task="drawer")[0]["record"]), "No collision, no drop, and nothing was pressed too hard")
        for task, text in (("mug", "How hard the mug was pressed on its support was not recorded"), ("scrubber", "How hard the sponge was pressed on its support before and after the wiping was not recorded")):
            r = made(task=task)                                         # from before 24 December, without metrics.press
            self.assertEqual((words.pressed(r), proof.judge(proof.Run(r), "", text)), (f"No collision and no drop. {text}", True))

    def test_the_checker_asks_for_the_hard_hit(self):
        take, z = self.struck(("abeltcase", "upper_unit", 4.58325, 1.5, 260.62), events=[("place", 16.)], end_mm=60.)
        r = proof.Run(take["record"])
        self.assertEqual(r.knocks(), 4.58325)
        for wrong, t in (("The left forearm hit the wall cabinet with 131 N, 10 N is allowed", 4.58325), ("The right forearm hit the wall cabinet with 261 N, 10 N is allowed", 4.58325), ("The left forearm hit the side panel with 261 N, 10 N is allowed", 4.58325),
                         ("The left forearm hit the wall cabinet with 261 N, 10 N is allowed", 5.), ("The left forearm hit the wall cabinet, which the robot had not seen, with 261 N, 10 N is allowed", 4.58325), ("The left forearm hit the wall cabinet", None),
                         ("No collision, no drop, and nothing was pressed too hard", None)):
            self.assertIs(proof.judge(r, "", wrong, t), False, wrong)
        with patch.object(words, "hard", lambda *_: None):                          # the words of before said nothing of it
            self.assertTrue(any(x.startswith("tells of the hard hit") for x in proof.clip(take, self.ref)))

    def moved(self, task="mug", events=(), tool=None, pressed={}, **found):
        """A made-up run whose way holds these numbers. -> (its take, its moments)"""
        off, z = found.pop("off", 0.), dict(press.NOTHING, **{"push_N": 0., "weight_N": 1.5, **pressed})
        if tool:
            z["parts"] = dict(place=dict(peak_N=tool - 1.5, t=12.4, phase="Release", thing="surface"), way=dict(peak_N=20., t=9., phase="Lift", thing="surface"))
        slides = task in ("drawer", "cupboard")
        w = dict(way.NOTHING, from_s=11.7, **dict(dict(push=PUSH if {"pushed_mm", "turned_deg"} & {*found} else None), **found))
        r = made(events, task=task, off=off, hits=[], way=w, press=dict(furniture=True) if slides else z, end_mm=5., open_result=130. if task == "drawer" else 30., acquired_ms=120., clear_s=1., carry_fraction=1.)
        take = self.take(r)
        return take, words.moments(take)

    def test_an_object_that_was_not_carried(self):
        """The rules of 24 December, each with its sentence, its few words, its time and its cause. film/proof.py lets the clip through, and no other words."""
        right = "The end state is right, but that alone counts as a failure."
        for more, text, few, t, cause in (
                (dict(pushed_mm=34.7), "The mug was pushed 35 mm after it was set down, 10 mm is allowed", "pushed, not carried", 12.3, "the mug was not carried all the way to its goal"),
                (dict(pushed_mm=10.04), "The mug was pushed 10.04 mm after it was set down, 10 mm is allowed", "pushed, not carried", 12.3, "the mug was not carried all the way to its goal"),
                (dict(task="palmbrush", pushed_mm=42.), "The brush was pushed 42 mm without a grip on it, 10 mm is allowed", "pushed without a grip", 12.3, "the hand did not hold the brush all the way"),
                (dict(task="drawer", pushed_mm=14.8), "The drawer was pushed 15 mm without a grip on it, 10 mm is allowed", "pushed without a grip", 12.3, "the hand did not hold the drawer all the way"),
                (dict(task="scrubber", slid_mm=60.), "The sponge was pushed 60 mm without a grip on it, 50 mm is allowed", "pushed without a grip", 11.7, "the hand did not hold the sponge all the way"),
                (dict(dragged_mm=150.7, slid_mm=150.7, scrapes=4), "The mug was dragged 151 mm instead of carried, 25 mm is allowed", "dragged, not carried", 11.7, "the mug was not carried all the way to its goal"),
                (dict(slid_mm=151.), "The mug was dragged 151 mm instead of carried, 50 mm is allowed", "dragged, not carried", 11.7, "the mug was not carried all the way to its goal"),
                (dict(task="plate", scrapes=14), "The plate scraped along something in 14 places on its way, 3 are allowed", "dragged, not carried", 11.7, "the plate was not carried all the way to its goal"),
                (dict(task="bowl", turned_deg=38.), "The bowl was turned by 38 degrees after it was set down, 10 is allowed", "turned on the table", 12.3, "the bowl was not carried all the way to its goal"),
                (dict(off=31.), "The hand let go of the mug 31 mm from its goal, 25 mm is allowed", "let go off its goal", 12., "the mug was not carried all the way to its goal"),
                (dict(task="palmbrush", tool=59.6), "The hand pressed the brush down with 60 N, 30 N is allowed", "pressed too hard", 12.4, "it went wrong while letting go or after it")):
            take, z = self.moved(**more)
            r = take["record"]
            self.assertEqual([(x["text"], x["short"], x["t"], x["counts"]) for x in z], [(text, few, t, True)])
            self.assertEqual((words.reason(r, z), words.short(r, z)), (f"{text}. {right}", few))
            self.assertEqual(words.cause(r).split(", ", 1)[1], cause, more)
            self.assertEqual(proof.clip(take, self.ref), [], more)
            self.assertRegex(words.although([type("T", (dict,), dict(moments=z))(take)]), "robot (pushed the object|dragged the object|turned the object on the table|let go too far from the goal|pressed too hard) is a failure")
            with patch.object(words, "moved", lambda r: []):                    # the words of before: the program broke
                self.assertIn("tile: program broke", proof.clip(take, self.ref))
            with patch.object(words, "moved", lambda r: [(t, text.replace(text.split(" mm")[0].split()[-1], "99"), few)]) if " mm" in text else contextlib.nullcontext():
                self.assertEqual(bool(proof.clip(take, self.ref)), " mm" in text)
        # what the rules allow is not worth a word, nor is anything when the scorer did not know all of it
        for more in (dict(pushed_mm=9.9, scrapes=3, slid_mm=50., turned_deg=10., dragged_mm=25.), dict(off=25.)):
            take, z = self.moved(**more)
            self.assertEqual((z, take["record"]["delivered_with_touch"], proof.clip(take, self.ref)), ([], True, []))
        blind = self.take(made(hits=[], way=dict(way.NOTHING, pushed_mm=35.), press=None, end_mm=5., acquired_ms=120.))
        self.assertEqual((words.moments(blind), proof.clip(blind, self.ref)), ([], []))
        # pushed, and it still ended off its goal
        take, z = self.moved(events=[("place", 16.)], pushed_mm=35.)
        take["record"]["metrics"]["end_mm"] = 60.
        self.assertEqual((words.reason(take["record"], z), proof.clip(take, self.ref)), ("The mug was pushed 35 mm after it was set down, 10 mm is allowed. The mug ended 60 mm from its goal, 25 mm is allowed.", []))

    def test_an_object_that_was_moved_before_the_grip(self):
        """Clip 5 said "lost its grip" and "it went wrong before the hand closed", and not that the hand had pushed the cup 25 mm aside."""
        r = made(events=[("disturb", 5.), ("place", 12.), ("slip", 12.)], interference=None)
        r["metrics"].update(prior_mm=24.96, end_mm=177., acquired_ms=120., carry_fraction=1., clear_s=1., overlap_ms=0.)
        r["cause"] = "reaching"
        take = self.take(r)
        z = words.moments(take)[0]
        self.assertEqual((z["t"], z["text"], z["short"], z["bad"], z["counts"], z["at"]), (r["metrics"]["observed"]["windows"]["grip"], "The mug was moved 25 mm before the fingers closed", "moved it too early", True, False, ["article"]))
        self.assertIn("The mug was moved 25 mm before the fingers closed. ", words.reason(r, words.moments(take)))
        self.assertEqual(proof.clip(take, self.ref), [])
        run = proof.Run(r)
        for wrong in ("The mug was moved 24 mm before the fingers closed", "The cup was moved 25 mm before the fingers closed"):
            self.assertFalse(proof.judge(run, "", wrong))
        self.assertFalse(proof.judge(run, "", z["text"], z["t"] - .1))
        often = dict(self.ref, count=[124, 150], often=[14, 26])                    # the clip of the most common failure says how common it is
        self.assertEqual(words.often(often), " This is the most common cause of the failures left, 14 of 26.")
        self.assertEqual((proof.clip(take, often), words.often(self.ref)), ([], ""))
        for wrong in ([14, 25], [27, 26], [0, 26]):
            self.assertIn("how common", " ".join(proof.clip(take, dict(often, often=wrong))))
        fine = proof.Run(dict(r, events=["place", "slip"]))
        self.assertFalse(proof.judge(fine, "", z["text"]) or proof.few(fine, "moved it too early"))
        with patch.object(words, "moments", lambda t: []):                          # and it may not be left out
            self.assertIn("tells that it was moved before the grip", " ".join(map(str, proof.clip(take, self.ref))))
        self.assertFalse([x for x in words.moments(self.take(dict(r, delivered_with_touch=True))) if "before the fingers" in x["text"]])

    def test_the_card_names_the_old_rule_for_hits(self):
        """A record without a list of hits, or a count that goes by such records. Else nothing is said."""
        case = ("abeltcase", "upper_unit", 4.58325, 1.5, 260.62)
        before, (alone, _), (fine, _) = self.take(made(end_mm=5., acquired_ms=120.)), self.struck(case), self.struck()
        pushed, passes = self.moved(pushed_mm=35.)[0], ". In the count this run is delivered"
        both = self.struck(case, way=dict(way.NOTHING, pushed_mm=35., push=PUSH), press=press.NOTHING)[0]
        for take, rule, said in ((before, 0, words.OLD[0]), (before, None, words.OLD[0]), (fine, None, ""), (fine, 0, words.OLD[0]), (alone, None, ""), (alone, 0, words.OLD[0] + passes), (alone, 1, words.OLD[1]), (fine, 1, words.OLD[1]),
                                 (pushed, None, ""), (pushed, 0, words.OLD[0] + passes), (pushed, 1, words.OLD[1] + passes), (both, 1, words.OLD[1]), (both, 0, words.OLD[0] + passes)):
            ref = dict(self.ref, rule=rule)
            self.assertEqual((words.ruled(take["record"], ref), proof.clip(take, ref)), (said, []))
            card = draw.last_card(type("T", (dict,), dict(moments=words.moments(take)))(take), ref)
            self.assertEqual("Old scoring rule" in " ".join(row[0] for row in card), bool(said))
            draw.card(Image.new("RGB", (clip.W, clip.H)), card, take["record"]["delivered_with_touch"])
        with patch.object(words, "ruled", lambda *_: ""):
            self.assertEqual(proof.clip(before, self.ref), ["rule: "])

    ADDED = [["+Think", 0.], ["Stand by", 1.2], ["Reach", 2.], ["+Look", 2.5], ["Enter", 3.], ["+feel", 3.5], ["+Back off", 4.5], ["Grip", 5.], ["Lift", 6.7], ["Release", 12.], ["Settle", 14.]]

    def test_the_steps_that_package_3_adds_have_words(self):
        def run(phases, parts, options, attempts=1, task="mug"):
            r = made(phases=phases, end_mm=5., acquired_ms=120., task=task, attempts=attempts, controller={k: dict(on=True) for k in parts})
            r["options"] = options
            return self.take(r)
        take = run(self.ADDED, ("think", "look", "feel"), dict(feel=dict(beside=.015), look=True, planner=dict(roomy=True)))
        said = [text for _, text in words.steps(take)]
        self.assertEqual([said[k] for k in (0, 3, 5, 6, 7)], ["stand still and think longer", "look again from close by", "feel for the table", "lift the hand off the table", "close the fingers"])
        self.assertEqual(proof.clip(take, self.ref), [])
        self.assertIn("feeling hand 15 mm clear of a dish", words.source(take))
        take["record"]["options"]["feel"] = dict(beside=.015, other=2)
        self.assertIn("feel with beside 0.015 and other 2", words.source(take))
        take["record"]["options"]["feel"] = dict(beside=.015)
        dish = [["Reach", 0.], ["+Probe", 1.], ["+feel", 2.], ["+Back off", 3.], ["+Probe", 3.5], ["Enter", 4.], ["Grip", 5.], ["Release", 12.]]
        take = run(dish, ("feel", "centre"), dict(feel=True, centre=True), task="bowl")
        self.assertEqual([text for _, text in words.steps(take)][1:7], ["bring a hand over to feel for the table", "feel for the table", "lift the hand off the table", "take the hand back", "bring the fingers to it", "close the fingers and centre the hands"])
        self.assertEqual(proof.clip(take, self.ref), [])
        edge = [["+Think", 0.], ["Park", 1.], ["+Edge", 2.], ["+feel edge", 3.], ["+Edge", 4.], ["+feel edge", 4.5], ["+Edge", 5.], ["Reach", 6.], ["Enter", 7.], ["+feel", 8.], ["+Back off", 9.], ["Grip", 9.5], ["Release", 14.]]
        take = run(edge, ("think", "edge", "feel", "guard"), dict(feel=dict(net=True), guard=dict(watch=True), planner=dict(ample=True, edge=True)), task="rack")
        self.assertEqual([text for _, text in words.steps(take)][2:5], ["take the hand to and from the edge of the surface", "feel for the edge of the surface", "take the hand to and from the edge of the surface"])
        self.assertEqual(proof.clip(take, self.ref), [])
        self.assertIn(" + notes when something pushes back", words.controller(take["record"]))
        self.assertNotIn("stops when", words.controller(take["record"]))
        take = run([["Reach", 1.], ["Enter", 2.], ["+Halt", 3.]], ("gentle", "guard"), dict(gentle=True, guard=True, planner=dict(land=1.8)))
        self.assertEqual(words.steps(take)[2], (3., "stop: something is in the way"))
        self.assertIn(" + pauses before letting go + sets things down softly + stops when something pushes back", words.controller(take["record"]))
        self.assertEqual([x for x in proof.clip(take, self.ref) if x.startswith(("step", "controller"))], [])
        again = [["Enter", 3.], ["Grip", 5.], ["+Back off", 6.], ["+Enter", 7.], ["+Probe", 8.], ["+feel", 8.5], ["+Back off", 9.], ["Grip", 10.], ["Lift", 11.], ["Release", 12.]]
        take = run(again, ("feel", "retry"), dict(retry=True), attempts=2)
        self.assertEqual([text for _, text in words.steps(take)], ["bring the fingers to it", "close the fingers", "the grip failed: let go and move back", "second attempt: bring the fingers to it", "bring a hand over to feel for the table", "feel for the table",
                                                                "lift the hand off the table", "second attempt: close the fingers", "lift", "open the fingers"])
        self.assertEqual(proof.clip(take, self.ref), [])
        for wrong in ("feel for the table", "bring the fingers to it", "second attempt: close the fingers and centre the hands"):           # the checker does not take any word
            with patch.object(words, "steps", lambda take: [(t, wrong) for _, t in take["about"]["phases"]]):
                self.assertTrue(any(x.startswith("step") for x in proof.clip(take, self.ref)), wrong)

    # The programs of five tasks, as the records of base03 list them
    PLAIN = dict(cup="Stand by, Approach, Reach, Advance, Park, Enter, Grip, Lift, Transfer, Place, Release, Withdraw, Settle",
                 bowl="Stand by, Approach, Park, Reach, Enter, Grip, Lift, Transfer, Lower, Tare, Place, Land, Release, Clear, Withdraw, Settle",
                 scrubber="Stand by, Approach, Park, Reach, Enter, Grip, Lift, Show, Lower, Tare, Press, Wipe, Place, Release, Withdraw, Settle",
                 handoff="Stand by, Approach, Park, Reach, Enter, Grip, Lift, Present, Ready, Receive, Share, Yield, Separate, Transfer, Place, Release, Withdraw, Settle",
                 drawer="Stand by, Approach, Park, Reach, Enter, Grip, Pull, Release, Withdraw, Settle")

    def test_captions_that_are_one_step_off_are_found(self):
        """Each caption is held against the name and the time of its own phase in the record, also in a run without added steps."""
        right = words.steps
        off = {"the caption of the step before": lambda s: [(t, s[max(k - 1, 0)][1]) for k, (t, _) in enumerate(s)], "of the step after": lambda s: [(t, s[min(k + 1, len(s) - 1)][1]) for k, (t, _) in enumerate(s)],
               "the time of the step before": lambda s: [(s[max(k - 1, 0)][0], x) for k, (_, x) in enumerate(s)], "the time of the step after": lambda s: [(s[min(k + 1, len(s) - 1)][0], x) for k, (_, x) in enumerate(s)],
               "two changed places": lambda s: [*s[:3], (s[3][0], s[4][1]), (s[4][0], s[3][1]), *s[5:]], "one left out": lambda s: s[:4] + s[5:]}
        for task, names in self.PLAIN.items():
            for parts in ((), ("centre",)):
                r = made(phases=[[name, 1.5 * k] for k, name in enumerate(names.split(", "))], end_mm=5., acquired_ms=120., open_result=150., task=task, controller={k: dict(on=True) for k in parts})
                r["options"] = {k: True for k in parts}
                take = self.take(r)
                self.assertEqual(proof.clip(take, self.ref), [], task)
                for what, change in off.items():
                    with self.subTest(task=task, what=what), patch.object(words, "steps", lambda take: change(right(take))):
                        self.assertGreater(len([x for x in proof.clip(take, self.ref) if x.startswith("step: ")]), 0)
        for name in (*words.PHASES, "Some new step"):                               # both lists know the same phases
            self.assertEqual(proof.means(name), words.phase(name))

    def test_a_touch_that_is_allowed_is_not_red_in_a_run_that_failed(self):
        r = made([("place", 16.)], felt=4.2, end_mm=60., acquired_ms=120.)
        r["metrics"]["observed"]["touches"] = [dict(start=4.8, end=5., hand="a", peak_N=4.2, deliberate=True, geom="alpad")]
        take = self.take(r, [(4.8, "alpad", "surface")])
        self.assertEqual(([(z["text"], z["bad"]) for z in words.moments(take)], proof.clip(take, self.ref)), ([("The left hand feels for the table: 4.2 N, 10 N is allowed", False)], []))
        # Request 4 of p3b-both, known, firstbuild: delivered, and the clip said "The left fingers touched the table" about the feeling itself
        r = made(felt=6.2, end_mm=5., acquired_ms=120.)
        r["metrics"]["observed"]["touches"] = [dict(start=4.8, end=4.85, hand="a", peak_N=6.2, deliberate=True, geom="arnose")]
        feels, looks = "The left hand feels for the table: 6.2 N, 10 N is allowed", [(4.8 + .005 * k, g, "surface") for k in range(10) for g in ("alpad", "arpad")]
        take = self.take(r, looks)
        self.assertEqual(([z["text"] for z in words.moments(take)], proof.clip(take, self.ref)), ([feels], []))
        take = self.take(r, looks + [(9., "aupper", "side_return")])                # what is not the feeling is still told
        self.assertEqual(([z["text"] for z in words.moments(take)], proof.clip(take, self.ref)), ([feels, "The left upper arm touched the side panel"], []))
        judged = proof.Run(r, dict(contacts=proof.spans([(4.8, "alpad", "surface", 0., 0., 1.)]), about=take["about"]))
        self.assertIs(proof.judge(judged, "", "The left fingers touched the table", 4.8), False)               # however short

    def test_the_longest_list_of_steps_fits(self):
        most = dict(centre=True, feel=dict(beside=.015), look=True, retry=True, guard=True, planner=dict(roomy=True, wide=True, cabinet=True, rears=True, mug="either", tops=True, board=True, ample=True, edge=True, land=1.8),
                    gentle=True)
        for who, options in (("known", dict(centre=True, feel=dict(beside=.015), look=True, retry=True, planner=dict(roomy=True, wide=True))), ("camera", dict(candidate.OPTIONS, planner=candidate6.PLANNER["camera"])),
                             *(("camera", dict(z.OPTIONS, planner=z.PLANNER["camera"])) for z in (candidate7, candidate8)), ("camera", most)):
            r = made(end_mm=5.)
            r.update(options=options, controller=who, condition=conditions.CONDITIONS["firstbuild-high"].record())
            picture, d = clip.canvas()
            draw.side(d, r, None)
            draw.header(d, "15 household tasks at once, unfamiliar rooms", f"{words.controller(r, True)}, {words.errors(r['condition'], True)}, all steps together", "2x real time", "40.0 s")
            self.assertLess(draw.told_who(d, 20, 782, r, draw.HALF[0] - 40), 782 + 100)
            told = draw.who(d, r, 26, draw.WIDE[0] - 8, 4 + ("reread" in options["planner"]))                               # five lines for the third candidate, as in draw.side
            if "sight" not in options:
                self.assertEqual(told, words.controller(r, who == "camera"))
            else:                                                                   # the fourth one needs more words for what it sees. They stay, and the names that five lines don't hold are counted
                names, more = told.partition(" + ")[2].rsplit(" and ", 1)
                self.assertTrue(told.startswith(f"camera: {words.sees(r)} + "), told)
                self.assertEqual(names.split(", "), [*words.switches(options)][:len(names.split(", "))])
                self.assertEqual(len(names.split(", ")) + int(more.split()[0]), len(words.switches(options)))
            self.assertEqual(proof.clip(self.take(r), self.ref), [])
        self.assertEqual(words.controller(r, True), "camera: works from several camera pictures + feel, look, centre, retry, roomy, wide, cabinet, rears, tops, board, mug, ample, edge, land, gentle, guard")
        r["options"] = dict(candidate8.OPTIONS, planner=candidate8.PLANNER["camera"])                                  # what two lines don't hold is counted, and what stands behind it stays
        full = f"{words.controller(r, True)}, errors of a first build"
        self.assertEqual(draw.few_names(d, full, 4000), full)
        some = draw.few_names(d, full, 1400)
        self.assertRegex(some, r"^camera: plans from one camera picture and later takes more of its own hands \(not at shelves\) \+ feel, centre, .* and \d+ more, errors of a first build$")
        self.assertEqual(some.count(", ") - 1 + int(re.search(r" and (\d+) more", some)[1]) + 1, len(words.switches(r["options"])))

    def test_what_a_switch_takes_for_true_stands_on_every_card(self):
        """Only with tops, and with edge for the controller that sees, in plain words, under one run, under each half of a pair and under a grid. The checker asks for it, and finds it where
        it does not belong."""
        both = dict(tops=True, board=True, mug="either", ample=True, edge=True)
        for who, planner, there in (("camera", dict(tops=True, board=True, mug="either"), ["tops"]), ("camera", dict(cabinet=True, rears=True), []), ("camera", dict(tops="strip"), []), ("camera", dict(mug="direct"), []),
                                    ("camera", None, []), ("camera", dict(both, force=True, stroke=True), ["tops", "edge", "force", "stroke"]), ("known", dict(stroke=True), ["stroke"]), ("camera", dict(force=False), []), ("camera", both, ["tops", "edge"]), ("camera", dict(ample=True, edge=True), ["edge"]), ("camera", dict(ample=True, edge=False), []), ("known", dict(ample=True, edge=True), [])):
            r = made(end_mm=5., acquired_ms=120.)
            r["options"], r["controller"] = dict(centre=True, **({"planner": planner} if planner else {})), who
            take, want = self.take(r), [words.ASSUMED[k] for k in there]
            self.assertEqual((words.assumed(r), proof.clip(take, self.ref)), (want, []), (who, planner))
            rows = draw.last_card(type("T", (dict,), dict(moments=[]))(take), self.ref)
            self.assertEqual([row[0] for row in rows if row[0][:-1] in words.ASSUMED.values()], [x + "." for x in want])
            draw.full_card(Image.new("RGB", (clip.W, clip.H)), rows, True)
            for wrong in ([], [words.ASSUMED["tops"]], [words.ASSUMED["edge"]], [*words.ASSUMED.values()]):
                with patch.object(words, "assumed", lambda r: wrong):
                    self.assertEqual(len([x for x in proof.clip(take, self.ref) if x.startswith("assumed: ")]), int(wrong != want))
            said = words.controller(r)
            for name in ("tops", "board", "mug", "edge"):
                self.assertEqual(words.STEPS[name] in said, bool(planner) and planner.get(name) not in (None, False, "direct"), (planner, name))
        for name, some in dict(tops=("level", "Thin things"), edge=("table", "draining board", "simulated kitchens", "moved wrong"), force=("Nothing breaks in this simulation", "a thin cup is untested"), stroke=("For a wipe", "160 mm if it can", "asks for 120 mm")).items():
            for x in some:
                self.assertIn(x, words.ASSUMED[name])
            for width, size in ((860, 28), (clip.W - 48, 28)):             # half of a pair, and a grid
                _, d = clip.canvas()
                self.assertLessEqual(len(clip.lines(d, words.ASSUMED[name] + ".", size, width, False, 3)[0]), 3 if width == 860 else 1)

    def test_what_a_step_did_to_some_objects_is_not_said_of_the_others(self):
        """Every card of the second candidate said "so it grips hard" and "plans a wipe of 160 mm", also of a spoon, which it held with 5 N as before (dev150 request 4). The proof had the same words and
        called them right. Now they name the objects, and the proof asks the record what the step did."""
        old = dict(force="The robot sees no weight and no friction, so it grips hard", stroke="The robot plans a wipe of 160 mm because the test asks for 120 mm")
        steps = dict(force="grips harder in case the object is heavy or slippery")
        done = {}
        for task in words.TASKS:
            m = dict(end_mm=5., acquired_ms=120., open_result=200., heading_deg=2., stroke_mm=150., peak_scrub_N=9., force=force.tighten(SimpleNamespace(effort=5., notes={}), dict(item=task)))
            done[task] = "now" in m["force"]
            for on in (True, False) if task in controllers.WIPES else (None,):                      # False: the longer wipe found no plan, and the usual one was taken
                r = made(task=task, **m, **({} if on is None else dict(stroke=dict(on=on, m=controllers.STROKE, think_s=1.))))
                r.update(controller="camera", options=dict(candidate.OPTIONS, planner=candidate6.PLANNER["camera"]))
                take = self.take(r)
                wrong = lambda: [x.split(":")[0] for x in proof.clip(take, self.ref) if x.startswith(("assumed", "controller"))]
                self.assertEqual(wrong(), [], (task, on))
                for k, hits in dict(force=not done[task], stroke=not on).items():
                    with patch.dict(words.ASSUMED, {k: old[k]}), patch.dict(proof.TAKEN, {k: old[k]}):       # the same wrong sentence in both copies
                        self.assertEqual(wrong(), ["assumed"] * hits, (task, on, k))
                with patch.dict(words.STEPS, steps), patch.dict(proof.SWITCHES, steps):
                    self.assertEqual(wrong(), ["controller"] * (not done[task]), task)
        self.assertEqual(({k for k, v in done.items() if v}, m["force"]["on"]), ({"cup", "mug", "shelf", "sink", "rack", "bowl", "plate", "bin"}, False))
        r = made(task="spoon", end_mm=5., acquired_ms=120., force=dict(on=False, why="its squeeze comes neither from weight nor from friction", was=5.))        # as the record of that spoon has it
        r.update(controller="camera", options=dict(candidate.OPTIONS, planner=candidate6.PLANNER["camera"]))
        self.assertEqual(proof.clip(self.take(r), self.ref), [])
        for less in ("so it grips cups and mugs hard", "so it grips cups, mugs, jars, dishes, bins and spoons hard"):
            self.assertEqual([bool(proof.denied(proof.Run(dict(r, request=dict(r["request"], task=t), metrics=dict(r["metrics"], force=f))), [less])) for t, f in (("bin", dict(now=16.)), ("spoon", dict(why="")))], ["spoons" not in less, "spoons" in less])

    def test_the_third_candidate_says_only_what_it_does(self):
        """The sentences of round 7 were written for twelve steps, and five stayed. "Dishes are held with up to 22 N" stood on every card, but these are held with 11: the setting near is out."""
        for task in words.TASKS:
            r = made(task=task, end_mm=5., acquired_ms=120., open_result=200., heading_deg=2., stroke_mm=150., peak_scrub_N=9., force=force.tighten(SimpleNamespace(effort=12. if task == "handoff" else 5., notes={}), dict(item=task), box=20.),
                     **(dict(stroke=dict(on=True, m=controllers.STROKE, think_s=1.)) if task in controllers.WIPES else {}))
            r.update(controller="camera", options=dict(candidate7.OPTIONS, planner=candidate7.PLANNER["camera"]))
            self.assertEqual(proof.clip(self.take(r), self.ref), [], task)
        card = " ".join(words.assumed(r))
        for x in ("Boxes are held with 20 N", "a spoon at the end of its handle with 15", "brushes like the simulated one", "nothing hangs under a shelf", "a thin cup is untested"):
            self.assertIn(x, card)
        for x in ("dishes are held with 22 N", "side walls", "the lifts"):
            self.assertNotIn(x, card)
        for name, does in dict(dry="holds a brush higher", loft="tries more grips on a sponge", deeper="reaches in again if a cup slips out", reread="reads its picture twice", handle="holds a spoon by its end").items():
            self.assertIn(does, words.controller(r), name)
        self.assertEqual(words.settings(r), "feel with beside 0.015 and net True, centre with a hand that gives way, wide with near True and stem True, guard with watch True, force with 20 N on boxes")

    def test_the_fourth_candidate_says_where_its_steps_hold(self):
        """It feels for edges at shelves alone, looks at its hands everywhere else, and is slower with bins alone. A card that left this out would say of a cup that the robot felt where the table ends."""
        for task in words.TASKS:
            r = made(task=task, end_mm=5., acquired_ms=120., open_result=200., heading_deg=2., stroke_mm=150., peak_scrub_N=9., force=force.tighten(SimpleNamespace(effort=12. if task == "handoff" else 5., notes={}), dict(item=task), box=20.),
                     **(dict(stroke=dict(on=True, m=controllers.STROKE, think_s=1.)) if task in controllers.WIPES else {}))
            r.update(controller="camera", options=dict(candidate8.OPTIONS, planner=candidate8.PLANNER["camera"]))
            self.assertEqual(proof.clip(self.take(r), self.ref), [], task)
        said, card = words.controller(r), " ".join(words.assumed(r))
        for x in ("looks at its own hands before it grips (not at shelves)", "feels where the table ends (only at shelves)", "moves slower near the table (only with bins)"):
            self.assertIn(x, said)
        for x in ("Assumed, not at shelves: the hands look as drawn and do not shine. A moved camera is then corrected in full, a turned one in part", "Assumed at shelves: the table and the draining board end"):
            self.assertIn(x, card)
        for x in ("farther in is free", "dishes are held with 22 N", "side walls"):                                     # near and nearer are out
            self.assertNotIn(x, card)
        small = words.settings(r)
        self.assertIn("gentle with bins: loosely held bins and slow letting go and following bins down and a firm grip before the lift and slow first edges and an eye for the middle of a bin, ", small)
        self.assertIn("up to 1.2 s slower with bin", small)
        for x in ("tasks", "skip", "more", "sight", "edge with"):
            self.assertNotIn(x, small)
        for place in ("sight", "edge"):                                     # words without the objects, or with others, are found by the proof
            for text in (words.STEPS[place], words.STEPS[place] + " (only with cups)"):
                with patch.object(words, "plain", lambda k, v, real=words.plain: text if k == place else real(k, v)):
                    self.assertEqual([x.split(":")[0] for x in proof.clip(self.take(r), self.ref) if x.startswith("controller")], ["controller"], (place, text))
        with patch.object(words, "assumed", lambda r: [words.ASSUMED[k] for k in ("tops", "edge", "force", "reread", "stroke", "dry", "handle", "sight")]):
            self.assertEqual([x.split(":")[0] for x in proof.clip(self.take(r), self.ref)], ["assumed"])
        self.assertEqual({*words.AT}, {*words.TASKS})
        self.assertEqual({*proof.WHERE}, {*words.TASKS})
        for name in ("once01", "once02", "once03", "dev150"):               # its steps were found on all four
            z = dict(r, request=dict(r["request"], set=name), options=dict(sight=True))
            self.assertEqual(words.developed(z, dict(count=[1, 30])), words.DEVELOPED)

    def test_a_look_at_the_own_hands_has_a_caption(self):
        r = made(end_mm=5., acquired_ms=120., controller=dict(sight=dict(on=True, looks=[])))
        r.update(controller="camera", options=dict(sight=True))
        take = self.take(r)
        take["about"]["phases"] = [("Approach", 0.), ("+Sight", 3.), ("Reach", 4.), ("Grip", 6.)]
        self.assertEqual([x for _, x in words.steps(take)][1], "look at its own hands")                    # a run that stopped itself stores no looks, and nobody knows what it believed
        z = proof.Run(r, dict(contacts=[], about=take["about"]))
        names = [x for x, _ in take["about"]["phases"]]
        self.assertTrue(proof.step(z, names, 1, "look at its own hands"))
        for wrong in ("look at its own hands and correct them", "look at its own hands and change nothing", "look again from close by"):
            self.assertFalse(proof.step(z, names, 1, wrong), wrong)
        r["metrics"]["controller"] = {}                                     # a robot that has no such step
        self.assertFalse(proof.step(proof.Run(r, dict(contacts=[], about=take["about"])), names, 1, "look at its own hands"))

    def test_the_caption_says_whether_a_look_at_the_own_hands_changed_anything(self):
        """At 124 of 705 stops of r8-sight the robot believed neither hand, and the caption said that it corrected them. Two stops of one name are two, and one hand that is believed is enough."""
        look = lambda at, hand, used: dict(at=at, hand=hand, used=used)
        r = made(end_mm=5., acquired_ms=120., controller=dict(sight=dict(on=True, looks=[dict(at="Reach", why="no frame"), look("Reach", "a", False), look("Reach", "b", True), look("Reach", "a", False), look("Reach", "b", False),
                                                                                         look("Enter", "a", True)])))
        r.update(controller="camera", options=dict(sight=True))
        take, right = self.take(r), ["look at its own hands and correct them", "look at its own hands and change nothing", "look at its own hands and correct them"]
        self.assertEqual(words.believed(r), [True, False, True])                    # the stop without a frame and the first look at hand a stand at one name: nothing was seen before
        r["metrics"]["controller"]["sight"]["looks"][:1] = []
        take["about"]["phases"] = r["metrics"]["observed"]["phases"] = [["Approach", 0.], ["+Sight", 1.], ["Reach", 2.], ["+Sight", 3.], ["Reach", 4.], ["+Sight", 5.], ["Enter", 6.], ["Grip", 7.]]
        self.assertEqual([x for _, x in words.steps(take) if x.startswith("look")], right)
        self.assertEqual(proof.clip(take, self.ref), [])
        for turned in (right[::-1], [right[0]] * 3, ["look at its own hands"] * 3):
            told = iter(turned)
            with patch.object(words, "steps", lambda take, real=words.steps: [(t, next(told) if x.startswith("look") else x) for t, x in real(take)]):
                self.assertEqual(len(proof.clip(take, self.ref)), sum(a != b for a, b in zip(turned, right)), turned)

    def test_a_robot_that_takes_more_pictures_is_not_said_to_work_from_one(self):
        """Candidate 8 looks at its own hands with the camera on its head: every clip of it would have said "works from one camera picture"."""
        hands, eight = "plans from one camera picture and later takes more of its own hands", dict(candidate8.OPTIONS, planner=candidate8.PLANNER["camera"])
        for options, said in ((eight, hands + " (not at shelves)"), (dict(sight=True), hands), (dict(sight=dict(tasks=["cup"])), hands + " (only with cups)"), (dict(candidate7.OPTIONS, planner=candidate7.PLANNER["camera"]), "works from one camera picture"),
                              ({}, "works from one camera picture"), (dict(planner=dict(nearer=True)), "works from one camera picture or two"), (dict(sight=True, planner=dict(nearer=True)), hands.replace("picture", "picture or two")),
                              (dict(look=True, sight=True), "works from several camera pictures"), (dict(planner=dict(second=True)), "works from several camera pictures")):
            r = made(end_mm=5., acquired_ms=120.)
            r.update(options=options, controller="camera", condition=conditions.CONDITIONS["firstbuild"].record())
            r["metrics"]["frames"] = dict(planned=1 + ("nearer" in (options.get("planner") or {})), exposed=[3., 5.] * ("sight" in options), given=2 * ("sight" in options), charged_s=2.)
            for text in (words.controller(r), words.controller(r, True), draw.heading(r, ""), draw.heading(r, "all steps")):
                self.assertTrue(text.startswith(f"camera: {said}") and text[len(f"camera: {said}"):][:3] in ("", " + ", ", " + text[len(f"camera: {said}") + 2:][:1]), text)
            self.assertEqual(proof.clip(self.take(r), self.ref), [], said)
            for wrong in {"works from one camera picture", hands, "works from several camera pictures"} - {said}:
                with patch.object(words, "sees", lambda r, many=False: wrong):
                    self.assertEqual({x.split(": ")[0] for x in proof.clip(self.take(r), self.ref)}, {"controller"}, (said, wrong))
        r = made(end_mm=5., acquired_ms=120.)                                       # and frames in a record that no switch explains are asked about, not talked away
        r.update(options={}, controller="camera")
        r["metrics"]["frames"] = dict(planned=1, exposed=[3.], given=1, charged_s=2.)
        self.assertEqual({x.split(": ")[0] for x in proof.clip(self.take(r), self.ref)}, {"controller"})
        r.update(options=dict(sight=True), controller="known")                      # told where everything is, and it has a camera all the same
        del r["metrics"]["frames"]
        self.assertFalse(words.blind(r))
        self.assertEqual((words.controller(r), proof.clip(self.take(r), self.ref)), ("known: told where everything is + looks at its own hands before it grips", []))

    def test_every_switch_of_every_candidate_has_words(self):
        """The steps of the second candidate were newer than the words: a film of it would have stopped with a KeyError. Whoever writes the next candidate, or a new switch, is told here."""
        inside = dict(feel={"beside", "net"}, guard={"watch"}, wide={"near"}, pace={"bin", "bowl", "plate", "bowl level", "mug"})
        bare = lambda x: re.sub("^Assumed[^:]*:", "Assumed:", x)            # without the objects for which alone it is assumed
        for k, a in words.DETAILS:
            inside[k] = inside.get(k, set()) | {a}                       # how a switch does its work, not what it does: named in the small print as they are
        files = sorted(x.stem for x in (ROOT / "plant").glob("candidate*.py"))
        self.assertLessEqual({"candidate", "candidate6", "candidate7", "candidate8"}, {*files})
        for name in files:
            z = importlib.import_module(f"plant.{name}")
            asked = [(who, planner) for k in ("PLANNER", "TRIED", "BEFORE") for who, planner in getattr(z, k, {}).items()]
            self.assertTrue({who for who, _ in asked} & {*words.CONTROLLERS}, f"plant/{name}.py keeps its switches in another place: this test has to know it")
            for who, planner in asked:
                r = made(end_mm=5., acquired_ms=120.)
                r.update(controller=who, options=dict(getattr(z, "OPTIONS", candidate.OPTIONS), planner=planner))
                on = words.switches(r["options"])
                self.assertEqual({*on} - {*words.STEPS}, set(), f"plant/{name}.py, {who}: film/words.py has no words for these, and film/proof.py needs them too")
                for k, v in on.items():
                    if isinstance(v, dict):
                        numbers = {*v} - {"tasks", "skip", "more"} | {a for x in v.get("more", {}).values() for a in x}
                        self.assertLessEqual(numbers, inside.get(k, set()) | {b for a, b in words.INSIDE if a == k}, f"plant/{name}.py: is a setting of {k} a step of its own?")
                self.assertEqual({*map(bare, words.assumed(r))}, {bare(words.ASSUMED[k]) for k, x in controllers.ASSUMES.items() if x in controllers.assumes(r["options"], who)})
                self.assertEqual(proof.clip(self.take(r), self.ref), [], (name, who))
        # whatever the code knows today, asked for by a candidate or not. fast only makes the planner quicker
        planner = {*re.findall(r'options\.pop\("(\w+)"', inspect.getsource(controllers._plan))} - {"fast"}
        planner |= {k for f in (controllers.known, controllers.camera) for k, x in inspect.signature(f).parameters.items() if x.default is not x.empty}
        planner |= {*controllers.LAST}
        self.assertLessEqual({"roomy", "land", "unfold", "stroke", "force", "walls", "mug", "reread"}, planner)     # so it is found where it stands
        options = {k for k, x in inspect.signature(control.make).parameters.items() if x.default is not x.empty}
        for table in (words.STEPS, proof.SWITCHES):
            self.assertEqual((planner | options | {b for _, b in words.INSIDE}) ^ {*table}, set())
        self.assertEqual(({*controllers.ASSUMES}, {*controllers.ASSUMES}), ({*words.ASSUMED}, {*proof.TAKEN}))

    def test_the_second_form_of_sight_has_its_own_sentence(self):
        """plant/trial9.py. Whoever films the new arm says what it takes for true, and nobody else does."""
        for name in ("r8", "second"):
            a, r = trial9.ARMS[name], made(end_mm=5., acquired_ms=120.)
            r.update(controller="camera", options=dict(a["options"], planner=a["planner"]))
            self.assertEqual((words.ASSUMED["fitted"] in words.assumed(r), "sight with the play of its joints reckoned in" in words.settings(r)), (name == "second",) * 2)
            self.assertEqual(proof.clip(self.take(r), self.ref), [], name)

    def test_a_run_that_feels_names_its_perfect_sensor_and_the_weight_of_the_wrist(self):
        """The lead's order of 27 December, 01:30 UTC: beside every result that depends on the steps with a force sensor. The first films of them did not."""
        want = "Each hand has a force sensor, here a perfect one. As designed, the tilting part of the wrist is several times as heavy as simulated"
        old = "Each hand has a force sensor, here a perfect one. The tilting part of the wrist weighs {} g as drawn, {} g here"
        plan = pick.shots()
        for options, there in ((dict(feel=True), True), (dict(gentle=True), True), (dict(guard=dict(watch=True)), True), (dict(planner=dict(edge=True)), True), (dict(land=True), True), (dict(planner=dict(edge=False, tops=True)), False), (dict(centre=True), False), ({}, False)):
            r = made(end_mm=5., acquired_ms=120.)
            r["options"] = options
            take, says = self.take(r), want if there else ""
            self.assertEqual((words.sensor(r), proof.clip(take, self.ref)), (says, []), options)
            texts = lambda ref: [row[0] for row in draw.last_card(type("T", (dict,), dict(moments=[]))(take), ref)]
            self.assertEqual(want + "." in texts(self.ref), there)
            self.assertNotIn(want + ".", texts(dict(self.ref, verified=True)))                      # the card of the checked claim says it in its own words
            for wrong in ("", want, want.replace("several times", "ten times"), old.format(*map(round, claim.wrist())), want.replace("perfect", "good")):
                with patch.object(words, "sensor", lambda r: wrong):
                    self.assertEqual(len([x for x in proof.clip(take, self.ref) if x.startswith("sensor: ")]), int(wrong != says))
            run = dict(who="feel", index=4, final="f", count=[1, 2], label=plan["who"]["feel"].get("label", ""), aside="", often=None, options=options, controller="known", condition="firstbuild")
            with patch.object(pick, "answer", lambda *a: [[run]]), patch.object(pick, "common", lambda c: None), patch.object(pick, "aside", lambda *a: ""), patch.object(pick, "apart", lambda *a: {}):
                note = dict(clip="3-feeling", runs=[run])
                self.assertEqual(check.chosen(note, plan), [f"its card does not say: {want}"] if there else [])
                self.assertEqual(check.chosen(dict(note, sensor=says), plan), [])
                if there:                                                                           # a film from before 28 December gives grams: true as long as they are today's
                    self.assertEqual(check.chosen(dict(note, sensor=old.format(*map(round, claim.wrist()))), plan), [])
                    self.assertRegex(" ".join(check.chosen(dict(note, sensor=old.format(433, 92)), plan)), r"^its card gives the wrist 433 g as drawn and 92 g in the simulation, today it is \d+ g and 92 g\. ")
                    with patch.object(claim, "wrist", lambda: (433, 92)):
                        self.assertEqual(check.chosen(dict(note, sensor=old.format(433, 92)), plan), [])
        r = made(end_mm=5., acquired_ms=120.)                                                       # a robot whose wrist weighs something, or whose sensor errs: the sentence would be false
        for wrist in (dict(mass="drawn"), dict(mass="light", plan=True, cell="honest"), dict(cell="honest")):
            r["options"] = dict(feel=True, wrist=wrist)
            with self.assertRaisesRegex(SystemExit, "none for this one"):
                words.sensor(r)
        r["options"] = dict(feel=True, wrist=bodies.DESIGNS["drawn"]["wrist"])
        with patch.object(words, "sensor", lambda r: want):
            self.assertIn(f"sensor: {want}", proof.clip(self.take(r), self.ref))
        _, d = clip.canvas()
        self.assertEqual(len(clip.lines(d, want + ".", 28, clip.W - 48, False, 3)[0]), 1)           # one line under a grid

    def test_the_robot_as_drawn_owes_the_viewer_more_than_the_simpler_one(self):
        """The four clips 8-new-*: hands, wrist and sensor of bodies.DESIGNS, what the simulation of them leaves out, and two counts beside the errors that they belong to."""
        who = pick.shots()["who"]["new"]
        r = made(end_mm=5., acquired_ms=120.)
        r.update(options=who["options"], controller="camera", body=who["body"], hand=who["hand"], condition=conditions.CONDITIONS["firstbuild"].record())
        ref = dict(count=[45, 60], also=dict(condition="none", count=[51, 60]), often=None, rule=1, label=who["label"],
                   rooms=dict(count=[[28, 30], [17, 30]], also=[[30, 30], [21, 30]], beyond=dict(count=[21, 30], rooms=[[14, 16], [7, 14]])))
        self.assertEqual((words.designed(r), words.robot(r)[2:], proof.clip(self.take(r), ref)), (True, (words.WRIST,), []))
        texts = [row[0] for row in draw.last_card(type("T", (dict,), dict(moments=[]))(self.take(r)), ref)]
        self.assertTrue(any("45 of 60 requests with these errors (scene shifted by 10 mm" in x and ", 28 of 30 in familiar rooms and 17 of 30 in unfamiliar ones, and 51 of 60 with no errors injected, 30 of 30 in familiar rooms and 21 of 30 in unfamiliar ones" in x
                            and "simpler robot only" in x for x in texts), texts)
        self.assertIn("The same list holds 30 requests from outside that set: 21 of them were delivered with these errors, 14 of 16 in familiar rooms and 7 of 14 in unfamiliar ones.", texts)
        for k, wrong in (("count", [[29, 30], [17, 30]]), ("also", [[30, 30], [21, 31]]), ("count", [[14, 30], [31, 30]]), ("beyond", dict(count=[21, 30], rooms=[[15, 16], [7, 14]]))):
            self.assertTrue(any(x.startswith("count by rooms: ") for x in proof.clip(self.take(r), dict(ref, rooms=dict(ref["rooms"], **{k: wrong})))), (k, wrong))
        for wrong in ("", ", 28 of 30 in familiar rooms and 17 of 30 in familiar ones", ", 17 of 30 in familiar rooms and 28 of 30 in unfamiliar ones"):
            with patch.object(words, "apart", lambda rooms, short=False: wrong):
                self.assertTrue(any(x.startswith("count by rooms: ") for x in proof.clip(self.take(r), ref)), wrong)
        about = draw.about(r)
        self.assertEqual([x for x in about if x + "." in texts], [])                                 # what the second card says is not said twice
        self.assertTrue({words.left_out(r), words.sensor(r), words.unbuilt(r), words.BOXED, words.ASSUMED["force"]} <= {*about})
        self.assertEqual(draw.page(Image.new("RGB", (clip.W, clip.H)), draw.ROBOT, about).size, (clip.W, clip.H))                 # and it fits
        self.assertEqual({k: v for k, v in draw.owes([r], [ref]).items() if k in ("left_out", "unbuilt")}, dict(left_out=words.left_out(r), unbuilt=words.unbuilt(r)))
        for name, wrongs in dict(left_out=("", words.left_out(r).replace("moving cables, ", ""), words.left_out(r).replace("20", "58")), sensor=("", words.SENSED.replace("errs", "is perfect")), unbuilt=("", words.UNBUILT),
                                 drawn=(look.SAID,), robot=(words.robot(r)[:2],)).items():
            for wrong in wrongs:
                with patch.object(words, name, lambda r: wrong):
                    self.assertTrue(proof.clip(self.take(r), ref), (name, wrong))
        for wrong in (dict(ref, count=[46, 60]), dict(ref, also=dict(condition="none", count=[50, 60])), dict(ref, also=dict(condition="mid", count=[51, 60])), dict(ref, label="newest checked controller")):
            says = words.told(ref, r["condition"])
            with patch.object(words, "told", lambda *a: says if "simpler" in wrong["label"] else says.replace(who["label"], wrong["label"])):
                self.assertTrue(any(x.startswith("count: ") for x in proof.clip(self.take(r), wrong)), wrong)
        with patch.object(bodies, "LEFT_OUT", bodies.LEFT_OUT[:-1]):                                 # another list needs other words, and the proof asks by itself
            self.assertFalse(proof.lacks(words.LEFT and "This simulation leaves out what makes a real robot worse: " + ", ".join(x for _, x in words.LEFT)))
            with self.assertRaisesRegex(SystemExit, "names other things"):
                words.left_out(r)
        plain = dict(r, options={k: x for k, x in r["options"].items() if k != "wrist"}, hand="broad")
        self.assertEqual((words.designed(plain), words.left_out(plain), len(words.robot(plain)), draw.about(r) == draw.about(dict(r))), (False, "", 2, True))
        note = dict(clip="8-new-mug", runs=[dict(who="new", index=1, final="f", count=[45, 60], label=who["label"], aside="", also=ref["also"], often=None, options=r["options"], controller="camera", condition="firstbuild", hand="cad_pair")])
        for also, wrong in ((ref["also"], 0), (dict(condition="none", count=[50, 60]), 1)):
            run = dict(note["runs"][0], also=also)
            with patch.object(pick, "answer", lambda *a: [[run]]), patch.object(pick, "common", lambda c: None), patch.object(pick, "aside", lambda *a: ""):
                self.assertEqual(len([x for x in check.chosen(note, pick.shots()) if "second count" in x]), wrong)

    def test_the_picture_shows_the_size_of_the_drawn_wrist_and_not_the_boxes_that_only_weigh(self):
        """The simulated robot of a refused run is built again, with the wrist of its record: every box of robot/package.py has a name in plain words, and four of them are nothing that anybody could see."""
        from robot import package
        who, still = pick.shots()["who"]["new"], {}
        for wrist in (None, who["options"]["wrist"]):
            m, *_ = again.still(dict(set="dev150", index=1, controller="camera", conditions=["firstbuild"], body=who["body"], hand=who["hand"], **({"wrist": wrist} if wrist else {})), mj)
            still[bool(wrist)] = m, {m.geom(n).name for n in range(m.ngeom)}
        m, names = still[True]
        size, weight = {t + n for t in "ab" for n in ("case", "tail", *(x[1] for x in package.UNITS["drawn"].more))}, {"aunit", "bunit", "aextra", "bextra"}
        self.assertEqual((names - still[False][1], still[False][1] - names), (size | weight, set()))
        self.assertEqual({words.part(n) for n in size | weight}, {words.part("ayoke"), words.part("byoke")})
        self.assertEqual({proof.limb(n)[1] for n in size | weight}, {"wrist"})
        self.assertTrue(all(m.geom(n).rgba[3] == 1. for n in size | weight))
        look.unseen(m)
        self.assertEqual({m.geom(n).name for n in range(m.ngeom) if m.geom(n).name in names and m.geom(n).rgba[3] == 0. and m.geom_matid[n] < 0} & (size | weight), weight)
        before = still[False][0].geom_rgba.copy()
        look.unseen(still[False][0])
        np.testing.assert_array_equal(still[False][0].geom_rgba, before)                             # the simpler robot has no such boxes

    def test_the_robot_as_drawn_is_filmed_one_run_at_a_time(self):
        """A grid or a pair has no card for what its simulation leaves out."""
        source = inspect.getsource(draw.main)
        self.assertIn('if kind != "single" and any(words.designed(z["record"]) for z in takes)', source)

    def test_every_frame_of_one_run_says_which_body_and_hands(self):
        """The newest robot at work: its hands stand on every frame, and its end card says what is drawn and that nobody has counted it."""
        import bodies
        self.assertEqual(({*words.HANDS}, words.HANDS), ({*bodies.HANDS}, proof.FITTED))
        fake = type("Fake", (dict,), dict(end=3., step=lambda self, t: "carry", marked=(), moments=[], first=None))
        eye = lambda take, cam, w, h, *a: SimpleNamespace(picture=lambda *a: Image.new("RGB", (w, h)), camera=lambda t: None, cam=None, now=lambda t: None, close=lambda: None, size=(w, h))
        cam, shown, pill, put = SimpleNamespace(azimuth=0, elevation=0, distance=1.), [], draw.pill, clip.put
        who = not_scored_yet()["who"]["new"]
        ref = dict(count=[0, 0], uncounted=True, unscored=True, label=who["label"])
        for hand in words.HANDS:
            r = made(task="mug", end_mm=2.)
            r.update(options=who["options"], controller="known", condition=conditions.CONDITIONS["firstbuild"].record(), hand=hand)
            take, frames = fake(self.take(r)), []
            with patch.object(draw.view, "choose", lambda *a, **k: (cam, 1., 1)), patch.object(draw, "Eye", eye), patch.object(draw, "roll", lambda out, clock, frame, ending, *a, **k: (frame(3., False), ending(frame(3., False)))), \
                    patch.object(draw, "pill", lambda d, x, y, text, *a, **k: shown.append(text) or pill(d, x, y, text, *a, **k)), patch.object(draw, "put", lambda d, x, y, text, *a, **k: shown.append(text) or put(d, x, y, text, *a, **k)):
                shown.clear()
                draw.single(take, ref, "x.mp4")
            self.assertTrue({"SIMULATED", "Body outboard155", words.HANDS[hand]} <= {*shown}, shown)
            self.assertTrue(any("newest controller, not verified, not scored yet" in x and "known controller" in x for x in shown), shown)
            self.assertIn("Not scored yet: no list has scored this body with these hands and this controller.", shown)
            self.assertEqual(any(x.startswith(look.SAID) for x in shown), hand in look.HANDS)
            self.assertEqual("These hands are not built. The time that they need to close is calculated and was never measured." in shown, hand in look.HANDS)
            self.assertEqual(proof.clip(self.take(r), ref), [])
            with patch.dict(words.HANDS, {hand: "real ones"}):
                self.assertRegex(" ".join(proof.clip(self.take(r), ref)), "robot: ")
        self.assertRegex(" ".join(proof.clip(self.take(r), dict(ref, count=[3, 4]))), "count: ")             # a count beside "not scored yet" is refused

    def test_a_printed_hand_is_called_unbuilt_and_its_speed_calculated(self):
        """The films of the newest design said how the hands are drawn and not that nobody has built them, or that nobody has measured how fast they close."""
        take, r = self.take(made(end_mm=2.)), made(end_mm=2.)
        r["hand"] = "cad_pair"
        new = self.take(r)
        self.assertEqual((words.unbuilt(take["record"]), words.unbuilt(r), proof.built()), ("", words.UNBUILT, []))
        for z, wrong in ((new, ""), (new, words.UNBUILT.replace("calculated", "measured")), (take, words.UNBUILT)):       # left out, worded wrongly, said of the hand of the simulated robot
            self.assertEqual(proof.clip(z, self.ref), [])
            with patch.object(words, "unbuilt", lambda r: wrong):
                self.assertEqual([x.split(": ")[0] for x in proof.clip(z, self.ref)], ["built"])
        with patch.object(proof, "built", lambda: ["somebody measured it"]):                               # then the sentence is false, and the films that say it are too
            self.assertEqual(([x.split(": ")[0] for x in proof.clip(new, self.ref)], proof.clip(take, self.ref)), (["built"], []))
        with tempfile.TemporaryDirectory() as d, patch.object(proof, "ROOT", Path(d)):
            (Path(d) / "hardware" / "hand").mkdir(parents=True)
            for code, status, n in (("Never measured on a part", "No hand on a robot.", 0), ("Measured on 3 parts", "No whole hand", 1), ("Never measured on a part", "The first hand is on the robot", 1)):
                (Path(d) / "hardware" / "hand" / "mjcf.py").write_text(code), (Path(d) / "STATUS.md").write_text(status)
                self.assertEqual(len(proof.built()), n, status)

    def test_a_count_of_the_development_set_is_called_that(self):
        """2-grid-familiar, 2-grid-unfamiliar and 5-still-failing gave 124 of 150 without a word that the added steps were developed on these requests."""
        r = made(end_mm=2.)
        r["options"], r["request"] = dict(feel=True), dict(r["request"], set=sets.DEV)
        take, base = self.take(r), self.take(dict(r, options={}))
        ref = dict(self.ref, count=[124, 150])
        text = lambda take, ref: " ".join(row[0] for row in draw.last_card(type("T", (dict,), dict(moments=[]))(take), ref))
        once = lambda name="once01", **planner: self.take(dict(r, options=dict(feel=True, planner=planner), request=dict(r["request"], set=name)))
        for z, q, there in ((once(unfold=True), ref, True), (once(wide=dict(near=True, stem=True)), ref, True), (once(wide=dict(near=True), ample=True), ref, False),       # once01 was new to the steps of round 4, and round 6 was built on it
                            (once("once02", unfold=True), ref, False), (once("once02", dry=True), ref, True), (once("once03", reread=True, handle=True), ref, True), (once("once03", force=True), ref, False),       # and round 7 on the other two
                            (take, ref, True), (base, ref, False), (take, dict(ref, count=[0, 0], uncounted=True), False), (take, dict(ref, verified=True), False), (self.take(dict(r, request=dict(r["request"], set="once01"))), ref, False)):
            self.assertEqual((words.DEVELOPED in text(z, q), draw.owes([z["record"]], [q]).get("developed")), (there, words.DEVELOPED if there else None))
            self.assertEqual(proof.clip(z, q), [])
            with patch.object(words, "developed", lambda r, ref: "" if there else words.DEVELOPED):
                self.assertEqual([x.split(": ")[0] for x in proof.clip(z, q)], ["developed"])

    def test_a_robot_that_was_told_everything_is_not_taken_for_one_that_sees(self):
        """The clips 8-new-* gave the names of nine switches in the column beside the picture and nowhere that this robot has no camera."""
        new, small = not_scored_yet()["who"]["new"]["options"], dict(feel=True)
        for who, options, hand, no in (("known", {}, "broad", True), ("known", small, "broad", True), ("known", new, "cad_pair", True), ("known", dict(new, look=True), "broad", False), ("known", dict(eye=True), "eyed", False),
                                       ("camera", {}, "broad", False), ("camera", new, "cad_pair", False)):
            r = made(end_mm=5., acquired_ms=120.)
            r.update(options=options, controller=who, hand=hand, condition=conditions.CONDITIONS["firstbuild"].record())
            told, take = f"{who}: {words.CONTROLLERS[who]}" + ", no camera" * no, self.take(r)
            for text in (words.controller(r), words.controller(r, True), draw.who(clip.canvas()[1], r, 26, draw.WIDE[0] - 8, 4), draw.heading(r, ""), draw.heading(r, "all steps")):
                self.assertTrue(text.startswith(told) and ("no camera" in text) == no, text)
            card = [row[0] for row in draw.last_card(type("T", (dict,), dict(moments=[]))(take), self.ref)]
            self.assertEqual("The robot was told where everything stands, and it used no camera." in card, no)
            self.assertEqual(proof.clip(take, self.ref), [])
            with patch.object(words, "blind", lambda r: not no):                    # the checker finds it when it is left out, and when it is said of a robot with a camera
                self.assertEqual({x.split(": ")[0] for x in proof.clip(take, self.ref)}, {"given", "controller"})

    def test_a_run_that_nobody_scored_is_not_called_scored(self):
        """Its card said "Not scored yet" and "the same state as the scored run"."""
        take = type("T", (dict,), dict(moments=[]))(self.take(made(end_mm=5., acquired_ms=120.)))
        for ref, word, other in ((dict(count=[0, 0], uncounted=True, unscored=True, label="newest controller"), "recorded", "scored run"), (dict(self.ref), "scored", "recorded run")):
            text = " ".join(row[0] for row in draw.last_card(take, ref))
            self.assertIn(f"ends in the same state as the {word} run.", text)
            self.assertNotIn(other, text)
            self.assertEqual("Not scored yet" in text, word == "recorded")
        self.assertEqual([draw.ran(x) for x in ([self.ref], [self.ref, dict(unscored=True)])], ["scored", "recorded"])

    def test_the_wrist_is_called_several_times_as_heavy_only_while_it_is(self):
        """14 of 27 films gave 433 g and were out of date when the wrist was drawn anew. The words follow from hardware/hand/manifest.json, and nobody has to draw a film again for some grams more or less."""
        from hardware.hand import cell
        hand, status = ROOT / "hardware" / "hand", (ROOT / "STATUS.md").read_text()
        manifest = json.loads((hand / "manifest.json").read_text())
        self.assertEqual(claim.wrist(), (manifest["wrist"]["pitching"]["g"], cell.SIMULATED))
        self.assertEqual((proof.heavy(), claim.heavier() in claim.sentences(claim.read(CLAIM))[-4], claim.heavier()), ([], True, proof.HEAVY))
        with tempfile.TemporaryDirectory() as d, patch.object(proof, "ROOT", Path(d)):
            here = Path(d) / "hardware" / "hand"
            here.mkdir(parents=True)
            shutil.copy(hand / "cell.py", here)

            def told(g, text):
                """The wrist weighs g and STATUS.md says this. -> (does film/claim.py refuse the words?, how many complaints has film/proof.py?)"""
                (here / "manifest.json").write_text(json.dumps(dict(wrist=dict(pitching=dict(g=g)))))
                (Path(d) / "STATUS.md").write_text(text)
                with patch.object(cell, "built", lambda: dict(pitching=dict(g=g))):
                    return "film/claim.py needs other words" in "".join(check.why_not(claim.heavier)), len(proof.heavy())
            for g in (276., 276.4, 331.7, 433.2, 600., 919.6, 919.99):
                self.assertEqual(told(g, status), (False, 0), g)                                    # whatever STATUS.md gives in grams, as long as it says the same
            for g in (92., 200., 275.6, 275.99, 920., 1500.):                                        # no rounding on one side alone: 275.6 g was right for the cards and wrong for the check
                self.assertEqual(told(g, status), (True, 1), g)
            for wrist in ({}, dict(pitching={}), dict(pitching=None), dict(pitching=dict(g=None)), dict(pitching=dict(g="332"))):       # the files of the hand don't say it: that is no fault of a film's note
                (here / "manifest.json").write_text(json.dumps(dict(wrist=wrist)))
                with patch.object(cell, "built", lambda: wrist):
                    why = check.why_not(claim.heavier) + check.why_not(check.sensed, dict(runs=[dict(options=dict(feel=True))]))
                    self.assertEqual((len(why), len(proof.heavy())), (2, 1), wrist)
                    for x in (*why, *proof.heavy()):
                        self.assertIn("hardware/hand/manifest.json gives no weight for the part of the wrist that tilts", x)
            with patch.object(cell, "built", lambda: dict(pitching=dict(g=0.))):
                self.assertIn("gives no weight", "".join(check.why_not(claim.heavier)))
            for text, n in (("it weighs 433 g where the simulated robot has 92 g", 0), ("it weighs 200 g where the simulated robot has 92 g", 1), ("it weighs 950 g where the simulated robot has 92 g, several times as heavy as simulated", 1),
                            ("The wrist is several times as heavy as in the simulation", 0), ("Nothing about it", 1), ("it weighs 433 g where\nthe simulated robot has 92 g", 0), ("The wrist is several times\n  as heavy as in the simulation", 0),
                            ("It is not several times as heavy as the simulated one", 1), ("It isn't several times as heavy as the simulated one", 1), ("It is no longer several times as heavy as the simulated one", 1)):
                self.assertEqual(told(331.7, text), (False, n), text)

    def test_the_checked_claim_is_counted_twice_and_never_typed_in(self):
        """117, 223 and 235 of 300 come from the result file, and the proof counts the runs of the list once more. So do the same counts by rooms: the claim takes the rooms from its list, the proof from the records."""
        path, v = CLAIM, claim.read(CLAIM)
        texts = claim.sentences(v)
        self.assertEqual(v["rooms"], dict(original=[[85, 150], [32, 150]], earlier=[[141, 150], [82, 150]], newest=[[145, 150], [90, 150]]))
        self.assertIn("newest checked controller: 235 of 300, 145 of 150 in familiar rooms and 90 of 150 in unfamiliar ones", texts)
        self.assertEqual((proof.verified(v, texts), v["sets"], v["of"], v["original"] < v["earlier"] < v["newest"]), ([], ["once02", "once03"], 300, True))
        for k, x in enumerate(texts):
            self.assertTrue(proof.verified(v, texts[:k] + texts[k + 1:]), x)                       # none may be left out
            for spot in (n for n, c in enumerate(x) if c.isdigit()):
                self.assertTrue(proof.verified(v, [*texts[:k], x[:spot] + str((int(x[spot]) + 1) % 10) + x[spot + 1:], *texts[k + 1:]]), x)
        for side in claim.SIDES:
            self.assertTrue(proof.verified(dict(v, **{side: v[side] + 1}), claim.sentences(dict(v, **{side: v[side] + 1}))), side)
        self.assertIn(words.ASSUMED["force"], texts)                                                  # 22 N on a cup, and nothing can break: beside every count of this controller
        with self.assertRaisesRegex(SystemExit, "no claim for known"):
            claim.read(path, "known")
        z = json.loads((ROOT / path).read_text())
        with patch.object(proof, "heavy", lambda: ["the wrist is lighter now"]):
            self.assertEqual(proof.verified(v, texts), ["the wrist is lighter now"])
        self.assertFalse([x for x in texts if re.search(r"\d g ", x)])                                # the grams change with every drawing
        with patch.object(proof, "robots", lambda batch: {("outboard155", "broad"), ("outboard155", "cad_pair")}):
            self.assertIn("not all runs of the claim have the older hand", " ".join(proof.verified(v, texts)))
        with patch.object(claim, "hands", lambda batch: ("broad", "cad_pair")), self.assertRaisesRegex(SystemExit, "older hand than the one to be printed, and they have broad, cad_pair"):
            claim.read(path)
        for seen, new in ((("cad_pair",), "cad_pair"), ((), "cad_pair"), (("broad",), "broad")):       # printed hands at work, no run at all, or the older hand is the newest design again
            with patch.object(pick, "shots", lambda: dict(who=dict(new=dict(hand=new)))), self.assertRaisesRegex(SystemExit, "needs other words"):
                claim.older(*seen)
        with tempfile.TemporaryDirectory() as d, patch.object(claim, "ROOT", Path(d)):
            shutil.copy(ROOT / "STATUS.md", d)
            listed = Path(d) / "x.csv"
            shutil.copy((ROOT / path).with_suffix(".csv"), listed)
            put = lambda **k: (Path(d) / "x.json").write_text(json.dumps(dict(z, **k)))
            put()
            self.assertEqual(dict(claim.read("x.json"), file=path), v)
            rows = listed.read_text()                                                                 # a run that changes its room, and STATUS.md with other numbers in its brackets
            moved = re.sub(r"(?m)^(candidate,camera,once02,\d+,\w+),(same|item)(,firstbuild,1,)", r"\1,room\3", rows, count=1)
            self.assertNotEqual(moved, rows)
            listed.write_text(moved)
            with self.assertRaisesRegex(SystemExit, "counts by rooms do not fit together"):
                claim.read("x.json")
            listed.write_text(rows)
            text = (Path(d) / "STATUS.md").read_text()
            self.assertIn("235 (145 + 90)", text)
            (Path(d) / "STATUS.md").write_text(text.replace("235 (145 + 90)", "235 (144 + 91)"))
            with self.assertRaisesRegex(SystemExit, "counts by rooms do not fit together"):
                claim.read("x.json")
            shutil.copy(ROOT / "STATUS.md", d)
            put(stands=[])
            with self.assertRaisesRegex(SystemExit, "no claim that stands for a first build"):
                claim.read("x.json")
            put(stands=[1, 3])                                                                        # the bar of the controller before it would be no part of the claim
            with self.assertRaisesRegex(SystemExit, "no claim that stands for a first build"):
                claim.read("x.json")
            put(comparisons=[dict(x, b=x["b"] + 1) for x in z["comparisons"]])
            with self.assertRaisesRegex(SystemExit, "STATUS.md does not call"):
                claim.read("x.json")
            put()
            status, now = Path(d) / "STATUS.md", (ROOT / "STATUS.md").read_text().splitlines(keepends=True)
            rows = [n for n, x in enumerate(now) if x.startswith("|")]
            first = next(k for k, n in enumerate(rows) if k + 1 == len(rows) or rows[k + 1] != n + 1) + 1               # rows of the first table
            for left, there in (([x for n, x in enumerate(now) if n not in rows[first:]], True), ([x for n, x in enumerate(now) if n not in rows[:first]], False)):
                status.write_text("".join(left))                                                      # the claim before this one may go out of STATUS.md, and it can't stand in for this one
                with contextlib.nullcontext() if there else self.assertRaisesRegex(SystemExit, "STATUS.md does not call"):
                    self.assertEqual({k: claim.read("x.json")[k] for k in claim.SIDES}, {k: v[k] for k in claim.SIDES})
            shutil.copy(ROOT / "STATUS.md", d)
            status.write_text(status.read_text().replace("**Verified gain, in simulation only:**", "Not verified:"))
            with self.assertRaisesRegex(SystemExit, "STATUS.md does not call"):
                claim.read("x.json")

    def test_every_count_is_told_apart_by_rooms(self):
        """45 of 60 stood on the cards of 8-new-* without a word that 28 of 30 are familiar rooms and 17 of 30 unfamiliar ones."""
        rs = {i: dict(made([] if ok else [("place", 16.)], task="cup" if i % 3 else "spoon"), delivered_with_touch=ok) for i, ok in enumerate((True, True, False, True, False, True))}
        for i, r in rs.items():
            r["request"] = dict(r["request"], index=i, familiar=i < 4)
        self.assertEqual([pick.by_rooms(rs, n, task) for n, task in ((6, None), (3, None), (6, "spoon"))], [[[3, 4], [1, 2]], [[2, 3], [0, 0]], [[2, 2], [0, 0]]])
        self.assertEqual([words.apart(x) for x in (None, [[3, 4], [1, 2]], [[2, 2], [0, 0]], [[0, 0], [1, 2]])], ["", ", 3 of 4 in familiar rooms and 1 of 2 in unfamiliar ones", ", all in familiar rooms", ", all in unfamiliar rooms"])
        source = inspect.getsource(draw.main)
        self.assertIn("pick.apart(a.clip, pick.shots())", source)
        if not all((store.HOME / "results" / f"{b}.jsonl").is_file() for b in ("p3l-drawn-r6", "p3j-r6", "base04")):
            self.skipTest("the queue on this machine has no results of the lists that the clips count")
        plan = pick.shots()
        self.assertEqual(pick.apart("8-new-handoff", plan), dict(new=dict(count=[[28, 30], [17, 30]], also=[[30, 30], [21, 30]], beyond=dict(count=[21, 30], rooms=[[14, 16], [7, 14]]))))
        self.assertEqual(pick.apart("9-before-after", plan), dict(original=dict(count=[[8, 15], [3, 15]]), newest=dict(count=[[15, 15], [11, 15]])))

    def test_a_film_with_the_checked_claim_goes_stale_with_it(self):
        note = dict(clip="9-before-after", runs=[dict(controller="camera")], verified=claim.read(CLAIM))
        path = pick.shots()["clips"]["9-before-after"]["verified"]
        self.assertEqual(note["verified"], claim.read(path))
        source = (ROOT / "film" / "check.py").read_text()
        self.assertIn("proof.verified(checked, claim.sentences(checked))", source)

    def test_a_card_that_leaves_out_a_limit_of_the_checked_claim_is_found(self):
        """The first films of single failures gave 125 of 150 in bold, without a word that the programs were developed on these requests, and without the sensor and the allowed touch."""
        v = claim.read(CLAIM)
        for name in ("9-still-failing", "9-newest-familiar"):
            plan = pick.shots()
            run = dict(who="newest", controller="camera", index=3, condition="firstbuild", final="f", count=[1, 2], label=pick.shots()["who"]["newest"]["label"], aside="", often=None, rooms=pick.apart(name, plan)["newest"])
            self.assertEqual(run["rooms"], dict(count=[[75, 75], [54, 75]] if name == "9-still-failing" else [[15, 15], [11, 15]]))
            says = pairs.says([("x", 1, "")], v, [f"y. {words.TUNED}. z."])
            note = dict(clip=name, runs=[run], verified=v, card_says=says)
            with patch.object(pick, "answer", lambda *a: [[run]]), patch.object(pick, "common", lambda c: None):
                self.assertEqual(check.chosen(note, plan), [])
                old = {k: x for k, x in run.items() if k != "rooms"}                                # a film from before the counts named their rooms
                self.assertRegex(" ".join(check.chosen(dict(note, runs=[old]), plan)), "^the film gives the counts by rooms {'newest': ''}, today it is ")
                for x in (*claim.sentences(v), words.TUNED):
                    self.assertEqual(check.chosen(dict(note, card_says=[y.replace(x, "") for y in says]), plan), [f"its card does not say: {x}"])
                self.assertEqual(len(check.chosen({k: x for k, x in note.items() if k != "card_says"}, plan)), len(claim.sentences(v)) + 1)     # a film from before the cards were kept

    def test_the_columns_of_the_checked_claim_stand_apart_and_its_heads_are_of_one_size(self):
        """"145 of 150" ended 4 px from the next bar, and the heads of two controllers had letters of two sizes."""
        d, v = ImageDraw.Draw(Image.new("RGB", (clip.W, clip.H))), claim.read(CLAIM)
        for side in claim.SIDES:
            self.assertGreater(pairs.PLACES[0][0], 90 + d.textlength(claim.CALLED[side], font=clip.face(34, True)) + 8)
            for (_, right), (n, of), left in zip(pairs.PLACES, ([v[side], v["of"]], *v["rooms"][side]), [x for x, _ in pairs.PLACES[1:]] + [clip.W - 60]):
                self.assertGreater(left, right + 12 + d.textlength(f"{n} of {of}", font=clip.face(36, True)) + 20)
        short, long = "one controller: 2 of these 6 delivered", "a controller with a longer name: 5 of these 6 delivered, 26 of the first 30 requests (familiar rooms 15 of 15)"
        size, most = pairs.level(d, [("11 of these 15", 64, ""), (short, 36, ""), (long, 36, "")], 1740)
        self.assertEqual((most, clip.lines(d, long, 36, 1740)[1], len(clip.lines(d, long, size, 1740)[0])), (1, 36, 1))
        self.assertLess(size, 36)
        self.assertEqual(pairs.level(d, [(f"{long}, {long}", 32, "")], 1740)[1], 2)

    def test_one_run_beside_a_checked_claim_ends_with_two_cards(self):
        """What went wrong on the first. On the second the count of the development set, never in larger letters than the checked one, and the limits."""
        fake, cam = type("Fake", (dict,), dict(end=3., step=lambda self, t: "carry", marked=())), SimpleNamespace(azimuth=0, elevation=0, distance=1.)
        eye = lambda take, cam, w, h, *a: SimpleNamespace(picture=lambda *a: Image.new("RGB", (w, h)), camera=lambda t: None, cam=None, now=lambda t: None, close=lambda: None, size=(w, h))
        r = made([("place", 16.)], task="sink", end_mm=126.4, acquired_ms=120.)
        r.update(options=pick.shots()["who"]["newest"]["options"], controller="camera", condition=conditions.CONDITIONS["firstbuild"].record())
        r["request"] = dict(r["request"], set="dev150")
        take, got, sizes, text = fake(self.take(r)), {}, {}, clip.face
        bad = dict(t=1.2, text="The left hand did not get a firm grip on the cup", at=(), bad=True, counts=True, missed="", short="did not get a firm grip", brief=False, hard=False)
        take.moments, take.first = [bad], bad
        v = claim.read(CLAIM)
        ref = dict(count=[125, 150], often=[7, 15, 25], rule=1, label="newest controller", verified=v)
        with patch.object(draw.view, "choose", lambda *a, **k: (cam, 1., 1)), patch.object(draw, "Eye", eye), patch.object(draw, "roll", lambda out, clock, frame, ending, *a, **k: got.update(frame=frame, ending=ending, **k)):
            draw.single(take, ref, "x.mp4")
            last = got["frame"](3., False)
            with patch("PIL.ImageDraw.ImageDraw.text", autospec=True, side_effect=lambda d, at, text, *a, font=None, **k: sizes.__setitem__(text, font.size)):
                got["ending"](last)
                first = " ".join(sizes)
                sizes.clear()
                got["second"](last)
        self.assertIn("FAILED", first)
        self.assertNotIn("125 of 150", first)
        said = " ".join(sizes)
        for x in (f"{words.TUNED}.", "up to 10 N", "the simulated one is perfect", "older hand than the one to be printed", "As designed, the tilting part of the wrist is several times as heavy as simulated"):
            self.assertIn(x, said)
        self.assertLess(next(n for x, n in sizes.items() if x.startswith("125 of 150")), sizes[f"{v['newest']} of {v['of']}"])
        self.assertTrue({*claim.sentences(v)} <= {*got["card_says"]} and any(words.TUNED in x for x in got["card_says"]))

    def pairs(self, n=6, newest=None):
        """Made-up runs of n requests by two versions, without a renderer. newest: the options of the second one, else those of film/shots.json. -> (takes, refs)"""
        takes, tasks = [], [*words.TASKS]
        for k in range(n):
            for side, options in enumerate(({}, newest or pick.shots()["who"]["newest"]["options"])):
                r = made([] if side else [("collision", 9.)], task=tasks[k], end_mm=4., acquired_ms=120.)
                r["request"] = dict(r["request"], index=k, familiar=k % 2 == 0, set="dev150")
                r.update(options=options, controller="camera", condition=conditions.CONDITIONS["firstbuild"].record())
                take = type("Fake", (dict,), dict(end=3., step=lambda self, t: "carry", marked=(), moments=[], first=None))(self.take(r))
                takes.append(take)
        v = claim.read(CLAIM)
        refs = [dict(count=[(11, 24)[k % 2], 30], batch=("base04", "p3j-r6")[k % 2], label=("original controller", "newest checked controller")[k % 2], verified=v, rule=1, rooms=dict(count=([[8, 15], [3, 15]], [[14, 15], [10, 15]])[k % 2])) for k in range(2 * n)]
        return takes, refs

    def test_pairs_of_runs_say_who_did_what_and_end_with_the_checked_claim(self):
        takes, refs = self.pairs()
        said, put, got = [], clip.put, {}
        cam = SimpleNamespace(azimuth=0, elevation=0, distance=1.)

        class Tile:
            def __init__(self, take, cam, size, *a):
                self.take, self.size = take, size

            def at(self, t):
                return Image.new("RGB", self.size), clip.GREEN if t >= 3. else clip.WHITE, t >= 3.
        with patch.object(view, "choose", lambda *a, **k: (cam, 1., 1)), patch.object(draw, "Tile", Tile), patch.object(draw, "roll", lambda out, clock, frame, ending, *a, **k: got.update(frame=frame, ending=ending, **k)), \
                patch("PIL.ImageDraw.ImageDraw.text", autospec=True, side_effect=lambda d, at, text, *a, **k: said.append(text)):
            pairs.film(takes, refs, "x.mp4", 2.)
            for t in (0., 3.):
                said.clear()
                last = got["frame"](t, False)
                text = " ".join(said)
                for x in ("SIMULATED", "original controller", "newest checked controller", "2x real time", "not a real robot", "errors", "familiar room", "unfamiliar room"):
                    self.assertIn(x, text, t)
                self.assertEqual((said.count("original"), said.count("newest")), (7, 7))                 # on every picture, and beside the counters
            self.assertIn("6 running", " ".join(said) if t < 3. else "6 running")
            said.clear()
            self.assertIn("Both work from one camera picture, errors of a first build", text)
            got["ending"](last)
            card = " ".join(said)
        v = refs[0]["verified"]
        for x in ("Original controller: 0 of these 6 delivered, 11 of the first 30 requests", "Newest checked controller: 6 of these 6 delivered, 24 of the first 30 requests (familiar rooms 14 of 15, unfamiliar 10 of 15)", *(f"{v[k]} of {v['of']}" for k in claim.SIDES), "familiar rooms", "unfamiliar rooms", "145 of 150", "90 of 150", "85 of 150", "32 of 150",
                  "that nobody had run before", "Simulated only", "up to 10 N", "the simulated one is perfect", "older hand than the one to be printed", "As designed, the tilting part of the wrist is several times as heavy as simulated", words.TUNED):
            self.assertIn(x, card)
        self.assertTrue({*claim.sentences(v)} <= {*got["card_says"]})
        self.assertEqual(sum(x == words.ASSUMED["force"] for y in got["card_says"] for x in [y.rstrip(".")]), 1)                    # with the claim, and not once more in small letters
        for wrong in (takes[:3], takes[2:4] + takes[1:3], [takes[0], takes[3]]):    # another request beside it, or half a pair
            with patch.object(view, "choose", lambda *a, **k: (cam, 1., 1)), patch.object(draw, "Tile", Tile), patch.object(draw, "roll", lambda *a, **k: None), self.assertRaises(SystemExit):
                pairs.film(wrong, refs[:len(wrong)], "x.mp4")

    def test_a_pair_says_of_each_side_what_it_sees(self):
        """The older version works from one picture and the newer one takes more: the line over both said "Both work from one camera picture"."""
        (seven, eight), said = (dict(z.OPTIONS, planner=z.PLANNER["camera"]) for z in (candidate7, candidate8)), []
        hands = "from one camera picture and later take{} more of {} own hands (not at shelves)"
        for older, line in ((seven, f"Left works from one camera picture, right plans {hands.format('s', 'its')}, errors of a first build"), (eight, f"Both plan {hands.format('', 'their')}, errors of a first build")):
            takes, refs = self.pairs(newest=eight)
            for take in takes[::2]:
                take["record"]["options"] = older
            tile = lambda take, cam, size, *a: SimpleNamespace(take=take, size=size, at=lambda t: (Image.new("RGB", size), clip.WHITE, False))
            with patch.object(view, "choose", lambda *a, **k: (SimpleNamespace(azimuth=0, elevation=0, distance=1.), 1., 1)), patch.object(draw, "Tile", tile), patch.object(draw, "roll", lambda out, clock, frame, *a, **k: frame(0., False)), \
                    patch.object(draw, "header", lambda d, title, second, *a, real=draw.header, **k: said.append(second) or real(d, title, second, *a, **k)):
                pairs.film(takes, refs, "x.mp4", 2.)                                # and it fits
            self.assertEqual(said[-1], f"Left: original controller. Right: newest checked controller. {line}")

    def test_every_switch_of_the_candidates_and_all_their_sentences_fit_on_every_end_card(self):
        fake = type("Fake", (dict,), dict(end=3., step=lambda self, t: "carry", marked=()))
        cam, drawn, put = SimpleNamespace(azimuth=0, elevation=0, distance=1.), [], clip.put
        eye = lambda take, cam, w, h, *a: SimpleNamespace(picture=lambda *a: Image.new("RGB", (w, h)), camera=lambda t: None, cam=None, now=lambda t: None, close=lambda: None, size=(w, h))
        bad = dict(t=1.2, text="The left hand did not get a firm grip on the cup", at=(), bad=True, counts=True, missed="", short="did not get a firm grip", brief=False, hard=False)
        round7, round8 = (dict(z.OPTIONS, planner=z.PLANNER["camera"]) for z in (candidate7, candidate8))
        old = lambda planner: dict(candidate.OPTIONS, planner=planner)
        at = lambda options, there: [words.assumed(dict(options=options, controller="camera"))[n] if options is round8 else words.ASSUMED[k] for n, k in enumerate(there)]
        said7 = "tops", "edge", "force", "reread", "stroke", "dry", "handle"         # dry speaks for deeper, loft and share too, and handle for box
        said8 = *said7, "sight"
        for who, newest, there in (("camera", old(candidate6.PLANNER["camera"]), ("tops", "edge", "force", "stroke")), ("known", old(candidate6.TRIED["known"]), ("stroke",)),
                                   ("camera", old(candidate.PLANNER["camera"]), ("tops", "edge")), ("known", old(candidate.PLANNER["known"]), ()), ("camera", round7, said7), ("camera", round8, said8)):
            takes = []
            for options in ({}, newest):
                r = made([("place", 16.)], task="sink", end_mm=126.4, acquired_ms=120.)
                r.update(options=options, controller=who, condition=conditions.CONDITIONS["firstbuild-high"].record())
                takes.append(fake(self.take(r)))
                takes[-1].moments, takes[-1].first = [bad], bad
            want = [x + "." for x in at(newest, there)]
            every = [*dict.fromkeys([x + "." for x in words.ASSUMED.values()] + want)]
            self.assertEqual(len(want), len(words.assumed(takes[-1]["record"])))
            with patch.object(draw.view, "choose", lambda *a, **k: (cam, 1., 1)), patch.object(draw, "Eye", eye), patch.object(draw, "roll", lambda out, clock, frame, ending, *a, **k: ending(frame(3., False))), \
                    patch.object(draw, "put", lambda d, x, y, text, *a, **k: drawn.append(text) or put(d, x, y, text, *a, **k)):
                draw.pair(takes, [dict(count=[57, 150], label="baseline"), dict(count=[125, 150], label="all steps of round 4, a load cell in each hand")], "x.mp4")
                self.assertEqual([x for x in dict.fromkeys(y.removeprefix("Right: ") for y in drawn) if x in every], want)      # below both halves with the half that it is about, where a column is too short
                drawn.clear()
                draw.single(takes[1], dict(count=[125, 150], often=[14, 26], rule=1, label="all steps of round 4, a load cell in each hand"), "x.mp4")
                self.assertEqual([x for x in drawn if x in every][-len(want) or len(drawn):], want)
                drawn.clear()
                draw.grid(takes[1:] * 15, [dict(count=[12, 15], whole=[125, 150], aside="as a first build", batch="p3h-r4", label="all steps of round 4, a load cell in each hand")] * 15, "x.mp4")
                self.assertEqual([x for x in drawn if x in every], want)
                self.assertIn(draw.told_added(clip.canvas()[1], takes[1]["record"]) + ".", drawn)
                drawn.clear()
        tile = lambda take, cam, size, *a: SimpleNamespace(take=take, size=size, at=lambda t: (Image.new("RGB", size), clip.GREEN, True))
        for newest, there in ((round7, said7), (round8, said8)):            # and beside a checked claim
            takes, refs = self.pairs(newest=newest)
            drawn.clear()
            with patch.object(view, "choose", lambda *a, **k: (cam, 1., 1)), patch.object(draw, "Tile", tile), patch.object(draw, "roll", lambda out, clock, frame, ending, *a, **k: ending(frame(3., False))), \
                    patch.object(pairs, "put", lambda d, x, y, text, *a, **k: drawn.append(text) or put(d, x, y, text, *a, **k)):
                pairs.film(takes, refs, "x.mp4", 2.)
            self.assertEqual({x for x in drawn if x in every}, {x + "." for x in at(newest, there)})

    def test_the_cabinet_comes_before_the_tipping_that_it_brought_about(self):
        """Request 76 of base02, camera, none: the wrist chatters along the unseen cabinet from 5.475 s on, the robot nearly tips at 5.535 s, and the scorer has its
        20 ms in one piece only at 6.21 s."""
        r = made([("tip", 5.535), ("collision", 6.21), ("acquire", 6.7), ("pair", 12.), ("lift", 12.), ("place", 16.)], interference=["ayoke", "upper_unit"], unseen=["upper_unit"],
                 pose=dict(meets=True), end_mm=100.4, tip_mm=20., first_loss=[6.7, "Lift", ""], acquired_ms=0., clear_s=0., carry_fraction=0.)
        self.assertEqual(r["cause"], "seeing")
        rows = [(t, "ayoke", "upper_unit") for t in (5.475, 5.48, 5.485, 5.495, 5.505, 5.54, 5.7, 5.95, *np.arange(6.215, 6.245, .005))]
        take, ref = self.take(r, rows), dict(count=[1, 2])
        take["touches"][0][3][:] = [1., 2., 3.]
        z = words.moments(take)
        self.assertEqual([(x["t"], x["text"]) for x in z[:2]], [(5.475, "The left wrist hit the wall cabinet, which the robot had not seen"), (5.535, "The robot came close to tipping over")])
        self.assertEqual((z[0]["at"], z[0]["missed"]), ([[1., 2., 3.]], "wall cabinet"))                  # and the ring goes where it touched first
        self.assertEqual(words.reason(r, z), "The left wrist hit the wall cabinet, which the robot had not seen. The mug ended 100 mm from its goal, 25 mm is allowed.")
        self.assertEqual(proof.clip(take, ref), [])
        late = sorted((dict(x, t=6.21) if x["missed"] else x for x in z), key=lambda x: x["t"])             # the scorer's time, as before
        with patch.object(words, "moments", lambda take: late):
            self.assertTrue(any("in the order it happened" in x for x in proof.clip(take, ref)))
        # Another limb at the same cabinet is another event, and so is the same one a second later
        for rows, want in (([(5.475, "afore", "upper_unit")], [(5.475, "The left forearm touched the wall cabinet"), (5.535, "The robot came close"), (6.21, "The left wrist hit the wall cabinet")]),
                           ([(4.9, "ayoke", "upper_unit")], [(4.9, "The left wrist touched the wall cabinet"), (5.535, "The robot came close"), (6.21, "The left wrist hit the wall cabinet")])):
            take = self.take(r, [*rows, *((t, "ayoke", "upper_unit") for t in np.arange(6.215, 6.245, .005))])
            self.assertEqual([(x["t"], x["text"][:len(y[1])]) for x, y in zip(words.moments(take), want)], want)
            self.assertEqual(proof.clip(take, ref), [])

    def test_a_knock_that_the_robot_could_have_known_is_dated_the_same_way(self):
        """And a deliberate touch just before is no part of the accident."""
        r = made([("tip", 8.3), ("collision", 8.5)], interference=["acarrier", "cup"], tip_mm=20., end_mm=4., acquired_ms=120.)
        take = self.take(r, [(8.2, "acarrier", "cup"), *((8.505 + .005 * n, "apalm", "cup") for n in range(5))])
        self.assertEqual([x["t"] for x in words.moments(take)], [8.2, 8.3])
        self.assertEqual(proof.clip(take, dict(count=[1, 2])), [])
        r = made([("collision", 8.5)], interference=["alpad", "surface"], end_mm=4.)
        r["metrics"]["observed"]["touches"] = [dict(start=8., end=8.1, hand="a", peak_N=3., deliberate=True, geom="alpad"), dict(start=8.505, end=8.6, hand="a", peak_N=8., deliberate=False, geom="alpad")]
        take = self.take(r, [*((8. + .005 * n, "alpad", "surface") for n in range(5)), *((8.505 + .005 * n, "alpad", "surface") for n in range(5))])
        self.assertEqual([(x["t"], x["bad"]) for x in words.moments(take) if "hit" in x["text"]], [(8.5, True)])

    def test_a_program_that_breaks_or_stops_early(self):
        """The cause "controller" of the scorer since 23 December."""
        r = made(end_s=9., end_mm=3., tip_mm=60.)
        self.assertEqual((r["cause"], r["metrics"]["cut_short"]), ("controller", True))
        take = self.take(r)
        z, = words.moments(take)
        self.assertEqual((z["t"], z["text"], words.short(r, [z])), (9., "The robot's program ended the run too early", "ended too early"))
        self.assertEqual(words.cause(r), "Cause: controller, its program broke or ended the run too early")
        self.assertEqual(proof.clip(take, dict(count=[1, 2])), [])
        r = made([("error", 0.)], refusal="other", broke="planner")
        self.assertEqual((r["cause"], words.short(r, []), proof.clip(self.take(r), dict(count=[1, 2]))), ("controller", "program broke", []))

    def test_a_robot_that_stopped_by_itself_is_told_as_such(self):
        """Request 3 of p3h-r4, camera, firstbuild: control/gentle.py stopped the run, and the clip said that the program had ended it too early. The switches of such a run stand in no list, only their seconds do."""
        r = made(end_s=9., end_mm=60., acquired_ms=0., stopped="internal: hand a ran into something on the way in, 16 N", extra=dict(think=14.8, gentle=.5, edge=0.))
        r["options"] = dict(gentle=True, planner=dict(roomy=True))
        r["metrics"].pop("controller", None)
        r["metrics"]["observed"]["phases"] = [["+Think", 0.], ["Approach", 1.], ["Enter", 5.], ["+Halt", 8.5]]
        take = self.take(r)
        z = next(z for z in words.moments(take) if "by itself" in z["text"])
        self.assertEqual((z["t"], z["text"], z["short"], z["counts"]), (9., "The left hand felt a push of 16 N on the way in, and the robot stopped by itself", "stopped by itself", True))
        self.assertEqual(proof.Run(r).parts, {"think", "gentle"})                    # not edge, which took no time
        self.assertTrue(proof.judge(proof.Run(r), "", z["text"], 9.))
        for wrong in (z["text"].replace("left", "right"), z["text"].replace("16", "17")):
            self.assertFalse(proof.judge(proof.Run(r), "", wrong, 9.), wrong)
        self.assertEqual([x for x in proof.clip(take, dict(count=[1, 2])) if x.startswith("step")], [])
        r["metrics"]["stopped"] = None                                              # nobody says so without the record
        self.assertFalse(proof.judge(proof.Run(r), "", z["text"], 9.))
        self.assertIn("The robot's program ended the run too early", [x["text"] for x in words.moments(take)])

    def test_a_chattering_touch_that_the_replay_sees_late_is_still_the_accident(self):
        """The same run: the scorer dates the accident 46 ms before the first look of the replay that finds the fingers on the table."""
        touch = dict(hand="a", start=8., end=9.5, peak_N=50.6, phase="Reach", geom="alnose", fault="phase", deliberate=False)
        r = made([("collision", 8.)], interference=["alpad", "surface"], end_mm=60.)
        r["metrics"]["observed"].update(touches=[touch], accident_s=8.)
        rows = [(8.045 + .005 * n, "alpad", "surface") for n in range(20)]
        take = self.take(r, rows)
        z = words.moments(take)[0]
        self.assertEqual((z["t"], z["text"], z["at"]), (8., "The left fingers hit the table with up to 51 N", ["a"]))       # the ring goes to the hand
        found = proof.Run(r, dict(contacts=[[8.045, 8.14, "alpad", "surface", [0., 0., 1.]]], about=dict(hands=["a"], article=["cup"], phases=[])))
        self.assertTrue(proof.judge(found, "", z["text"], 8.))
        self.assertFalse(proof.judge(found, "", z["text"].replace("left", "right"), 8.))
        other = proof.Run(r, dict(contacts=[[8.045, 8.14, "blpad", "surface", [0., 0., 1.]]], about=dict(hands=["a"], article=["cup"], phases=[])))
        self.assertFalse(proof.judge(other, "", z["text"], 8.))                     # the replay has to see the same fingers

    def test_the_line_over_a_grid_says_what_the_controller_is_told(self):
        """Clip 2 said "known controller + four added steps", and a stranger took it for a robot that finds the objects by itself."""
        for who, told in (("known", "known: told where everything is, no camera"), ("camera", "camera: works from one camera picture")):
            for options in ({}, dict(feel=dict(beside=.015)), dict(feel=True, centre=True, planner=dict(roomy=True, wide=True))):
                for label in ("", "baseline", "four added steps, a load cell in each hand"):
                    line = draw.heading(dict(made(), controller=who, options=options), label)
                    self.assertTrue(line.startswith(told), line)
                    self.assertTrue(label in line and words.errors(made()["condition"], True) in line, line)
                    self.assertEqual(clip.lines(clip.canvas()[1], line, 30, clip.W - 200)[1], 30, line)       # and it fits
        for c in pick.shots()["clips"].values():
            for who in (pick.shots()["who"][n] for n in c["of"] if c["kind"] == "grid"):
                self.assertTrue(who["label"])                                               # so every grid of the plan says it

    def test_the_line_under_a_grid_names_what_failed_the_runs_that_ended_right(self):
        """The line spoke of hitting something under a run that failed because a hand closed on nothing."""
        def tile(r, *moments):
            return type("T", (dict,), dict(moments=[dict(t=1., text=x, short=x, bad=True, counts=True, missed="", at=[], brief=False) for x in moments]))(record=r)
        shut, hit, off, fine = made([("collision", 9.)], end_mm=9.), made([("collision", 9.)], end_mm=9.), made([("collision", 9.), ("place", 16.)], end_mm=90.), made(end_mm=2.)
        self.assertEqual(words.although([tile(fine), tile(off, "hit the table")]), "")
        self.assertEqual(words.although([tile(shut, "fingers closed on nothing"), tile(fine)]), "A run in which the robot closed its fingers on nothing is a failure, even if the object ended right.")
        self.assertEqual(words.although([tile(shut, "fingers closed on nothing"), tile(hit, "hit the bin"), tile(hit, "nearly tipped over")]),
                         "A run in which the robot hit something, closed its fingers on nothing or nearly tipped over is a failure, even if the object ended right.")
        self.assertEqual(words.although([tile(shut, "hand not open enough")]), "A run in which the robot opened a hand too little is a failure, even if the object ended right.")
        every = ("hit the bin", "hand not open enough", "fingers closed on nothing", "pressed too hard", "nearly tipped over", "dropped it", "ended too early")
        for some in (every, every[:3], every[1:4], every[2:5], every[3:]):                      # and it fits
            clip.put(clip.canvas()[1], 24, 0, words.although([tile(hit, x) for x in some]), 28, width=clip.W - 48)

    def test_the_contact_of_the_accident_is_named_not_the_first_one(self):
        """Request 55 of base02, known: five contacts of the arm with a side panel, none 20 ms long, and 5 s later the hand hits the table."""
        r = made([("collision", 9.)], interference=["bupper", "side_return"])
        rows = [(4., "bupper", "side_return"), *((9.005 + .005 * n, "blpad", "surface") for n in range(6))]
        self.assertEqual([z["text"] for z in words.moments(self.take(r, rows))], ["The right fingers hit the table"])

    def test_the_end_card_says_distance_limit_and_cause(self):
        take = SimpleNamespace(moments=[])
        fine, bad, seen = made(end_mm=14.7), made([("place", 16.)], end_mm=25.3), made(refusal="not_seen")
        for r, want in ((fine, "The mug ended 15 mm from its goal, 25 mm is allowed"), (bad, "The mug ended 25.3 mm from its goal, 25 mm is allowed"), (bad, "Cause: releasing, it went wrong while letting go or after it."),
                        (seen, "Cause: seeing, the camera did not find the mug."), (made(task="drawer", open_result=153.2), "The drawer is open by 153 mm, at least 120 mm is wanted")):
            z = self.take(r)
            box = SimpleNamespace(moments=[], **{"__getitem__": None})
            card = draw.last_card(type("T", (dict,), dict(moments=[]))(z), dict(count=[1, 2], label="baseline"))
            self.assertIn(want, " ".join(row[0] for row in card))
            self.assertIn("(baseline)", " ".join(row[0] for row in card))
            draw.card(Image.new("RGB", (clip.W, clip.H)), card, r["delivered_with_touch"])
        for why in record.CAUSES[1:]:
            self.assertTrue(why == "seeing" or words.STAGES[why])
        off = dict(meets=False, xy_mm=131.03, dz_mm=.3, width_error_mm=-16.4, size_error_mm=[-16.4, -16.4, -7.1], angle_deg=21.8)
        self.assertEqual(words.cause(made([("place", 16.)], pose=off, end_mm=90.)), "Cause: seeing, the camera placed the mug 131 mm away from where it was")
        self.assertIn("width of the mug wrong by 16 mm", words.cause(made([("place", 16.)], pose=dict(off, xy_mm=2.), end_mm=90.)))

    def test_the_checker_knows_a_wrong_sentence(self):
        """film/proof.py must not say yes to everything: each of these is wrong in one place."""
        r = made([("collision", 8.85), ("acquire", 6.7), ("pair", 12.), ("lift", 12.), ("place", 16.)], interference=["blpad", "surface"], end_mm=200.4, task="bowl", first_loss=[6.7, "Lift", "a"],
                 acquired_ms=0., carry_fraction=0., clear_s=0.)
        r["metrics"]["observed"]["touches"] = [dict(start=8.84, end=9.3, hand="b", peak_N=6.34, deliberate=False, geom="blpad"), dict(start=8.87, end=9.3, hand="a", peak_N=9.03, deliberate=False, geom="alpad")]
        r["cause"], r["metrics"]["observed"]["windows"], r["metrics"]["first_loss"][0] = "reaching", dict(grip=9., take=9.5, share=None, release=12., stop=16.), 9.5
        z = proof.Run(r, dict(contacts=[[8.855, 9.3, "blpad", "surface", [0, 0, 0]], [8.875, 9.3, "alpad", "surface", [0, 0, 0]]], about=dict(hands=["a", "b"], article=["wall0"])))
        right = ("The right fingers hit the table with up to 6 N", "The right hand did not get a firm grip on the bowl", "The bowl ended 200 mm from its goal, 25 mm is allowed", "Cause: reaching, it went wrong before the hand closed")
        wrong = ("The right fingers hit the table with up to 9 N", "The right fingers hit the table", "The right hand hit the table with up to 6 N", "The right fingers hit the wall cabinet", "The right fingers hit the table, which the robot had not seen",
                 "The right hand lost its grip on the bowl", "The right hand did not get a firm grip on the bowl at first", "The left hand did not get a firm grip on the bowl", "The robot's program ended the run too early", "The bowl ended 199 mm from its goal, 25 mm is allowed", "The mug ended 200 mm from its goal, 25 mm is allowed",
                 "Cause: gripping, it did not get a firm grip", "No collision, no drop, and nothing was pressed too hard", "The robot did not move", "The end state is right, but that alone counts as a failure", "The robot came close to tipping over")
        self.assertEqual([bool(proof.judge(z, "", x)) for x in right], [True] * len(right))
        self.assertEqual([x for x in wrong if proof.judge(z, "", x)], [])
        self.assertIsNone(proof.judge(z, "", "The grip on the bowl was lost"))              # no rule: counts as wrong
        self.assertFalse(proof.judge(z, "", right[0], 7.))                                  # the wrong time
        take = z.take("x", "0" * 40)
        said = proof.sentences(z, take, dict(count=[1, 2]), words)
        self.assertEqual([x for x in said if not x[2]], [])
        self.assertGreater(len(said), 15)
        self.assertFalse(proof.errors_right(conditions.CONDITIONS["firstbuild"].record(), "x: scene shifted by 10 mm, 6 mm higher, joints off by 0.3 degrees, slack 0.9 degrees, grip friction at 70%"))

    def test_the_checker_has_a_rule_for_every_sentence(self):
        """Runs made up so that each way to end and each event is spoken about once. A sentence without a rule would count as wrong."""
        off = dict(meets=False, xy_mm=2., dz_mm=.3, width_error_mm=.1, size_error_mm=[0., 0., .5], angle_deg=1.)
        felt = made(felt=4.2, end_mm=3.)
        felt["metrics"]["observed"]["touches"] = [dict(start=4.8, end=5., hand="b", peak_N=4.2, deliberate=True, geom="blpad")]
        runs = [made([(e, 16.)], heading_deg=12.4, stroke_mm=119.7, peak_scrub_N=30.4, open_result=101., end_mm=25.2, acquired_ms=120., free=False, task=task) for e, task in
                (("reorient", "bowl"), ("stable", "cup"), ("release", "mug"), ("schedule", "cup"), ("solver", "cup"), ("work", "scrubber"), ("open", "drawer"), ("place", "handoff"))]
        runs += [made([("place", 16.)], pose=dict(off, **{k: v}), acquired_ms=120., end_mm=90.) for k, v in (("xy_mm", 44.), ("dz_mm", -7.), ("width_error_mm", 8.), ("size_error_mm", [0, 0, 9.]), ("angle_deg", 21.))]
        runs += [felt, made([("tip", 9.)], tip_mm=20., acquired_ms=120.), made(acquired_ms=120., drop=dict(t=9., held=True, phase="Transfer", fall_mm=14.)), made(refusal="no_path"), made(refusal="not_seen"), made(felt=12., end_mm=3., acquired_ms=120.)]
        runs[-1]["metrics"]["observed"]["touches"] = [dict(start=4.8, end=5., hand="a", peak_N=12.2, deliberate=False, geom="alpad")]
        said = set()
        for r in runs:
            r["options"], r["controller"] = dict(feel=True), "camera"
            z = proof.Run(r, dict(contacts=[], about=dict(hands=["a", "b"] if r["request"]["task"] in ("bowl", "handoff") else ["b"], article=["cup"])))
            rows = proof.sentences(z, z.take("x", "0" * 40), dict(count=[0, 0]), words)
            self.assertEqual([x for x in rows if not x[2]], [], r["events"])
            said |= {text for _, text, _ in rows}
        for text in ("The bowl ended 12 degrees off its direction, 10 is allowed", "The hand did not let go", "The sponge wiped 119.7 mm of the table with the right pressure, at least 120 mm is wanted",
                     "The sponge was pressed on the table with 30.4 N, 30 N is allowed", "camera: works from one camera picture + feels for the table",
                     "Cause: seeing, the camera judged the direction of the mug wrong by 21 degrees"):
            self.assertIn(text, said)

    def test_no_clip_with_a_sentence_that_its_record_does_not_bear_out(self):
        r = made([("acquire", 6.7), ("pair", 12.), ("lift", 12.), ("place", 16.)], first_loss=[6.7, "Lift", ""], acquired_ms=0., end_mm=200., carry_fraction=0., clear_s=0.)
        take, ref = self.take(r), dict(count=[1, 2], batch="x", controller="known", options={}, index=0, condition="none")
        self.assertEqual(proof.clip(take, ref), [])
        a = SimpleNamespace(do="draw", clip=None, run=["x/known/0/none"], name="x", speed=1., stills=None)
        with patch.object(words, "hold", lambda *_: "lost"):                        # the words of before: "lost its grip"
            self.assertTrue(any("lost its grip" in x for x in proof.clip(take, ref)))
            with patch.object(draw, "Take", lambda *_: take), patch.object(shoot, "parse", lambda x: dict(ref)), patch.object(shoot, "find", lambda r: ({}, r)), patch.object(shoot, "folder", lambda r: Path("/nowhere")), \
                    patch.object(pick, "rule", lambda *_: None), patch.object(pick, "runs", lambda *_: {}), patch.object(pick, "count", lambda *_: [1, 2]), patch.object(pick, "by_rooms", lambda *_: [[1, 1], [0, 1]]), self.assertRaisesRegex(SystemExit, "does not bear out"):
                draw.main(a)

    def test_a_take_that_was_compared_in_part_is_made_again(self):
        with tempfile.TemporaryDirectory() as d:
            r = made()
            p = dict(out=d, record=r)
            self.assertFalse(shoot.kept(p))
            for compared, there in ((dict(hashes=7, fields=9), False), (dict(hashes=7, values=160), True)):
                (Path(d) / "take.json").write_text(json.dumps(dict(record=r, compared=compared, same_final_state=True, mujoco=draw.MUJOCO, files={})))
                self.assertEqual(shoot.kept(p), there)
                if not there:
                    with self.assertRaisesRegex(SystemExit, "Make it again"):
                        draw.Take(d)
            with self.assertRaises(shoot.Differs):
                shoot.kept(dict(p, record=made([("place", 16.)])))

    def test_the_clock_stops_once_at_the_event(self):
        times = list(draw.Clock(2., 1., 1.))
        self.assertEqual(sum(still for _, still in times), round(draw.HOLD * clip.FPS))
        self.assertEqual(times[-1], (2., False))
        self.assertEqual(sum(s for _, s in draw.Clock(2., 2.)), 0)
        self.assertEqual((draw.shape(15), draw.shape(5), draw.shape(2)), ((5, 3), (3, 2), (2, 1)))

    def test_a_long_card_stays_longer(self):
        self.assertEqual([draw.reading(["word " * n]) for n in (0, 20, 39, 1000)], [draw.CARD, draw.CARD, 6., draw.LONGEST])

    def test_the_camera_looks_past_a_wall(self):
        xml = """<mujoco><worldbody><body name="base"><geom name="g" size=".01" pos="0 -3 0"/></body>%s
          <body name="cup" pos="0 0 .5"><freejoint/><geom name="cup" size=".03"/></body></worldbody></mujoco>"""
        turn, tilt = 49, -34                                    # the preferred direction for a cup
        f = view.axes(turn, tilt)[0]
        wall = "<geom name='wall' type='box' size='.3 .3 .01' pos='%g %g %g' zaxis='%g %g %g'/>" % (*(np.array([0., 0., .5]) - .3 * f), *f)
        cams = []
        for more in ("", wall):
            m = mj.MjModel.from_xml_string(xml % more)
            v = mj.MjData(m)
            mj.mj_forward(m, v)

            class Fake(dict):
                t, grip = np.array([0., 1.]), 0.

                def at(self, t):
                    return v
            take = Fake(about=dict(article=["cup"], goal=[.1, 0., .47], hands=[], furniture=False), record=dict(request=dict(task="cup")))
            take.m = m
            cam, share, _ = view.choose([take], 1.5)
            cams.append((cam.azimuth, cam.elevation))
            self.assertGreater(share, .95)
            spot = view.project([0., 0., .5], cam, 1500, 1000)
            self.assertTrue(0 < spot[0] < 1500 and 0 < spot[1] < 1000)
        self.assertEqual(cams[0], (turn, tilt))
        self.assertNotEqual(cams[1], cams[0])

    def test_the_sentence_belongs_to_the_ring_and_numbers_to_their_units(self):
        a, b, c = (dict(t=t, text=text, at=[text]) for t, text in ((6.2, "a"), (8.2, "b"), (8.5, "hidden")))
        take = SimpleNamespace(marked=[a, b, c], first=a)
        eye = SimpleNamespace(take=take, seen={}, size=(9, 9), camera=lambda t: None)
        eye.spots, eye.now = lambda z, cam: draw.Eye.spots(eye, z, cam), lambda t: draw.Eye.now(eye, t)
        with patch.object(view, "shows", lambda take, t, spots, cam, size: spots != ["hidden"]):
            self.assertEqual([(z := draw.shown([eye], take, t)) and z["text"] for t in (6.1, 6.2, 8.1, 8.2, 10.6, 10.8, 20.)], [None, "a", "a", "b", "b", "a", "a"])
        _, d = clip.canvas()
        for text in ("6.2 s: The left fingers hit the table with up to 124 N", "The spoon ended 151 mm from its goal, 25 mm is allowed, and more"):
            for width in range(300, 900, 40):
                rows, _ = clip.lines(d, text, 32, width, most=9)
                self.assertEqual(" ".join(rows), text)
                self.assertFalse([r for r in rows if r.startswith(("N", "mm", "s:"))], rows)

    def test_no_measuring_points_in_the_picture(self):
        """MuJoCo draws sites as small balls: one hung between the fingers."""
        self.assertFalse(draw.bare().sitegroup.any())
        self.assertTrue(mj.MjvOption().sitegroup.any())

    def test_a_place_that_the_picture_hides_gets_another_camera(self):
        """A contact behind a wall for the camera of the clip: the rule finds a direction that shows it, the same one each time."""
        turn, tilt = 49, -34
        f = view.axes(turn, tilt)[0]
        spot = np.array([0., 0., .5]) + .02 * f
        wall = "<geom name='wall' type='box' size='.12 .12 .005' pos='%g %g %g' zaxis='%g %g %g'/>" % (*(spot - .06 * f), *f)
        m = mj.MjModel.from_xml_string(f"""<mujoco><worldbody><body name="base"><geom name="g" size=".01" pos="0 -3 0"/></body>{wall}
          <body name="cup" pos="0 0 .5"><freejoint/><geom name="cup" size=".02"/></body></worldbody></mujoco>""")
        v = mj.MjData(m)
        mj.mj_forward(m, v)

        class Fake(dict):
            t, grip, look = np.array([0., 1.]), 0., None

            def at(self, t):
                return v
        take = Fake(about=dict(article=["cup"], goal=[.1, 0., .47], hands=[], furniture=False), record=dict(request=dict(task="cup")))
        take.m = m
        hidden = view.camera(np.array([0., 0., .5]), 1., (turn, tilt))
        size = (1290, 822)
        spots = [(spot.tolist(), "")]
        self.assertFalse(view.shows(take, 0., spots, hidden, size))
        cams = [view.other(take, 0., spots, size)[0] for _ in range(2)]
        self.assertTrue(view.shows(take, 0., spots, cams[0], size))
        self.assertEqual(*((c.azimuth, c.elevation, c.distance) for c in cams))
        # The clip changes to that camera around the event and rings the place there, with the name of the part; a camera that cannot see it draws no ring
        event = dict(t=.5, at=spots, bad=True, missed="wall cabinet")
        take.first, take.marked, take.end = event, [event], 1.
        used, rings, cut = [], [], draw.cuts(take, hidden, size)
        self.assertEqual([(a, b) for a, b, _ in cut], [(.5 - view.BEFORE, .5 + view.AFTER)])
        self.assertEqual(draw.cuts(take, cams[0], size), [])
        eye = SimpleNamespace(update_scene=lambda v, camera, scene_option: used.append(camera), render=lambda: np.zeros((size[1], size[0], 3), np.uint8), scene=None, close=lambda: None)
        with patch.object(mj, "Renderer", lambda *a, **k: eye), patch.object(draw, "ring", lambda *a: None):
            for more, camera, label in ((cut, cut[0][2], ["wall cabinet the robot had not seen"]), ((), hidden, [])):
                one = draw.Eye(take, hidden, *size, more)
                with patch.object(one, "mark", lambda picture, at, text, color: rings.append(text)):
                    one.picture(.4, one.now(.4)), one.picture(.6, one.now(.6) or event)
                self.assertEqual(([c is camera for c in used], rings), ([True, True], label))
                used.clear(), rings.clear()
            picture = Image.new("RGB", size)
            one.mark(picture, (1200, 400), "wall cabinet the robot had not seen")       # near the edge the words go to the other side
            self.assertIsNotNone(picture.crop((500, 380, 1100, 420)).getbbox())

    def test_limits_of_the_board(self):
        good = dict(temp=60, free=6000, cpu=50, foreign=[], locked=False)
        look = lambda beside=(), age=0., **z: (w := board.Watch(SimpleNamespace(read=lambda pid: dict(good, **z)), list(beside)), setattr(w, "t0", w.t0 - age), w.look())
        look()
        for bad in (dict(temp=85), dict(free=1300), dict(foreign=[1]), dict(beside=["base02"], age=6.)):
            with self.assertRaises(board.Hot):
                look(**bad)
        look(beside=["base02"], age=3.)


class Mock(unittest.TestCase):
    """Clip 6. One try with the block and one with the spoon are made here on made-up time, and a fault is written into the block's log by hand. The replays are
    real ones, each in its own process. The bridge on the wall clock and the drawing by the GPU are tried by making the clips."""
    GEARS = dict(gain=32., big_Nm=20., gear_load=.05, gear_mrad=2., dead_ticks=1.)
    C = dict(delay_ms=30., play_mrad=6., pos_mm=2., low_mm=.5, mu_scale=.85, friction_scale=.8, jaw_zero_mrad=8., zero=[-.0065, -.0007, .0002, -.001, .0004, -.0028], **GEARS)
    ZERO = 1000.                                # the bridge's clock when the log's begins

    @classmethod
    def setUpClass(cls):
        from arm import setup, trial
        cls.tmp = tempfile.TemporaryDirectory(prefix="film-")
        cls.addClassCleanup(cls.tmp.cleanup)
        d, cls.orders, cls.takes = Path(cls.tmp.name), {}, {}
        for name, test, options in (("block", dict(object="block", pick="P4", goal="P6", turn=90), {}), ("spoon", dict(object="spoon", pick="P5", goal="P8", turn=90), dict(feel=True)), ("missed", dict(object="spoon", pick="P5", goal="P8", turn=90), dict(feel=True))):
            log, c = d / f"{name}.jsonl", dict(cls.C, friction_scale=1.2 if name == "missed" else cls.C["friction_scale"])      # stiffer joints, and the jaw closes beside the spoon
            r = trial.run(test, setup.mock_config(), c, 998000, options=options, stream=log)
            entry = dict(log=str(log), sha256=shoot.sha(log), scene=record.clean(trial.scene(test, c, 998000, trial.nominal_sheet())[0]), final=r["hashes"]["final"], hidden_arm=211, worked=r["delivered"], cause=r["cause"],
                         batch="b1", commit=json.loads(log.read_text().splitlines()[0])["commit"], options=options)
            of = dict(worked=19, tries=20, strict=12, expected_rate=.988, per_arm=[20] * 15 + [19] * 5, right=6, predictions=9, forecast=mock.forecast(mock.FORECAST, test["object"], r))
            cls.orders[name] = json.loads(json.dumps(dict(clip=f"6-mock-{test['object']}", entry=entry, record=r, of=of, commit=entry["commit"], root=str(ROOT), out=str(d / "takes" / name))))
            mock.job(cls.orders[name])
            cls.takes[name] = mock.Take(d / "takes" / name)
        cls.missed = cls.takes.pop("missed"), cls.orders.pop("missed")
        cls.orders["fault"] = cls.fault(d / "fault", cls.orders["block"], cls.takes["block"])
        mock.job(cls.orders["fault"])
        cls.takes["fault"] = mock.Take(d / "takes" / "fault")

    @classmethod
    def fault(cls, folder, order, take):
        """What a run behind the bridge would have left, if servo 3 had reported 90 degrees C one second into the carry."""
        folder.mkdir()
        rows, at = record.read_stream(order["entry"]["log"]), next(t for n, t in take["marks"] if n == "carry") + 1.
        off, rows = at + .054, [x for x in rows if x["kind"] == "header" or x["t"] <= at + .02]
        last = max(x["t"] for x in rows if x["kind"] == "read")
        rows += [dict(kind="event", t=last, name="stop", reason="overtemp", detail="servo 3 at 90 C", torque_cut=True), dict(kind="end", t=last, outcome=None, stop="overtemp")]
        sent = [x["t"] for x in rows if x["kind"] == "cmd" and x["raw"]]
        events = [dict(t=cls.ZERO + sent[0] - .05, event="write", n=7), dict(t=cls.ZERO + sent[0] - .049, event="torque", on=True)] + [dict(t=cls.ZERO + t, event="write", n=7) for t in sent]
        events += [dict(t=cls.ZERO + at, event="fault", faults=dict(thermal=[3])), dict(t=cls.ZERO + off, event="torque", on=False)]
        k = take.m.jnt_qposadr[take.m.body("object").jntadr[0]]
        truth = [dict(t=cls.ZERO + float(t), p=q[k:k + 3].tolist(), on=True) for t, q in zip(take.t[::25], take.q[::25]) if sent[0] < t < off - .01] + [dict(t=cls.ZERO + off + .9, p=take.q[0][k:k + 3].tolist(), on=False)]
        for name, z in (("run", rows), ("events", events), ("truth", truth)):
            (folder / f"{name}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in z))
        f = dict(kind="thermal", moment="carrying", injected_in="carry", to_stop_ms=54.3, to_torque_off_ms=54.6, applied_ms=.6, reported_cut=True, bus_torque_on=False, ok=True)
        r = dict(order["record"], delivered=False, strict=False, cause="carrying", hashes={}, metrics=dict(order["record"]["metrics"], stop="overtemp", detail="servo 3 at 90 C", fault=f))
        entry = {k: v for k, v in dict(order["entry"], log=str(folder / "run.jsonl"), sha256=shoot.sha(folder / "run.jsonl"), final=None, batch="b2", fault="thermal", moment="carrying", beside=mock.beside_log(folder / "run.jsonl")).items() if k not in ("worked", "cause", "hidden_arm")}
        cls.when = at, off
        return json.loads(json.dumps(dict(order, clip="6-mock-fault", entry=entry, record=r, of=dict(ok=53, of=54, kinds=18, moments=3), out=str(folder.parent / "takes" / "fault"))))

    def test_a_try_is_the_recorded_one_or_there_is_no_clip(self):
        for name in ("block", "spoon"):
            z = self.takes[name]
            self.assertEqual((z["same_final_state"], z["replay"]["final"], z["replay"]["log"]["same"], z["replay"]["numbers"]["off_mm"]), (True, z["record"]["hashes"]["final"], True, z["record"]["metrics"]["off_mm"]))
        self.assertGreater(self.takes["spoon"]["record"]["metrics"]["touch_N"], 0.)
        p, out = self.orders["block"], Path(self.tmp.name) / "takes" / "other"

        def refused(why, change):
            q = copy.deepcopy(dict(p, out=str(out)))
            change(q)
            with self.assertRaisesRegex(shoot.Differs, why):
                mock.job(q)
            self.assertEqual([x.name for x in out.parent.iterdir() if x.name.startswith("other")], [])
        refused("final", lambda q: q["entry"]["scene"]["errors"].update(play=.008))         # another world
        refused("listed", lambda q: q["entry"].update(final="0" * 64))                      # the list names another state than the record
        refused("lift_mm", lambda q: q["record"]["metrics"].update(lift_mm=1.))
        refused("not the log", lambda q: q["entry"].update(sha256="0" * 64))
        refused("written by the code of", lambda q: q.update(commit="0" * 40))

    def test_a_fault_is_redrawn_from_its_log_and_says_how_far_it_is_off(self):
        z, (at, off) = self.takes["fault"], self.when
        b = z["about"]["bridge"]
        self.assertAlmostEqual(b["injected"], at, delta=.001)
        self.assertAlmostEqual(b["torque_off"], off, delta=.001)
        self.assertIsNone(z["same_final_state"])
        self.assertTrue(0. < z["replay"]["worst_mrad"] <= mock.WORST_MRAD and b["held_mm"] <= mock.WORST_MM, (z["replay"], b))
        k = z.m.jnt_qposadr[z.m.body("object").jntadr[0]] + 2
        height = lambda t: z.q[np.searchsorted(z.t, t), k]
        self.assertAlmostEqual(height(at), height(off), delta=.004)                         # it holds on until the torque is off, not until the last reading
        self.assertLess(z.q[-1, k], height(off) - .03)
        said = z.said
        self.assertIn(f"No joint is more than {np.degrees(1e-3 * z['replay']['worst_mrad']):.2f} degrees off", said["redrawn"])
        self.assertIn("wall clock and is redrawn from its log, so it can't be bit-equal", said["source"])
        for key, value in (("worst_mrad", 10.1), ("worst_mrad", 21.), ("worked", True)):
            self.assertEqual(len(mock.compare(self.orders["fault"], dict(z, replay=dict(z["replay"], **{key: value})))[0]), 1, key)
        for key, value in (("held_mm", 2.1), ("held_mm", 5.1), ("torque_off", off + .01)):
            self.assertEqual(len(mock.compare(self.orders["fault"], dict(z, about=dict(bridge=dict(b, **{key: value}))))[0]), 1, key)
        self.assertEqual(mock.compare(self.orders["fault"], z)[0], [])

    def test_the_checker_knows_every_sentence_and_every_changed_number(self):
        for name, z in self.takes.items():
            self.assertEqual(proof.tried(z, z.said), [], name)
            n = 0
            for key, value in z.said.items():
                if key in ("steps", "verdict"):
                    continue
                for k, x in enumerate(value if isinstance(value, list) else [value]):
                    text = x[2] if key == "told" else x
                    for spot in (k for k, c in enumerate(text) if c.isdigit()):
                        wrong = text[:spot] + str((int(text[spot]) + 1) % 10) + text[spot + 1:]
                        new = wrong if not isinstance(value, list) else [*value[:k], (*x[:2], wrong, x[3]) if key == "told" else wrong, *value[k + 1:]]
                        self.assertTrue(proof.tried(z, dict(z.said, **{key: new})), f"{key}: {wrong}")
                        n += 1
            self.assertGreater(n, 60)
            for change in (dict(verdict="WORKED" if name == "fault" else "DID NOT WORK"), dict(errors=z.said["errors"][1:]), dict(errors=[]), dict(reason=z.said["reason"][-1:] if name == "fault" else ["It went well"]), dict(steps=z.said["steps"][:-1]),
                           dict(title="A small arm moves a cup to the green ring"), dict(end="The real arm does the same")):
                self.assertTrue(proof.tried(z, dict(z.said, **change)), change)
        spoon = self.takes["spoon"]
        self.assertTrue(proof.tried(spoon, dict(spoon.said, reason=spoon.said["reason"][:1])))          # the feeling is left out
        lost = dict(spoon, record=dict(spoon["record"], delivered=False, cause="releasing"))
        self.assertTrue(proof.tried(lost, spoon.said))                                                  # a try that failed is never called WORKED
        self.assertEqual((mock.said(lost)["verdict"], proof.tried(lost, mock.said(lost))), ("DID NOT WORK", []))

    def frames(self, take):
        """The words on some pictures and on the end card, without a renderer. -> (clock, words at a time, words of the card)"""
        got = {}

        class Blank:
            def __init__(self, take, cam, size, follow=False):
                self.size = size

            def picture(self, t):
                return Image.new("RGB", self.size)

            def close(self):
                pass

        def spoken(f, *a):
            with patch("PIL.ImageDraw.ImageDraw.text", autospec=True, side_effect=lambda d, at, text, *b, **k: words_.append(text)) as _:
                words_ = []
                f(*a)
                return " ".join(words_)
        with patch.object(mock, "Eye", Blank), patch.object(draw, "roll", lambda out, clock, frame, ending, *a, **k: got.update(clock=list(clock), frame=frame, ending=ending, **k) or (None, {})):
            mock.film(take, Path("x.mp4"))
        return got["clock"], lambda t, speed="real time": spoken(got["frame"], t, speed), spoken(got["ending"], clip.canvas()[0]), got["event"]

    def test_every_frame_and_the_end_card_say_what_they_have_to(self):
        for name, z in self.takes.items():
            clock, at, card, _ = self.frames(z)
            s = z.said
            always = ["SIMULATED", "MOCK ARM", s["title"], "AM-ARM200 model with the stock hinge jaw", ", ".join(s["errors"]), s["count"]]
            always += [s["fault"], s["injected"], s["torque_off"], s["redrawn"]] if name == "fault" else ["Prediction, made before the first try", "99% of the tries work"]
            for t in (0., .4 * z.end, .8 * z.end, z.end):
                said = at(t)
                self.assertEqual([x for x in always if x not in said], [], (name, t, said))
            for x in (s["verdict"], *s["reason"], *s["counted"], *s.get("wider", ()), "No real arm has moved yet" if s["end"].startswith("No") else "This is not the real arm"):
                self.assertIn(x, card)
        _, at, card, _ = self.frames(self.takes["fault"])
        self.assertIn("STOPPED AS IT SHOULD", card)
        self.assertNotIn("simulated again", at(self.when[0]))
        self.assertIn("this fall is simulated again", at(self.when[1] + .01))
        self.assertIn("Step: carry", at(self.when[0]))

    def test_the_fault_goes_by_slowly_and_the_speed_is_written(self):
        at, off = self.when
        clock, _, _, event = self.frames(self.takes["fault"])
        self.assertAlmostEqual(event, at, delta=.001)
        self.assertEqual(sum(s == "picture stopped" for _, s in clock), round(draw.HOLD * clip.FPS))
        for (t, s), (u, _) in zip(clock, clock[1:]):
            step = dict([("picture stopped", 0.), (draw.speed_text(.1), .1 / clip.FPS), (draw.speed_text(1), 1. / clip.FPS)])[s]
            self.assertLessEqual(u - t, step + 1e-9)
        slow = [t for t, s in clock if s == draw.speed_text(.1)]
        self.assertTrue(slow[0] <= at + .001 and slow[-1] > off + .25, (slow[0], slow[-1]))
        self.assertEqual({s for _, s in self.frames(self.takes["block"])[0]}, {draw.speed_text(1)})

    def test_the_camera_shows_arm_object_goal_and_table_edge(self):
        for name, z in self.takes.items():
            (big, seen, _), (small, _, _) = mock.cameras(z)
            inside = lambda p: (s := view.project(p, big, *mock.BIG)) is not None and 0 <= s[0] <= mock.BIG[0] and 0 <= s[1] <= mock.BIG[1]
            for t in np.linspace(0., z.end, 30):
                self.assertTrue(all(inside(p) for p in z.corners(t, z.robot + z.thing)), (name, t))
            self.assertTrue(inside(z["about"]["goal"]) and mock.edge(z, big, mock.BIG), name)
            self.assertGreater(seen, .9)
            v = z.at(z.end)
            self.assertTrue(all(0 <= a <= n for a, n in zip(view.project(v.body("object").xpos + [0, 0, .01], SimpleNamespace(lookat=v.body("object").xpos, distance=small.distance, azimuth=small.azimuth, elevation=small.elevation), *mock.SMALL), mock.SMALL)))
        away = mj.MjvCamera()
        away.lookat[:], away.distance, away.azimuth, away.elevation = (0., -.25, 0.), .2, 60, -80
        self.assertFalse(mock.edge(self.takes["block"], away, mock.BIG))                    # straight down on the middle of the table

    def test_the_rule_is_applied_a_second_time(self):
        line = lambda o, seed, ok: dict(status="done", batch="b", commit="c", record=dict(object=o, seed=seed, first_try=dict(log=f"{o}{seed}", sha256="", scene={}, final="f"), expected_rate=.9, per_arm=[18], worked=1, tries=1, within_15_points=True,
                                        runs=[dict(options={}, delivered=ok, strict=ok, cause="none" if ok else "gripping", request=dict(index=0))]))
        rows = [line("spoon", 211, True), line("block", 212, True), line("block", 211, False)]
        entry = dict(log="block211", sha256="", scene={}, final="f", batch="b", commit="c", hidden_arm=211, options={}, worked=False, cause="gripping")
        hit = lambda kind, moment: dict(options={}, request=dict(index=0), metrics=dict(stop="x", fault=dict(kind=kind, moment=moment, to_stop_ms=1., ok=True, film=dict(log=kind + moment, sha256="", scene={}))))
        from arm.faults import KINDS
        a, b, *_ = KINDS
        with tempfile.TemporaryDirectory() as d, patch.object(mock, "LIST", Path(d) / "clip6.json"), patch.object(mock.table, "unfinished", lambda b: 0), patch.object(mock, "forecast", lambda *a: a[:2]), patch.object(mock, "like_those", lambda *a: None):
            keep = lambda e, name="6-mock-block": mock.LIST.write_text(json.dumps(dict(rule="r", forecast="f.json", clips={name: e})))
            with patch.object(mock.table, "lines", lambda b: rows):
                keep(entry)
                self.assertEqual(mock.found("6-mock-block")[2]["strict"], 0)                # a try that failed is the clip all the same
                for wrong in (dict(entry, log="block212", hidden_arm=212, worked=True, cause="none"), dict(entry, worked=True)):
                    keep(wrong)
                    with self.assertRaisesRegex(SystemExit, "the rule gives block211"):
                        mock.found("6-mock-block")
                keep(entry)
                rows[0]["status"] = "failed"
                with self.assertRaises(pick.Waits):
                    mock.found("6-mock-block")
            runs = [dict(status="done", commit="c", record=dict(runs=[hit(b, "carrying"), hit(a, "before_grasp"), hit(a, "carrying")]))]
            fine = dict(log=a + "carrying", sha256="", scene={}, final=None, fault=a, moment="carrying", stopped_after_ms=1., stop="x", ok=True, batch="b", commit="c", options={}, beside={"events.jsonl": "1", "truth.jsonl": "2"})
            with patch.object(mock.table, "lines", lambda b: runs):
                for bare in (None, {}, {"events.jsonl": "1"}):                              # a list from before the notes were hashed
                    keep(dict(fine, beside=bare), "6-mock-fault")
                    with self.assertRaisesRegex(SystemExit, "no hashes of events.jsonl and truth.jsonl"):
                        mock.found("6-mock-fault")
                keep(fine, "6-mock-fault")
                self.assertEqual(mock.found("6-mock-fault")[2], dict(ok=3, of=3, kinds=2, moments=2))
                keep(dict(fine, fault=b, log=b + "carrying"), "6-mock-fault")
                with self.assertRaisesRegex(SystemExit, "the rule gives"):
                    mock.found("6-mock-fault")

    def test_the_rule_is_older_than_its_results(self):
        text, commit, date = mock.rule("6-mock-fault")
        self.assertIn("lowest seed, its first try", text)
        self.assertRegex(commit, "^[0-9a-f]{40}$")
        self.assertLess(datetime.datetime.fromisoformat(date), datetime.datetime(2026, 12, 23, 23, 31, 29, tzinfo=UTC))     # the first run of pkg4-mile15 began then
        with tempfile.TemporaryDirectory() as d, patch.object(mock, "LIST", Path(d) / "x.json"):
            mock.LIST.write_text(json.dumps(dict(rule="The prettiest one", clips={})))
            with self.assertRaisesRegex(SystemExit, "No commit has the rule"):
                mock.rule("6-mock-fault")
        for name in ("6-mock-block", "6-mock-spoon", "6-mock-plate"):               # which hidden arm these show stands in film/shots.json
            text, commit, date = mock.rule(name)
            self.assertIn("in the rehearsal batch the job of that object with the lowest seed, its first try", text)
            self.assertIn(mock.HIDDEN, text)
            self.assertEqual((commit, date), pick.fixed(name))

    def test_no_count_of_an_arm_with_simpler_servos_stands_beside_the_forecast(self):
        """The first clips of the program 0968c80f did: hidden arm 211 had servos of gain 0, and the forecast was made with gains from 16 to 32."""
        from arm import predict, simbus
        z = json.loads((ROOT / mock.FORECAST).read_text())
        jobs = mock.jobs()
        self.assertEqual([x["object"] for x in jobs], ["block", "spoon", "plate"])
        seed, = {x["seed"] for x in jobs}
        self.assertEqual(seed, max(z["arm_seeds"]) + 1)
        for x in jobs:                                                              # the very arm that the forecast would draw next, its wrist roll not counted twice
            self.assertEqual(simbus.errors(x["condition"], 5, seed), simbus.errors(predict.draw(z["ranges"], seed), 5, seed))
            mock.like_those(json.loads(json.dumps(x)), mock.FORECAST)
        for change, why in ((dict(gain=0.), "servos that the forecast of arm/results/forecast.json does not have: gain 0"), (dict(gear_mrad=40.), "gear_mrad 40"), (dict(pos_mm=0.), "The rule asks for hidden arm")):
            with self.assertRaisesRegex(SystemExit, why):
                mock.like_those(dict(jobs[0], condition=dict(jobs[0]["condition"], **change)), mock.FORECAST)
        with self.assertRaisesRegex(SystemExit, "gain 0"):                          # a rehearsal that names no servos has the older ones
            mock.like_those(dict(jobs[0], condition={k: v for k, v in jobs[0]["condition"].items() if k not in simbus.GEARS}), mock.FORECAST)
        with self.assertRaisesRegex(SystemExit, "The rule asks for hidden arm"):
            mock.like_those(dict(jobs[0], seed=seed + 1), mock.FORECAST)

    def test_a_try_that_misses_its_object_gives_a_film_too(self):
        """The rule takes the first try, whatever comes of it. One that never lifts has no such mark, and the first drawing broke on that."""
        z, _ = self.missed
        self.assertEqual((z["record"]["delivered"], z["record"]["cause"], [n for n, _ in z["marks"] if n == "lift"]), (False, "gripping", []))
        self.assertEqual((z.said["verdict"], proof.tried(z, z.said)), ("DID NOT WORK", []))
        self.assertIn("The jaw closed on nothing", z.said["reason"])
        self.assertTrue(proof.tried(z, dict(z.said, reason=[x for x in z.said["reason"] if "on nothing" not in x])) and proof.tried(z, dict(z.said, told=[])))
        self.assertIn("closed on nothing", " ".join(proof.tried(self.takes["block"], dict(self.takes["block"].said, reason=[*self.takes["block"].said["reason"], "The jaw closed on nothing"]))))
        _, at, card, event = self.frames(z)
        self.assertEqual(event, next(t for n, t in z["marks"] if n == "close"))
        self.assertIn("DID NOT WORK", card)
        self.assertIn("SIMULATED", at(event))
        self.assertTrue(all(c.distance for c, *_ in mock.cameras(z)))
        self.assertTrue(proof.tried(z, dict(z.said, verdict="WORKED")))

    def test_a_finger_on_top_of_the_object_that_the_jaw_missed_is_told(self):
        """6-mock-spoon said that the jaw closed on nothing. It closed above the handle, and one finger pressed on it."""
        rows = [(1., 2., .9, "o0"), (1.01, 4., 1., "o0"), (1.2, 1., .1, "o1")]
        self.assertEqual(again.touched(dict(Moving_Jaw=rows, Fixed_Jaw=[(.5, 3., 0., "o0")])), [dict(part="Fixed_Jaw", start=.5, end=.5, peak_N=3., at=.5, down=0., on="o0"),
                         dict(part="Moving_Jaw", start=1., end=1.01, peak_N=4., at=1.01, down=1., on="o0"), dict(part="Moving_Jaw", start=1.2, end=1.2, peak_N=1., at=1.2, down=.1, on="o1")])
        z = copy.copy(self.missed[0])
        when = dict((n, t) for n, t in z["marks"])
        self.assertIsInstance(z["about"]["jaw"], list)                              # the replay looked
        push = lambda at, N, down=1., on="o0": dict(part="Moving_Jaw", start=at, end=at + .1, peak_N=N, at=at, down=down, on=on)
        at = when["close"] + .2
        for jaw, text in (([push(at, 3.3), push(at + .3, 4.18), push(when["home"] + .1, 5.8)], "the handle from above, with up to 4.2 N"), ([push(at, 2., on="o1")], "the spoon from above, with up to 2.0 N"), ([push(at, 3., down=.2)], None), ([], None)):
            z["about"] = dict(z["about"], jaw=jaw)
            said = mock.said(z)
            self.assertEqual(proof.tried(z, said), [])
            self.assertEqual([x for x in said["reason"] if "from above" in x], [f"While the jaw closed, one finger pressed on {text}"] * bool(text))
            self.assertEqual([a for a, _, x, _ in said["told"] if "from above" in x], [at] * bool(text))
            if text:
                for wrong in (dict(told=[x for x in said["told"] if "from above" not in x[2]]), dict(reason=[x for x in said["reason"] if "from above" not in x]), dict(reason=[re.sub(r"with up to \d", "with up to 9", x) for x in said["reason"]]),
                              dict(reason=[x.replace("on the handle", "on the bowl").replace("on the spoon", "on the handle") for x in said["reason"]])):
                    self.assertTrue(proof.tried(z, dict(said, **wrong)), wrong)
                    self.assertTrue(proof.tried(dict(z, about=dict(z["about"], jaw=[])), said))
        older = dict(z, about={k: x for k, x in z["about"].items() if k != "jaw"})     # a take from before the replay looked at it
        self.assertEqual(mock.stale(older, self.missed[1]), ["it does not know what the jaw did to the object that it missed"])
        self.assertIn("nobody looked at what the jaw did to the object", proof.tried(older, mock.said(z)))
        self.assertEqual((mock.stale(z, self.missed[1]), mock.stale(dict(self.takes["block"], about={}), self.orders["block"])), ([], []))

    def test_a_table_that_was_felt_and_never_touched_is_told(self):
        """Spoon, hidden arm 91021: in 20 of 20 tries the loads looked like the table while the jaw was still above it, and 19 of them closed on nothing."""
        z = copy.copy(self.missed[0])
        z["record"], z["about"] = copy.deepcopy(z["record"]), dict(z["about"], table=[], jaw=[])
        z["record"]["metrics"].update(felt_mm=10.63, touch_N=0., table_N=0.)
        said, when = mock.said(z), dict((n, t) for n, t in z["marks"])
        self.assertEqual([(a, b, bad) for a, b, _, bad in said["told"]], [(when["back off"], min(when["back off"] + 2.5, when["home"]), True), (when["home"], when["home"] + 2.5, True)])
        self.assertIn("The program took the table for 10.6 mm higher than planned, although the jaw had not touched it", said["reason"])
        self.assertEqual(proof.tried(z, said), [])
        quick = lambda s: [(n, when["back off"] - s if n == "+feel table" else t) for n, t in z["marks"]]
        for s, there in ((.9, True), (1.2, False)):                                 # found at once: the known weakness. Later than that it can be something else, and the film gives no cause
            y = copy.copy(z)
            y["marks"] = quick(s)
            self.assertEqual((mock.FRICTION in mock.said(y)["reason"], proof.tried(y, mock.said(y))), (there, []))
        self.assertTrue(proof.tried(y, dict(mock.said(y), reason=[*mock.said(y)["reason"], mock.FRICTION])))
        for wrong in (dict(told=said["told"][1:]), dict(reason=[x for x in said["reason"] if "had not touched" not in x]), dict(reason=[x.replace("10.6 mm higher", "10.6 mm lower") for x in said["reason"]]), dict(reason=[x.replace("10.6", "9.6") for x in said["reason"]])):
            self.assertTrue(proof.tried(z, dict(said, **wrong)), wrong)
        z["about"] = dict(z["about"], table=[(when["back off"] - .1, 3., True)])                    # it had touched it after all
        self.assertTrue([x for x in proof.tried(z, said) if "not touched it" in x])

    def simple(self, name):
        """The same take, had it been made with the older servos"""
        z = copy.copy(self.takes[name])
        z["entry"], z["record"] = copy.deepcopy(z["entry"]), copy.deepcopy(z["record"])
        z["entry"]["scene"]["errors"]["gears"].update(gain=0.)
        z["record"]["condition"].update(gain=0.)
        z.said = mock.said(z)
        return z

    def test_the_older_servos_are_named_and_never_beside_a_forecast(self):
        fault = self.simple("fault")
        self.assertEqual((proof.tried(fault, fault.said), fault.said["servos"]), ([], mock.OLDER))
        _, at, card, _ = self.frames(fault)
        self.assertIn("Servos of this mock arm older, simpler ones than in the forecast", at(0.))
        self.assertIn(mock.OLDER, card)
        fault.said = dict(fault.said, errors=fault.said["errors"][-1:])             # the arm of the list of faults has one error only
        self.assertLess(mock.column(clip.canvas()[1], fault), 970)
        fault.said = mock.said(fault)
        self.assertTrue(proof.tried(fault, {k: v for k, v in fault.said.items() if k != "servos"}))         # a film that says nothing about them, as the first ones
        self.assertTrue(proof.tried(fault, dict(fault.said, servos=self.takes["fault"].said["servos"])))
        block = self.simple("block")
        self.assertIn("the servos are not those of the forecast beside them", proof.tried(block, block.said))
        self.assertTrue(proof.tried(self.takes["block"], dict(self.takes["block"].said, servos=mock.OLDER)))

    def test_the_words_about_the_real_arm_follow_the_facts(self):
        with tempfile.TemporaryDirectory() as d, patch.object(mock, "REAL", Path(d) / "real"), patch.object(match, "folders", lambda: [Path(d) / "try"]):
            self.assertEqual(mock.still_no_arm(), "No real arm has moved yet")
            (Path(d) / "real").mkdir()
            self.assertEqual(mock.still_no_arm(), "No real arm has moved yet")
            (Path(d) / "real" / "x.mov").write_text("")
            self.assertEqual(mock.still_no_arm(), "This is not the real arm")
            (Path(d) / "real" / "x.mov").unlink()
            trial(Path(d) / "try", "arm-first-block-000")
            self.assertEqual(mock.still_no_arm(), "This is not the real arm")
            z = self.takes["block"]
            self.assertTrue(proof.tried(z, dict(z.said, end="No real arm has moved yet")))
            self.assertEqual(proof.tried(z, dict(z.said, end="This is not the real arm")), [])

    def test_only_the_picked_try_is_drawn(self):
        a = SimpleNamespace(do="draw", clip="6-mock-block", run=[], name=None, speed=1., stills=None)
        for change in (dict(do="grid"), dict(run=["x/known/0/none"]), dict(speed=2.)):
            with self.assertRaisesRegex(SystemExit, "at its own speed"):
                draw.main(SimpleNamespace(**dict(vars(a), **change)))
        z, p = self.takes["block"], self.orders["block"]
        with patch.object(pick, "picked", lambda n: {}), patch.object(pick, "fixed", lambda: None), patch.object(mock, "Take", lambda _: z):
            with patch.object(mock, "order", lambda n: dict(p, entry=dict(p["entry"], hidden_arm=212))), self.assertRaisesRegex(SystemExit, "not the try that was picked"):
                draw.main(a)
            with patch.object(mock, "order", lambda n: p), patch.object(mock.proof, "tried", lambda *_: ["wrong"]), self.assertRaisesRegex(SystemExit, "does not bear out"):
                draw.main(a)

    def rewritten(self, order, change, name="changed", source=None):
        """The same order with a changed log beside a copy of the mock arm's notes, and hashes that fit: what somebody would have who changed all of it."""
        q, old = copy.deepcopy(order), Path(order["entry"]["log"])
        d = tempfile.TemporaryDirectory(dir=self.tmp.name)
        self.addCleanup(d.cleanup)
        for f in ("events.jsonl", "truth.jsonl"):
            if (old.parent / f).exists():
                shutil.copy(old.parent / f, d.name)
        rows, new = record.read_stream(old), Path(d.name) / old.name
        change(rows)
        new.write_text("".join(json.dumps(x) + "\n" for x in rows))
        q["entry"].update(log=str(new), sha256=shoot.sha(new))
        q["record"].update({} if source is None else dict(source=source))
        return dict(q, out=str(Path(d.name) / "takes" / name))

    def says(self, source):
        return lambda rows: rows[0].update(source=source) if source else rows[0].pop("source")

    def test_the_fault_clip_takes_only_a_log_of_the_mock_arm(self):
        """The header of its log was never read: a log of the real arm would have been drawn as SIMULATED, MOCK ARM."""
        for source in ("real", "sim", None):
            q = self.rewritten(self.orders["fault"], self.says(source))
            with self.assertRaisesRegex(shoot.Differs, f"says MOCK ARM on every frame, but the log says {source!r}"):
                mock.job(q)
            self.assertFalse(Path(q["out"]).exists())
        fine = self.rewritten(self.orders["fault"], lambda rows: None)              # the same way, with nothing changed, gives a take
        self.assertIsNone(mock.job(fine)["same_final_state"])

    def test_a_slow_look_at_the_servos_is_told(self):
        """Round 4 of package 4 draws how long one reading takes. The usual 18 ms are no error of an arm."""
        z = self.takes["block"]
        e = z["entry"]["scene"]["errors"]
        self.assertFalse([x for x in mock.errors(e) if "look at all servos" in x])
        slow = copy.deepcopy({k: z[k] for k in ("entry", "record")})
        slow["entry"]["scene"]["errors"]["read"], slow["record"]["condition"]["read_ms"] = .0414, 41.4
        told = mock.errors(slow["entry"]["scene"]["errors"])
        self.assertIn("one look at all servos takes 41 ms", told)
        rule = next(g for p, g in proof.TRIED if p.fullmatch("one look at all servos takes 41 ms"))
        self.assertTrue(rule(slow, "41"))
        self.assertFalse(rule(slow, "40") or rule(z, "18") or rule(dict(slow, record=z["record"]), "41"))

    def test_a_changed_note_beside_the_log_of_a_fault_is_found(self):
        """events.jsonl and truth.jsonl say when the torque went and how far the object fell. No record holds their hashes, so the list does."""
        order = self.orders["fault"]
        self.assertEqual({*order["entry"]["beside"]}, {*mock.NOTES})
        for name in mock.NOTES:
            for how, change in (("changed", lambda p: p.write_text(p.read_text().replace('"t": 100', '"t": 100.0', 1) + "\n")), ("missing", Path.unlink)):
                q = self.rewritten(order, lambda rows: None, name=how)
                shutil.copytree(order["out"], q["out"])                             # the take was good when it was made
                change(Path(q["entry"]["log"]).with_name(name))
                for _ in range(2):                                                  # neither the finished take is used nor a new one made
                    with self.assertRaisesRegex(shoot.Differs, f"^{name} beside .* is missing or not what the list was made from"):
                        mock.job(q)
                    shutil.rmtree(q["out"], ignore_errors=True)
                note = dict(clip="6-mock-fault", words=self.takes["fault"].said, runs=[dict(q["entry"], log_sha256=q["entry"]["sha256"], count=q["of"])])
                with patch.object(mock, "found", lambda n: (q["entry"], q["record"], q["of"])), patch.object(mock, "folder", lambda *a: Path(order["out"])):
                    self.assertIn(f"{name} beside", " ".join(check.tried(note)[1]))
                    note["runs"][0]["beside"] = dict(q["entry"]["beside"], **{name: "0"})
                    self.assertIn("the film says beside", " ".join(check.tried(note)[1]))
        both = self.rewritten(order, lambda rows: None)
        for name in mock.NOTES:
            Path(both["entry"]["log"]).with_name(name).unlink()
        with self.assertRaisesRegex(shoot.Differs, "events.jsonl and truth.jsonl beside .* are missing"):
            mock.job(both)
        q = self.rewritten(order, lambda rows: None)                                # and one that is changed while the replay runs

        def meanwhile(kind, job, tmp):
            Path(q["entry"]["log"]).with_name("truth.jsonl").write_text("")
            return {}
        with patch.object(shoot, "replay", meanwhile), self.assertRaisesRegex(shoot.Differs, "truth.jsonl"):
            mock.job(q)

    def test_the_list_is_written_by_the_rule_of_package_4(self):
        plate = lambda seed, ok: dict(status="done", batch="b1", commit="c", record=dict(object="plate", seed=seed, first_try=dict(log=f"plate{seed}", sha256="", scene={}, final="f"), runs=[dict(options={}, delivered=ok, cause="none" if ok else "releasing")]))
        with tempfile.TemporaryDirectory() as d, patch.object(mock, "LIST", Path(d) / "clip6.json"), patch.object(mock.table, "unfinished", lambda b: 0), patch.object(mock.table, "lines", lambda b: [plate(212, True), plate(211, False)]), contextlib.redirect_stdout(io.StringIO()):
            entry = {k: v for k, v in self.orders["fault"]["entry"].items() if k != "beside"}
            listed = dict(rule="r", clips={"6-mock-block": self.orders["block"]["entry"], "6-mock-fault": entry})
            with patch("arm.collect.clip6", lambda a, b: copy.deepcopy(listed)):
                mock.collect("b1", "b2")
            self.assertEqual((json.loads(mock.LIST.read_text())["forecast"], json.loads(mock.LIST.read_text())["plate"]), (mock.FORECAST, mock.PLATE))
            z = json.loads(mock.LIST.read_text())["clips"]
            self.assertEqual({k: z["6-mock-plate"][k] for k in ("log", "hidden_arm", "worked", "cause", "batch", "options")}, dict(log="plate211", hidden_arm=211, worked=False, cause="releasing", batch="b1", options={}))      # the lowest seed, though it failed
            self.assertEqual((z["6-mock-fault"]["beside"], z["6-mock-block"].get("beside")), (self.orders["fault"]["entry"]["beside"], None))
            with patch.object(mock.table, "unfinished", lambda b: 1), self.assertRaisesRegex(SystemExit, "not finished"):
                mock.collect("b1", "b2")

    def test_the_card_of_one_arm_says_the_forecast_for_the_real_one(self):
        """20 of 20 on one calibrated arm stood there alone, while the forecast for the real arm is far lower."""
        from arm import trial
        now, z = dict(hashes=dict(code=trial.plays_hash())), json.loads((ROOT / mock.FORECAST).read_text())
        for thing in ("block", "spoon", "plate"):
            w, o = mock.forecast(mock.FORECAST, thing, now), z["objects"][thing]
            self.assertEqual((w["worked"], w["tries"], w["arms"], w["strict"], w["unturned"]), (sum(o["per_arm"]), 20 * len(o["per_arm"]), 20, o["without_touching_the_table"], o["worked_and_not_turned"]))
        with self.assertRaisesRegex(SystemExit, "newer tries are needed"):
            mock.forecast(mock.FORECAST, "block", dict(hashes=dict(code="d" * 64)))
        for name in ("block", "spoon"):
            take = self.takes[name]
            w = take["of"]["forecast"]
            self.assertTrue(proof.tried(take, dict(take.said, wider=[])), name)                    # it can't be left out
            self.assertTrue(proof.tried(take, {k: v for k, v in take.said.items() if k not in ("wider", "others")}), name)
            self.assertTrue(proof.tried(dict(take, entry=dict(take["entry"], hidden_arm=z["arm_seeds"][0])), take.said), name)
            _, at, card, _ = self.frames(take)
            self.assertIn(f"{w['worked']} of {w['tries']} tries work, on 20 possible arms", at(0.))
            self.assertIn("Forecast for the real arm so far", at(0.))
            self.assertLess(mock.column(clip.canvas()[1], take), 970)                  # the first drawing of this line ran into the bar
            self.assertIn(f"The forecast for the real arm, before it is calibrated: {w['worked']} of {w['tries']} tries with the {name} work, on 20 possible arms with errors that nobody can know yet", card)

    def test_a_plate_that_turned_is_told_with_the_count_by_the_older_rule(self):
        """CLAUDE.md, 27 December: quote the count of the plate only together with the one by the old rule."""
        block = self.takes["block"]
        m = dict(block["record"]["metrics"], stands=True, unturned=False, rolled_deg=-31.4)
        z = copy.copy(block)
        z["test"] = dict(object="plate", pick="P4", goal="P4", turn=0)
        z["record"] = dict(block["record"], metrics=m, delivered=True, cause="none", request=dict(block["record"]["request"], task="plate"))
        z["of"] = dict(block["of"], forecast=mock.forecast(mock.FORECAST, "plate", block["record"]))
        said, w = mock.said(z), z["of"]["forecast"]
        text = " ".join([*said["reason"], *said["wider"]])
        self.assertEqual(said["title"], "A small arm lifts a plate and sets it back")
        self.assertIn("It also turned by 31 degrees about its own axis. That counts as standing. By the older rule this try did not work", text)
        self.assertIn(f"By the older rule, in which a plate must not turn about its own axis, it is {w['unturned']}", text)
        self.assertEqual(said["others"], f"{w['worked']} of {w['tries']} tries, {w['unturned']} by the older rule")
        mine = lambda s: [x for x in proof.tried(z, s) if any(y in x for y in ("older rule", "the turning of the plate", "title", "asked", "others", "wider"))]
        self.assertEqual(mine(said), [])
        for wrong in (dict(others=f"{w['worked']} of {w['tries']} tries work, on 20 possible arms"), dict(wider=said["wider"][:1]), dict(reason=[x for x in said["reason"] if "own axis" not in x]), dict(title="A small arm moves a plate to the green ring"),
                      dict(others=said["others"].replace(str(w["unturned"]), str(w["unturned"] + 1)))):
            self.assertTrue(mine(dict(said, **wrong)), wrong)
        long = dict(said, errors=["object 2.0 mm beside its place, table 0.5 mm higher, joints read up to 0.4 degrees wrong after the calibration, jaw 0.5 degrees, slack 0.3 degrees, grip friction at 85%, joint friction at 150%, servos 30 ms late, load readings noisy by 0.8%"])
        shown = type("Z", (dict,), dict(said=long))(z)                              # the first drawing of this clip had this line in the bar
        self.assertLess(mock.column(clip.canvas()[1], shown), 970)
        shown.said = dict(long, others=long["others"] + ", and more words than one line of this column can hold, or two, however short they are meant to be")
        with self.assertRaisesRegex(ValueError, "runs into the bar"):
            mock.column(clip.canvas()[1], shown)

    def test_films_are_put_aside_and_never_written_over(self):
        with tempfile.TemporaryDirectory() as d, patch.object(clip, "SIM", Path(d)), contextlib.redirect_stdout(io.StringIO()):
            d = Path(d)
            for n in (1, 2):
                (d / "x.mp4").write_text(f"film {n}"), (d / "x.json").write_text(json.dumps(dict(made=f"2026-12-23T22:0{n}:00-06:00")))
                clip.away(["x"])
            (d / "bare.mp4").write_text("film 3")
            clip.away(["bare"])
            (d / "picks").mkdir()
            for name, kind in (("arm", "arm"), ("other", "single")):
                (d / f"{name}.mp4").write_text(name), (d / "picks" / f"{name}.json").write_text(json.dumps(dict(kind=kind)))
            clip.away(["arm", "other"])
            self.assertEqual([p.name for p in (d / "picks").iterdir()], ["other.json"])
            plan = dict(who=dict(new=dict(batch="b2", again="the code is newer"), old=dict(batch="b2")), clips=dict(new=dict(of=["new"]), same=dict(of=["new"]), old=dict(of=["old"])))
            for name, batch in (("new", "b1"), ("same", "b2"), ("old", "b1")):          # ran again for a reason that stands in the plan, not run again, another batch without a reason
                (d / f"{name}.mp4").write_text(name), (d / "picks" / f"{name}.json").write_text(json.dumps(dict(clip=name, kind="single", results={batch: "0"})))
            with patch.object(pick, "shots", lambda: plan):
                clip.away(["new", "same", "old"])
            self.assertEqual((sorted(p.name for p in (d / "picks").iterdir()), len([*(d / "older").glob("new-*-pick.json")])), (["old.json", "other.json", "same.json"], 1))
            for p in [p for name in ("new", "same", "old") for p in (d / "older").glob(f"{name}-*")]:
                p.unlink()
            self.assertEqual([json.loads(p.read_text()) for p in (d / "older").glob("arm-*-pick.json")], [dict(kind="arm")])
            for p in [*(d / "older").glob("arm-*"), *(d / "older").glob("other-*")]:
                p.unlink()
            self.assertEqual(sorted(p.name.split("-20")[0] + p.suffix for p in (d / "older").iterdir()), ["bare.mp4", "x.json", "x.json", "x.mp4", "x.mp4"])
            self.assertEqual({p.read_text() for p in (d / "older").glob("*.mp4")}, {"film 1", "film 2", "film 3"})
            (d / "x.mp4").write_text("film 4"), (d / "x.json").write_text(json.dumps(dict(made="2026-12-23T22:01:00-06:00")))
            for name, why in (("x", "is there already"), ("gone", "No finished film")):
                with self.assertRaisesRegex(SystemExit, why):
                    clip.away([name])
            self.assertEqual(((d / "x.mp4").read_text(), (d / "x.json").is_file()), ("film 4", True))
            with self.assertRaises(SystemExit):
                clip.away(["../x"])

    def test_no_mock_clip_takes_a_record_or_a_log_of_the_real_arm(self):
        """In any mixture, for each clip, when a take is made, when a finished one lies there already, and when it is drawn."""
        for name, order in self.orders.items():
            for log, rec in (("real", "mock"), ("mock", "real"), ("real", "real")):
                q = self.rewritten(order, self.says(log), source=rec)
                why = " and ".join([f"the {k} says 'real'" for k, x in (("record", rec), ("log", log)) if x == "real"])
                with self.assertRaisesRegex(shoot.Differs, why, msg=(name, log, rec)):
                    mock.job(q)
                shutil.copytree(order["out"], q["out"])                             # a take that claims to be of these very inputs
                take = json.loads((Path(q["out"]) / "take.json").read_text())
                (Path(q["out"]) / "take.json").write_text(json.dumps(dict(take, entry=q["entry"], record=q["record"])))
                with self.assertRaisesRegex(shoot.Differs, why, msg=(name, log, rec)):
                    mock.job(q)
                with self.home(name, dict(q, out=str(q["out"]))) as a, self.assertRaisesRegex(SystemExit, "not a compared replay" if rec == "real" else why):
                    draw.main(a)
                bad = dict(self.takes[name], record=q["record"], log=dict(self.takes[name]["log"], source=log))
                self.assertIn("arm: AM-ARM200 model with the stock hinge jaw", proof.tried(bad, self.takes[name].said))
        with patch.object(mock.table, "unfinished", lambda b: 0), patch.object(mock.table, "lines", lambda b: [dict(status="done", batch="b", commit="c", record=dict(object="block", seed=1, first_try={}, worked=1, tries=1, expected_rate=1., per_arm=[1], within_15_points=True,
                          runs=[dict(options={}, source="real", delivered=True, strict=True, cause="none")]))]), self.assertRaisesRegex(SystemExit, "says real, and this clip says MOCK ARM"):
            mock.found("6-mock-block")                                              # and none is picked

    def test_a_log_that_belongs_to_another_run_is_refused(self):
        """At 20 mrad and 5 mm, commands that were 10 servo ticks off and a block that lay 4 mm away had still given a clip."""
        z, at = self.takes["fault"], self.when[0]
        self.assertLess(z["replay"]["worst_mrad"], .8 * mock.WORST_MRAD)            # the true one passes, and not by a hair
        self.assertLess(z["about"]["bridge"]["held_mm"], .5 * mock.WORST_MM)

        def bent(rows):
            for x in rows:
                if x["kind"] == "cmd" and x["raw"] and x["t"] > at - 2.:
                    x["raw"][0] += 10
        with self.assertRaisesRegex(shoot.Differs, "joints"):
            mock.job(self.rewritten(self.orders["fault"], bent))
        q = self.rewritten(self.orders["fault"], lambda rows: None)
        q["entry"]["scene"]["pick"][0] += .003
        with self.assertRaisesRegex(shoot.Differs, "object"):
            mock.job(q)

    @contextlib.contextmanager
    def home(self, name, order):
        """A films folder of its own in which this order is what the rule picks, and a stand-in for the drawing. -> the arguments of the command"""
        clip_ = f"6-mock-{name}"

        def film_(take, out, watch, stills):
            with clip.Writer(out, (64, 48)) as f:
                f.put(np.zeros((48, 64, 3), np.uint8), 30)
            return f, dict(event_at=[.2], card_at=.8)
        with tempfile.TemporaryDirectory() as d, contextlib.ExitStack() as all_:
            for where in (mock, draw, clip, check, reel):
                all_.enter_context(patch.object(where, "SIM", Path(d)))
            for where, what, new in ((pick, "picked", lambda n: dict(runs=[[dict(entry=order["entry"])]])), (pick, "fixed", lambda *a: ("0", "1")), (pick, "how", lambda z: dict(rule="r")), (mock, "film", film_),
                                     (mock, "found", lambda n: (order["entry"], order["record"], order["of"])), (mock, "order", lambda n: order), (board, "drawing", lambda *a: contextlib.nullcontext(SimpleNamespace(peak_c=0, least_free=0, held=0)))):
                all_.enter_context(patch.object(where, what, new))
            all_.enter_context(contextlib.redirect_stdout(io.StringIO()))
            yield SimpleNamespace(do="draw", clip=clip_, run=[], name=None, speed=1., stills=None, replace=False, home=Path(d))

    def test_a_film_gets_its_name_and_a_finished_one_stays(self):
        """--name was passed over without a word, and the film went over the finished one."""
        with self.home("spoon", self.orders["spoon"]) as a:
            draw.main(a)
            first = (a.home / "6-mock-spoon.mp4").read_bytes()
            note = json.loads((a.home / "6-mock-spoon.json").read_text())
            self.assertEqual((note["runs"][0]["controller"], note["runs"][0]["options"], note["runs"][0]["source"]), ("arm.player", dict(feel=True), "mock"))
            self.assertIn("arm.player, option feel", note["words"]["controller"])
            before = sorted((p.name, p.stat().st_mtime_ns) for p in a.home.iterdir())
            with self.assertRaisesRegex(SystemExit, "is a finished film. --name NAME puts the new one beside it, --replace takes its place and moves it to older/"):
                draw.main(a)
            self.assertEqual(sorted((p.name, p.stat().st_mtime_ns) for p in a.home.iterdir()), before)
            a.name = "spoon, second look"
            with self.assertRaisesRegex(SystemExit, "is no name for a clip"):
                draw.main(a)
            a.name = "spoon second look"
            draw.main(a)
            note = json.loads((a.home / "spoon second look.json").read_text())
            self.assertEqual((note["file"], note["clip"]), ("spoon second look.mp4", "6-mock-spoon"))
            self.assertEqual((a.home / "6-mock-spoon.mp4").read_bytes(), first)
            with self.assertRaisesRegex(SystemExit, "finished film"):
                draw.main(a)
            for name, why in (("6-mock-block", "is the name of a clip"), ("7-reel", "is the name of a clip"), ("real-arm-first-pick", "does not say real"), ("Real arm", "does not say real")):
                a.name = name
                with self.assertRaisesRegex(SystemExit, why):
                    draw.main(a)
            a.name = "surreal"
            draw.main(a)
            a.name, a.replace, note = None, True, (a.home / "6-mock-spoon.json").read_bytes()
            for n in (1, 2):                                                        # now it was said, and nothing is lost: on 30 December --replace deleted 22 finished films
                draw.main(a)
                self.assertEqual((len([*a.home.glob("*.mp4")]), len([*(a.home / "older").glob("6-mock-spoon-20*.mp4")]), len([*(a.home / "older").glob("6-mock-spoon-20*.json")])), (3, n, n))
            self.assertIn((first, note), [(p.read_bytes(), p.with_suffix(".json").read_bytes()) for p in (a.home / "older").glob("*.mp4")])
            kept = sorted((a.home / "older").iterdir())
            with self.assertRaises(ZeroDivisionError), clip.Writer(a.home / "6-mock-spoon.mp4", (64, 48)) as film:      # a drawing that breaks off moves nothing
                film.put(np.zeros((48, 64, 3), np.uint8))
                1 / 0
            self.assertEqual((sorted((a.home / "older").iterdir()), (a.home / "6-mock-spoon.mp4").is_file()), (kept, True))
            shutil.copy(a.home / "6-mock-spoon.mp4", a.home / "6-mock-block.mp4"), shutil.copy(a.home / "6-mock-spoon.json", a.home / "6-mock-block.json")
            _, missing = reel.parts(dict(parts=[dict(clip="6-mock-block", cut=dict(end=1))]))
            self.assertEqual(missing, [("6-mock-block", "the film of that name shows 6-mock-spoon")])

    def test_draw_and_shoot_agree_on_when_a_take_has_to_be_made_again(self):
        """draw asked for a new take when the count had changed, and shoot said that the take was there."""
        for change in (lambda t: t["of"].update(worked=18), lambda t: t["entry"].update(moment="another"), lambda t: t.update(format="film-try/1")):
            with tempfile.TemporaryDirectory() as d:
                q = dict(self.orders["block"], out=str(Path(d) / "6-mock-block"))
                shutil.copytree(self.orders["block"]["out"], q["out"])
                self.assertTrue(mock.kept(q))
                path = Path(q["out"]) / "take.json"
                take = json.loads(path.read_text())
                change(take)
                path.write_text(json.dumps(take))
                with self.home("block", q) as a:
                    with self.assertRaisesRegex(SystemExit, "python -m film shoot 6-mock-block"):
                        draw.main(a)
                    self.assertFalse(mock.kept(q))
                    mock.job(q)
                    self.assertTrue(mock.kept(q))
                    draw.main(a)
                    self.assertTrue((a.home / "6-mock-block.mp4").exists())
                (Path(q["out"]) / "take.npz").write_bytes(b"")                      # a file that was changed is made again too
                self.assertFalse(mock.kept(q))
                other = dict(q, record=dict(q["record"], cause="carrying"))         # and a take of another record is left to a person, by both in the same words
                with self.assertRaisesRegex(shoot.Differs, "holds a take of another record. Move that folder away by hand"):
                    mock.kept(other)
        done = []
        with patch.object(mock, "kept", lambda o: done.append(o) or True), contextlib.redirect_stdout(io.StringIO()), patch.object(mock, "order", lambda n: dict(clip=n)), patch.object(sys, "argv", ["film", "shoot", "6-mock-block"]):
            package_main()
        self.assertEqual(done, [dict(clip="6-mock-block")])

    def test_the_controller_and_its_options_are_on_every_frame_and_on_the_card(self):
        for name, text in (("block", "Controller arm.player, no options"), ("spoon", "Controller arm.player, option feel: the jaw feels for the table before it grips"), ("fault", "Controller arm.player, no options")):
            z = self.takes[name]
            clock, at, card, _ = self.frames(z)
            for t in sorted({t for t, _ in clock})[::40] + [z.end]:
                self.assertIn(text, at(t), (name, t))
            self.assertIn(text, card)
            for wrong in ("Controller arm.other, no options", "Controller arm.player, " + ("no options" if name == "spoon" else "option feel: the jaw feels for the table before it grips")):
                self.assertTrue(proof.tried(z, dict(z.said, controller=wrong)), (name, wrong))
            self.assertTrue(proof.tried(z, {k: v for k, v in z.said.items() if k != "controller"}))
        for options in (dict(feel=.5), dict(peek=True)):                            # one that has no words yet gives no clip
            with self.assertRaisesRegex(SystemExit, "no words for the option"):
                mock.controller(dict(controller="arm.player", options=options))

    def test_the_words_say_who_felt_when_and_how_many_were_clean(self):
        z = self.takes["spoon"]
        first, last = (f(t for t, _, meant in z["about"]["table"] if meant) for f in (min, max))
        step = dict((n, t) for n, t in z["marks"])["+feel table"]
        (at, until, text, bad), *more = z.said["told"]
        self.assertEqual([(x[2][:43], x[3]) for x in more], [("The hand touches the table by accident: up ", True)] * bool(z["record"]["metrics"]["table_N"]))
        self.assertEqual(at, first)
        self.assertGreater(at, step + .2)                                           # the step began earlier than the touch
        self.assertTrue(not bad and (until >= last and until - at >= 2.5 or more and until == more[0][0]))      # an accident that comes sooner takes its place
        self.assertTrue(proof.tried(z, dict(z.said, told=[(step, until, text, bad), *more])))
        self.assertIn("The jaw felt for the table with up to", " ".join(z.said["reason"]))
        self.assertNotIn("It felt", " ".join(z.said["reason"]))
        _, frame, _, _ = self.frames(z)
        self.assertNotIn("The jaw touches the table", frame(step + .1))
        for t in (0., at + .1, z.end):
            self.assertIn("19 of 20 tries worked, 12 of 20 without touching the table by accident", frame(t))
        self.assertIn(f"{at:.2f} s: The jaw touches the table, to feel where it is", frame(at + .1))
        _, frame, _, _ = self.frames(self.takes["fault"])
        self.assertIn("degrees off up to the stop", frame(self.takes["fault"].end))

    def test_an_accidental_touch_is_told_when_it_happens_and_a_forecast_is_not_rounded_to_all(self):
        """The first drawing of the spoon at 938ec2f showed the hand on the table with 9.9 N under a line about a touch twelve seconds earlier, and the block's forecast of 398 of 400 as 100%."""
        self.assertEqual([mock.percent(x) for x in (0, .002, .5, .987, .995, .9999, 1)], ["0%", "0.2%", "50%", "99%", "99.5%", "99.99%", "100%"])
        felt, late, hit = [(6.45, 3., True), (6.5, 7.4, True)], [(6.55, 1., False)], [(18.55, 7.5, False), (18.6, 9.9, False), (18.65, 3., False)]
        self.assertEqual([mock.bump(x) for x in ([], felt, felt + late, felt + hit, felt + late + hit, hit)], [None, None, None, 18.55, 18.55, 18.55])
        z = copy.copy(self.takes["spoon"])
        z["record"], z["about"] = copy.deepcopy(z["record"]), dict(z["about"], table=[(6.45, z["record"]["metrics"]["touch_N"], True), (18.55, 7.5, False), (18.6, 9.9, False)])
        z["record"]["metrics"]["table_N"] = 9.9
        said = mock.said(z)
        self.assertEqual([(at, until, bad) for at, until, _, bad in said["told"]], [(6.45, 8.95, False), (18.55, 21.05, True)])
        self.assertEqual(said["told"][1][2], "The hand touches the table by accident: up to 9.9 N")
        told = lambda x: [y for y in proof.tried(z, dict(said, told=x)) if y.startswith("told")]
        self.assertEqual(told(said["told"]), [])
        for wrong in (said["told"][:1], [said["told"][0], (18.6, *said["told"][1][1:])], [said["told"][0], (*said["told"][1][:2], "The hand touches the table by accident: up to 7.5 N", True)]):
            self.assertTrue(told(wrong), wrong)

    def test_the_verdict_of_the_fault_comes_from_what_happened(self):
        """It was the record's own "ok": set to false, the clip said the opposite over the same pictures."""
        z = self.takes["fault"]
        with_ = lambda ok=None, bridge=None, **k: dict(z, record=dict(z["record"], metrics=dict(z["record"]["metrics"], fault=dict(z["record"]["metrics"]["fault"], **{} if ok is None else dict(ok=ok)))), about=dict(z["about"], bridge=dict(z["about"]["bridge"], **bridge or {})), **k)
        b = z["about"]["bridge"]
        self.assertTrue(mock.stopped(z) and proof.halted(z))
        doubt = with_(ok=False)
        self.assertEqual(mock.said(doubt)["verdict"], "STOPPED AS IT SHOULD")
        self.assertIn("the record calls this stop no good stop", " ".join(proof.tried(doubt, mock.said(doubt))))     # and there is no clip of a record that contradicts itself
        ends = lambda **k: [dict(z["ends"][0], **k), *z["ends"][1:]]
        late = [dict(e, t=e["t"] + 1.) if e["event"] == "torque" and not e["on"] else e for e in b["events"]]
        bad = dict(torque_came_back=with_(bridge=dict(events=[*b["events"], dict(t=b["torque_off"] + .2, event="torque", on=True)])), went_on=with_(bridge=dict(writes_after=1)),
                   other_fault=with_(bridge=dict(events=[dict(e, faults=dict(overload=[2])) if e["event"] == "fault" else e for e in b["events"]])), other_reason=with_(ends=ends(reason="overload")), other_servo=with_(ends=ends(detail="servo 2 at 90 C")),
                   not_cut=with_(ends=ends(torque_cut=False)), late=with_(bridge=dict(torque_off=b["torque_off"] + 1., events=late)), not_carrying=with_(marks=z["marks"][:-1]))
        for name, x in bad.items():
            self.assertFalse(mock.stopped(x), name)
            self.assertEqual(mock.said(x)["verdict"], "DID NOT STOP AS IT SHOULD", name)
            self.assertTrue(proof.tried(x, mock.said(x)), name)                     # each contradicts the record, which says ok
            self.assertTrue(proof.tried(x, z.said) or name == "not_carrying", name)

    def test_the_check_of_scored_runs_and_of_a_reel(self):
        r = dict(made(), hashes=dict(final="f" * 64))
        run = dict(who="known", batch="b", controller="known", options={}, index=0, condition="firstbuild", label="baseline", final="f" * 64, count=[15, 30], delivered_with_touch=r["delivered_with_touch"], cause=r["cause"])
        plan = dict(who=dict(known=dict(batch="b", label="baseline")), clips={"one": {}})
        with tempfile.TemporaryDirectory() as d, contextlib.ExitStack() as all_:
            d = Path(d)
            picks = lambda **k: patch.object(pick, "answer", lambda name, plan: [[dict({x: run[x] for x in ("who", "index", "final", "count")}, **k)]])
            for where, what, new in ((check, "SIM", d), (clip, "SIM", d), (pick, "shots", lambda: plan), (pick, "apart", lambda name, plan: {}), (shoot, "find", lambda ref: ({}, r)), (shoot, "folder", lambda ref: d / "take")):
                all_.enter_context(patch.object(where, what, new))
            (d / "take").mkdir(), (d / "take" / "take.npz").write_text("x"), (d / "take" / "take.json").write_text(json.dumps(dict(record=r, files={"take.npz": shoot.sha(d / "take" / "take.npz")})))

            def drawn(name, **note):
                with clip.Writer(d / f"{name}.mp4", (64, 48)) as f:
                    f.put(np.zeros((48, 64, 3), np.uint8), 30)
                return f.note(**dict(dict(clip=name, kind="single", picked=dict(rule=1), runs=[run], card_at=.8), **note))
            wrong = lambda name="one": {k: v for k, v in check.one(d / f"{name}.mp4")[0].items() if v}
            drawn("one")
            with picks():
                self.assertEqual(wrong(), {})
                self.assertIsNone(check.one(d / "one.mp4")[0]["real arm"])
                with patch.object(shoot, "find", lambda ref: ({}, dict(r, delivered_with_touch=not r["delivered_with_touch"]))):
                    self.assertEqual({*wrong()}, {"take", "record"})                # the batch was scored again
                with patch.object(shoot, "find", side_effect=SystemExit("0 jobs fit")):
                    self.assertIn("0 jobs fit", " ".join(wrong()["record"]))
                with patch.object(pick, "shots", lambda: dict(plan, who=dict(known=dict(batch="b", label="old baseline")))):
                    self.assertIn("the film gives the label {'known': 'baseline'}", wrong()["record"][0])
                with patch.object(pick, "aside", lambda who, condition: f"99 under {condition}"):
                    self.assertEqual(wrong()["record"], ["the film gives the aside {'known': ''}, today it is {'known': '99 under firstbuild'}"])
                with patch.object(pick, "apart", lambda name, plan: dict(known=dict(count=[[10, 15], [5, 15]]))):      # drawn before its counts named their rooms
                    self.assertEqual(wrong()["record"], ["the film gives the counts by rooms {'known': ''}, today it is {'known': {'count': [[10, 15], [5, 15]]}}"])
                with patch.object(shoot, "find", lambda ref: (dict(commit="c" * 40), r)), patch.object(hands, "aged", lambda commit, r: [f"{commit[:3]} {r['hand']}"]):
                    self.assertEqual(wrong(), dict(record=["known 0 firstbuild: ccc broad"]))                       # the hand is not today's
                take = json.loads((d / "take" / "take.json").read_text())
                for key, more in (("unbuilt", dict(hand="cad_pair")), ("developed", dict(options=dict(centre=True), request=dict(r["request"], set=sets.DEV)))):
                    now, text = dict(r, **more), getattr(words, key.upper())                                        # what the card owes by its record
                    (d / "take" / "take.json").write_text(json.dumps(dict(take, record=now)))
                    with patch.object(shoot, "find", lambda ref: ({}, now)):
                        self.assertEqual(wrong(), dict(record=[f"its card does not say: {text}"]))
                        drawn("says", clip="one", **{key: text})
                        self.assertEqual(wrong("says"), {})
                        with patch.object(proof, "built", lambda: ["it was measured"]):
                            self.assertEqual(wrong("says"), dict(record=["it was measured"]) if key == "unbuilt" else {})
                (d / "take" / "take.json").write_text(json.dumps(take))
            for other, why in ((dict(index=1), "the rule picks requests"), (dict(count=[14, 30]), "gives the count")):
                with picks(**other):
                    self.assertIn(why, wrong()["record"][0])
            with patch.object(check, "count", lambda ref: [15, 30]):                # picked by hand: no rule, but the count and the label all the same
                drawn("hand", picked="by hand", runs=[dict(run, label="picked by hand, baseline, not yet checked")])
                self.assertIn("not yet checked", wrong("hand")["record"][0])
                drawn("hand", picked="by hand", runs=[dict(run, label="picked by hand, baseline")])
                self.assertEqual(wrong("hand"), {})
            with picks(), patch.object(mock, "still_no_arm", lambda: "This is not the real arm"):
                one, words_ = shoot.sha(d / "one.mp4"), json.loads((d / "one.json").read_text())
                (d / "one.json").write_text(json.dumps(dict(words_, words=dict(end="No real arm has moved yet"))))
                for length, bad in ((.5, {}), (.9, {"real arm"})):                  # only a reel that shows the end card says it
                    drawn("reel", kind="reel", cards=[], parts=[dict(clip="one", sha256=one, from_s=0., length_s=length)])
                    self.assertEqual({*wrong("reel")}, {*bad})
                drawn("reel", kind="reel", cards=[], parts=[dict(clip="one", sha256="0", from_s=0., length_s=.5)])
                self.assertEqual(wrong("reel"), dict(note=["one was drawn again or taken away since"]))

    def test_the_reel_shows_the_block_from_the_lift_to_the_set_down(self):
        part, = (p for p in pick.shots()["reel"]["parts"] if p["clip"] == "6-mock-block")
        self.assertEqual(part["cut"], dict(event=[1.5, 6]))
        z = self.takes["block"]
        clock, _, _, event = self.frames(z)
        first = next(n / clip.FPS for n, (t, _) in enumerate(clock) if t >= event)
        start, length = reel.cut(dict(clip="6-mock-block", seconds=len(clock) / clip.FPS + draw.LAST + draw.CARD, event_at=[first]), part["cut"])
        marks = dict((n, t) for n, t in z["marks"])
        self.assertTrue(start < marks["lift"] and start + length > marks["open"], (start, length, marks))
        self.assertLess(start + length, z.end)                                      # and no end card

    def test_the_check_finds_what_is_no_longer_true(self):
        """A film is fixed when it is drawn. Every one of the four things that can change behind it is found, and nothing else is called false."""
        def look(a, name="6-mock-spoon"):
            z, _ = check.one(a.home / f"{name}.mp4")
            return {k for k, v in z.items() if v}, z
        p = self.orders["spoon"]
        with self.home("spoon", dict(p)) as a:
            order = dict(p, out=str(a.home / "takes" / "b1" / "6-mock-spoon"))
            shutil.copytree(p["out"], order["out"])
            folders, empty = patch.object(match, "folders", lambda: [a.home / "try"]), patch.object(mock, "REAL", a.home / "none")
            with patch.object(mock, "order", lambda n: order), folders, empty, patch.object(match, "REAL", a.home / "none"):
                draw.main(a)
                self.assertEqual(look(a), (set(), dict(note=[], take=[], record=[], **{"real arm": []})))
                shutil.copy(a.home / "6-mock-spoon.mp4", a.home / "older.mp4"), shutil.copy(a.home / "6-mock-spoon.json", a.home / "older.json")
                self.assertEqual((look(a, "older")[0], check.one(a.home / "older.mp4")[1][0]), (set(), "its note calls it 6-mock-spoon.mp4"))       # kept aside, and still true
                said = io.StringIO()
                with contextlib.redirect_stdout(said):
                    check.main()
                self.assertIn("2 of 2 finished films are true today\n", said.getvalue())
                trial(a.home / "try", "p1-block-001")                               # the arm moves for the first time
                self.assertEqual(look(a)[0], {"real arm"})
                with contextlib.redirect_stdout(said), self.assertRaises(SystemExit) as end:
                    check.main()
                self.assertEqual(end.exception.code, 1)
                self.assertIn("0 of 2 finished films are true today. To be drawn again, or put away: 6-mock-spoon, older", said.getvalue())
                self.assertIn("python -m film draw 6-mock-spoon --replace", said.getvalue())
                a.replace = True
                draw.main(a)
                self.assertEqual(look(a)[1]["real arm"], None)                      # drawn again it says that it is not the real arm, which stays true
                shutil.rmtree(a.home / "try")
                with patch.object(mock, "found", lambda n: (order["entry"], order["record"], dict(order["of"], worked=20))):
                    self.assertEqual(look(a)[0], {"take", "record"})                # the count of the batch is another one now
                with patch.object(mock, "found", lambda n: (order["entry"], dict(order["record"], strict=not order["record"]["strict"]), order["of"])):
                    self.assertIn("another record", " ".join(look(a)[1]["take"]))
                with patch.object(mock, "found", side_effect=SystemExit("the rule gives another try")):
                    self.assertEqual(look(a)[1]["record"], ["the rule gives another try"])
                log = Path(order["entry"]["log"])
                with patch.object(mock, "found", lambda n: (dict(order["entry"], log=str(log.with_name("gone.jsonl"))), order["record"], order["of"])):
                    self.assertIn("is gone", " ".join(look(a)[1]["record"]))
                note = json.loads((a.home / "6-mock-spoon.json").read_text())
                (a.home / "6-mock-spoon.json").write_text(json.dumps(dict(note, words=dict(note["words"], count="20 of 20 tries worked, 12 of 20 without touching the table by accident"))))
                self.assertIn("not borne out: count", " ".join(look(a)[1]["record"]))
                (a.home / "6-mock-spoon.json").write_text(json.dumps(note))
                (Path(order["out"]) / "take.npz").write_bytes(b"x")
                self.assertEqual(look(a)[0], {"take"})
                shutil.rmtree(order["out"])
                self.assertEqual(look(a)[0], {"take"})
                (a.home / "6-mock-spoon.mp4").write_bytes(b"another film")
                self.assertEqual(look(a)[0], {"note", "take"})
                (a.home / "bare.mp4").write_bytes(b"")
                self.assertEqual(look(a, "bare")[1]["note"], ["there is no note beside it"])
                (a.home / "bare.json").write_text("{")
                self.assertIn("can't be read", look(a, "bare")[1]["note"][0])


class Design(unittest.TestCase):
    """The film that shows the model and no run, and the printed parts that the pictures of the newest robot show."""

    @classmethod
    def setUpClass(cls):
        cls.who, cls.request = design.order()
        cls.m, cls.v = design.build(cls.who, cls.request)
        cls.facts = design.numbers(cls.m, cls.who)

    def test_every_number_is_the_one_of_its_file(self):
        z = {x["says"]: (x["text"], x["value"]) for x in self.facts}
        body = {k: x["value"] for k, x in json.loads((ROOT / "bodies/data/bodies.json").read_text())["bodies"]["outboard155"]["fields"].items()}
        from hardware.hand import params as P
        self.assertEqual(z["Mass"], (f"about {body['mass_kg']:.0f} kg", body["mass_kg"]))
        self.assertEqual(z["Reach of each arm"], (f"{body['upper_m'] + body['fore_m']:.2f} m", body["upper_m"] + body["fore_m"]))
        self.assertEqual(z["Height of the wrists"], ("{:.2f} to {:.2f} m".format(*body["lift_m"]), body["lift_m"]))
        self.assertEqual(z["Opening of each hand"], (f"{P.BROAD.opening:.0f} mm", [P.SLIM.opening, P.SLIM.heel, P.BROAD.heel]))
        self.assertEqual(P.SLIM.opening, P.BROAD.opening)
        price, = re.findall(r"with 10% reserve, for the robot as drawn: ours \d+ \(\$([\d,]+)\)", (ROOT / "STATUS.md").read_text())
        self.assertEqual(z["Parts for one robot"][0], f"${price}")
        t = cost.total(self.who["body"], drawn=True)                    # STATUS.md is written by hand: it has to say what the command says today
        self.assertEqual(z["Parts for one robot"][1], round(t["with_reserve"]))
        self.assertIn("it lies between ${:,.0f} and ${:,.0f}".format(*cost.span(self.who["body"])), (ROOT / "STATUS.md").read_text())
        self.assertIn("two thirds of it guessed", next(x["more"] for x in self.facts if x["says"] == "Parts for one robot"))
        self.assertAlmostEqual(float(t["guessed_usd"] / (t["goods"] + t["freight"])), 2 / 3, delta=.03)
        self.assertEqual(z["Height"][0], "1.365 m")

    def test_a_number_that_changes_is_noticed(self):
        note = dict(numbers=json.loads(json.dumps(self.facts)), shape=design.shape(self.m), parts="p", body=self.who["body"], hand=self.who["hand"], banner=design.BANNER, shapes=design.SHAPES)
        with patch.object(look, "identity", lambda: "p"), patch.object(design, "build", lambda *a: (self.m, self.v)):
            self.assertEqual(design.today(note), ([], []))
            self.assertRegex(design.today(dict(note, parts="q"))[0][0], "printed parts have other shapes")
            self.assertRegex(design.today(dict(note, shape="0"))[1][0], "another shape")
            self.assertRegex(design.today(dict(note, hand="broad"))[1][0], "says hand 'broad', today it is 'cad_pair'")
            with tempfile.TemporaryDirectory() as d:
                root = Path(d)
                for name in ("STATUS.md", "bodies/data/bodies.json", "bodies/data/rates.json", "hardware/hand/NOTICE"):
                    (root / name).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy(ROOT / name, root / name)
                with patch.object(design, "ROOT", root):
                    self.assertEqual(design.today(note), ([], []))
                    status, about = (root / "STATUS.md").read_text(), (root / "bodies/data/bodies.json").read_text()
                    price = next(z["text"] for z in self.facts if z["says"] == "Parts for one robot")
                    (root / "STATUS.md").write_text(status.replace(price, "$6,001"))
                    self.assertRegex(design.today(note)[1][0], r"Parts for one robot: the film says \$[\d,]+, STATUS.md, package 6 says \$6,001")
                    (root / "STATUS.md").write_text(status.replace("prices with 10% reserve", "prices"))
                    self.assertRegex(design.today(note)[1][0], "does not say the price")
                    (root / "STATUS.md").write_text(status)
                    z = json.loads(about)
                    z["bodies"]["outboard155"]["fields"]["mass_kg"]["value"] = 60.
                    (root / "bodies/data/bodies.json").write_text(json.dumps(z))
                    self.assertRegex(design.today(note)[1][0], "mass: 60 in its file, 51")
                    (root / "bodies/data/bodies.json").write_text(about)
                    (root / "hardware/hand/NOTICE").write_text("made by us")
                    self.assertRegex(design.today(note)[1][0], "origin of the hand")

    def test_every_frame_says_model_and_none_has_a_count(self):
        said, put, pill = [], clip.put, draw.pill
        texts = lambda *a, **k: (said.append(a[3]), put(*a, **k))[1]
        labels = lambda *a, **k: (said.append(a[3]), pill(*a, **k))[1]
        with patch.object(draw, "pill", labels), patch.object(draw, "put", texts), patch.object(design, "put", texts), patch.object(design, "pill", labels):
            for hand in ("", "a", "b"):
                said.clear()
                picture, pen = clip.canvas()
                design.labels(pen, self.facts, self.who, hand, .063)
                self.assertEqual(said[0], "MODEL, NOTHING IS BUILT YET")
                self.assertTrue({design.SHAPES, design.STILL} <= {*said})
                self.assertEqual([x for x in said if "mm open" in x], {"": [], "a": ["Left hand, slim: 63 mm open, at most 105 mm"], "b": ["Right hand, broad: 63 mm open, at most 105 mm"]}[hand])
                self.assertEqual([x for x in said if re.search(r"\d+ of \d+|deliver|success|SIMULATED", x)], [])
            card = design.card(picture, self.facts, self.who, self.request)
        self.assertEqual((card.size, card.crop((0, 0, 700, 128)).tobytes()), ((clip.W, clip.H), picture.crop((0, 0, 700, 128)).tobytes()))       # the banner stands on the card too
        self.assertIn("Nothing of this robot is built yet.", said)
        self.assertLess(design.column(clip.canvas()[1], self.facts), clip.H)

    def test_the_camera_goes_round_once_and_both_hands_open_and_close(self):
        scene = design.Scene(self.m, mj.MjData(self.m))
        times = np.arange(0., scene.length, .05)
        path = [scene.camera(t) for t in times]
        jumps = [np.abs(np.subtract([*a[0], a[1]], [*b[0], b[1]])).max() for a, b in zip(path, path[1:])]
        self.assertLess(max(jumps), .15)
        self.assertTrue(20 <= scene.length + design.CARD + 2. <= 40)                            # s, as the film was ordered
        angles = [z[2] for z, t in zip(path, times) if t < design.TURN]
        self.assertAlmostEqual(angles[-1] - angles[0], 360., delta=3.)
        self.assertGreater(min(np.diff(angles)), 0.)
        for hand in "ab":
            wide = [scene.opening(t)[hand] for t, z in zip(times, path) if z[4] == hand]
            self.assertTrue(min(wide) < .002 and max(wide) > .103)
            scene.pose({hand: .04})
            self.assertAlmostEqual(sum(scene.v.qpos[k] for k in scene.jaws[hand]), .04)

    @unittest.skipUnless((look.PARTS / "parts.json").is_file(), "the shapes of the printed parts are not made: film/parts.py")
    def test_the_printed_parts_lie_where_the_simulated_hand_is(self):
        """Only the picture changes: every other shape is where the simulation has it, and the boxes of the hands are replaced and not moved."""
        z = look.of(self.m, "cad_pair")
        v = mj.MjData(self.m)
        for q in (0., .02, .0525):
            v.qpos[:] = self.v.qpos
            for name in ("al", "ar", "bl", "br"):
                v.qpos[self.m.joint(name).qposadr[0]] = q
            mj.mj_kinematics(self.m, v)
            seen = z.at(v)
            for n, k in z.id.items():
                self.assertLess(np.abs(v.geom_xpos[n] - seen.geom_xpos[k]).max(), 1e-6, self.m.geom(n).name)
        gone = {self.m.geom(n).name for n in range(self.m.ngeom) if n not in z.id}
        self.assertEqual(sorted(gone), sorted(["acarrier", "apalm", "bguide", "bpalm", *(t + s + k for t in "ab" for s in "lr" for k in ("stem", "pad", "strip", "nose"))]))
        self.assertEqual((z.m.ngeom - len(z.id), int(z.m.geom_contype.sum())), (sum(len(look.listed()[h]) for h in ("slim", "broad")), 0))
        self.assertIsNone(look.of(self.m, "broad"))
        with patch.dict(look.HANDS, cad_pair=dict(a="broad", b="slim")), self.assertRaisesRegex(SystemExit, "not where the simulated hand is"):
            look.of(self.m, "cad_pair")


class Files(unittest.TestCase):
    def test_a_broken_clip_leaves_no_file(self):
        with tempfile.TemporaryDirectory() as d, patch.object(clip, "SIM", Path(d)):
            path = Path(d) / "x.mp4"
            with self.assertRaises(ZeroDivisionError), clip.Writer(path, (64, 48)) as out:
                out.put(np.zeros((48, 64, 3), np.uint8))
                1 / 0
            self.assertEqual(os.listdir(d), [])
            with clip.Writer(path, (64, 48)) as out:
                out.put(np.zeros((48, 64, 3), np.uint8), 30)
            note = out.note(event_at=[.5], card_at=.8)
            self.assertEqual((note["sha256"], note["seconds"]), (shoot.sha(path), 1.))
            self.assertEqual(clip.probe(path)["size"], [64, 48])
            self.assertEqual(len(list(clip.frames(path, .5, .2))), 6)
            self.assertEqual(clip.size()["films"], 1)
            with patch.object(clip, "MOST", 100), self.assertRaises(SystemExit):
                clip.Writer(path, (64, 48)).__enter__()

    def test_a_note_names_no_home_folder(self):
        with tempfile.TemporaryDirectory() as d, patch.object(clip, "SIM", Path(d)):
            with clip.Writer(Path(d) / "x.mp4", (64, 48)) as f:
                f.put(np.zeros((48, 64, 3), np.uint8), 5)
            note = f.note(runs=[dict(log=str(package.WORK / "simq" / "runs" / "a.jsonl"))], film=dict(file=str(package.WORK / "films" / "x.MOV")))
            text = (Path(d) / "x.json").read_text()
            self.assertNotIn(str(package.WORK), text)
            z = json.loads(text)
            self.assertEqual((z["runs"][0]["log"], z["film"]["file"], mock.short(package.WORK / "simq" / "runs" / "a.jsonl")), ("simq/runs/a.jsonl", "films/x.MOV", "simq/runs/a.jsonl"))
            self.assertEqual(note["sha256"], z["sha256"])

    def test_films_stay_out_of_git(self):
        names = ["a.mp4", "a.MP4", "film/b.MoV", "x/c.M4V", "d.HEIC", "e.heic", "f.Mp4", "g.jpg", "h.JPeG", "i.PNG", "j.dng", *(f"k{e}" for e in match.KINDS), *(f"l{e.upper()}" for e in match.KINDS)]
        said = subprocess.run(["git", "-C", str(ROOT), "check-ignore", "--no-index", *names], capture_output=True, text=True).stdout.split()
        self.assertEqual(said, names)
        self.assertFalse(subprocess.run(["git", "-C", str(ROOT), "check-ignore", "--no-index", "film/clip.py"], capture_output=True).stdout)

    def test_nothing_is_written_into_the_real_films(self):
        """By no way: a plain path, a way up, a symbolic link to the folder or to a file, a hard link, or a name with a slash."""
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            real, sim = d / "real", d / "sim"
            real.mkdir(), sim.mkdir(), (real / "p1-block-01.mp4").write_text("precious"), (real / "p1-block-01.json").write_text("precious")
            (sim / "door").symlink_to(real), (sim / "file.mp4").symlink_to(real / "p1-block-01.mp4"), os.link(real / "p1-block-01.mp4", sim / "twin.mp4")
            (sim / "note.json").symlink_to(real / "p1-block-01.json"), (sim / "p.partial.mp4").symlink_to(real / "p1-block-01.mp4")
            with patch.object(package, "REAL", real), patch.object(clip, "SIM", sim), patch.object(draw, "SIM", sim), patch.object(shoot, "SIM", sim), patch.object(beside, "SIM", sim), patch.object(match, "REAL", real):
                bad = [real / "new.mp4", real, sim / ".." / "real" / "new.mp4", sim / "door" / "new.mp4", sim / "door" / "deep" / "new.mp4", sim / "file.mp4", sim / "twin.mp4"]
                for path in bad:
                    with self.assertRaises(SystemExit, msg=str(path)):
                        package.safe(path)
                (d / "up").symlink_to(d)
                for path in (d, d.parent, sim / "..", d / "up", d / "up" / "real" / ".."):      # nor a folder that holds it: who replaces that one deletes the films
                    with self.assertRaisesRegex(SystemExit, "holds", msg=str(path)):
                        package.safe(path)
                for path in (*bad, sim / "note.mp4", sim / "p.mp4"):                 # the note and the unfinished file beside a clip as well
                    with self.assertRaises(SystemExit, msg=str(path)):
                        clip.Writer(path, (64, 48)).__enter__()
                for path in (real / "index.json", sim / "door" / "index.json", sim / "note.json"):
                    with self.assertRaises(SystemExit, msg=str(path)):
                        match.main(real, [sim], path)
                (d / "other").mkdir()
                with self.assertRaisesRegex(SystemExit, "only read, never written"):    # also when it lists films that lie elsewhere
                    match.main(d / "other", [sim], real / "index.json")
                for name in ("../real/x", "a/b", "/tmp/x", "..", ".x", "", "a\nb"):
                    with self.assertRaises(SystemExit, msg=name):
                        package.named(name)
                self.assertEqual(package.named("trial-failed 2 (b)"), "trial-failed 2 (b)")
                self.assertEqual(package.safe(sim / "new.mp4"), sim / "new.mp4")
                run = ["base02/known/0/firstbuild"]
                a = SimpleNamespace(do="draw", clip=None, run=run, name="../real/x", speed=1., stills=None)
                fake = type("T", (dict,), dict(m=None))(record=dict(options={}, hashes={}))
                with patch.object(draw, "Take", lambda *_: fake), patch.object(shoot, "parse", lambda x: dict(batch="b", controller="known", options={}, index=0, condition="firstbuild")), \
                        patch.object(shoot, "find", lambda r: ({}, r)), patch.object(pick, "rule", lambda *_: None), patch.object(shoot, "folder", lambda r: sim), patch.object(pick, "runs", lambda *_: (_ for _ in ()).throw(pick.Waits())), self.assertRaisesRegex(SystemExit, "no slash"):
                    draw.main(a)
                with self.assertRaisesRegex(SystemExit, "no slash"):
                    trial(d / "tries", "p1-block-09")
                    beside.main(SimpleNamespace(film=film(d / "x.mp4", 1), log=d / "tries" / "p1-block-09.jsonl", root=ROOT, start=0., name="../real/x"))
            self.assertEqual({p.name: p.read_text() for p in real.iterdir()}, {"p1-block-01.mp4": "precious", "p1-block-01.json": "precious"})
        with patch.object(package, "REAL", Path("/nowhere")), self.assertRaises(SystemExit):        # FILM_HOME does not open the owner's folder
            package.safe(package.WORK / "films" / "real" / "x.mp4")

    def test_a_folder_that_is_no_take_is_never_replaced(self):
        """A job with the folder above the real films as its place had moved that folder away and deleted it, with the film in it."""
        def everything(d):
            return {str(p.relative_to(d)): p.read_text() for p in sorted(d.rglob("*")) if p.is_file()}

        def fake(kind, job, tmp):
            for name in ("model.mjb", "take.npz"):
                (tmp / name).write_text(name)
            return dict(record=r, about={})
        r = made()
        r["hashes"] = dict(final="2")
        with tempfile.TemporaryDirectory() as d, patch.object(shoot, "replay", fake):
            d = Path(d)
            job = lambda out: shoot.job(dict(ref=dict(batch="x"), commit="0" * 40, root=str(d), out=str(out), record=r, run={}))
            (d / "home" / "real").mkdir(parents=True), (d / "home" / "real" / "p1-block-01.mp4").write_text("precious")
            for name, files in (("notes", ["a.txt"]), ("empty", []), ("mixed", ["take.json", "p1-block-02.mp4"]), ("deep", ["take.json", "more/x.mp4"])):
                for f in files:
                    (d / name / f).parent.mkdir(parents=True, exist_ok=True), (d / name / f).write_text("precious" if f != "take.json" else json.dumps(dict(record=r, compared={})))
                (d / name).mkdir(exist_ok=True)
            (d / "file").write_text("precious")
            before = everything(d)
            with patch.object(package, "REAL", d / "home" / "real"):
                for name in ("home", "home/real", "."):
                    with self.assertRaisesRegex(SystemExit, "real", msg=name):
                        job(d / name)
            for name in ("home", "notes", "empty", "mixed", "deep", "file"):        # and also without that first check
                with self.assertRaisesRegex(SystemExit, "is not a take", msg=name):
                    job(d / name)
            self.assertEqual(everything(d), before)
            (d / "old").mkdir()                                                     # an older take, compared only in part, is replaced
            (d / "old" / "take.json").write_text(json.dumps(dict(record=r, compared={})))
            self.assertFalse(job(d / "old")["already"])
            self.assertIn("values", json.loads((d / "old" / "take.json").read_text())["compared"])
            self.assertEqual(sorted(p.name for p in d.iterdir()), sorted(["home", "notes", "empty", "mixed", "deep", "file", "old"]))

    def test_a_replay_does_not_write_into_the_real_films(self):
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "real").mkdir()
            job = Path(d) / "job.json"
            job.write_text(json.dumps(dict(out=str(Path(d) / "real" / "x"), root=d)))
            said = subprocess.run([sys.executable, "-s", str(ROOT / "film" / "replay.py"), "run", str(job)], capture_output=True, text=True, env=dict(os.environ, FILM_HOME=d))
            self.assertNotEqual(said.returncode, 0)
            self.assertIn("only read, never written", said.stderr)

    def test_the_reel_takes_only_clips_that_a_rule_picked(self):
        with tempfile.TemporaryDirectory() as d, patch.object(reel, "SIM", Path(d)):
            for name, by in (("good", dict(rule=1)), ("hand", "by hand"), ("changed", dict(rule=1))):
                (Path(d) / f"{name}.mp4").write_text(name)
                sha = shoot.sha(Path(d) / f"{name}.mp4") if name != "changed" else "0"
                (Path(d) / f"{name}.json").write_text(json.dumps(dict(clip=name, picked=by, sha256=sha, seconds=20., event_at=[8.])))
            plan = dict(parts=[dict(clip=n, cut=dict(event=[3, 4])) for n in ("good", "hand", "changed", "gone")])
            ready, missing = reel.parts(plan)
            self.assertEqual([(p["clip"], x) for p, _, x in ready], [("good", [(5., 7.)])])
            self.assertEqual([n for n, _ in missing], ["hand", "changed", "gone"])
        who, kinds = dict(new=dict(hand="cad_pair")), dict(one=dict(kind="design"), two=dict(kind="single"))
        with tempfile.TemporaryDirectory() as d, patch.object(reel, "SIM", Path(d)), patch.object(clip, "SIM", Path(d)), patch.object(pick, "fixed", lambda: ("0", "1")):
            for name in ("one", "two"):
                with clip.Writer(Path(d) / f"{name}.mp4", (64, 48)) as out:
                    out.put(np.full((48, 64, 3), 90, np.uint8), 60)
                out.note(clip=name, kind="design" if name == "one" else "single", picked=dict(rule=1), event_at=[1.], runs=[dict(batch="b", controller="camera", index=1, condition="none")] * (name == "two"))
            plan = dict(name="r", card_s=.2, end_s=.2, least_s=1., most_s=3., verified=CLAIM, end=dict(title="End", text="{still}. {block} of {block_tries}"),
                        parts=[dict(clip="one", title="A", text="B {missed} of {of}", cut=[dict(end=.3), dict(span=[.5, .7])]), dict(clip="two", title="C", text="D with {hand}", card_s=.3, cut=dict(event=[.3, .2]))])
            said, ran = io.StringIO(), dict(hand="broad")
            with patch.object(pick, "shots", lambda: dict(reel=plan, who=who, clips=kinds)), patch.object(shoot, "find", lambda ref: ({}, ran)), contextlib.redirect_stdout(said):
                reel.main()
                note = json.loads((Path(d) / "r.json").read_text())
                self.assertEqual(([p["clip"] for p in note["parts"]], note["missing"], note["seconds"], clip.probe(Path(d) / "r.mp4")["size"]), (["one", "one", "two"], [], 1.7, [1920, 1080]))
                v, f = claim.read(CLAIM), json.loads((ROOT / mock.FORECAST).read_text())["objects"]["block"]
                self.assertEqual(note["cards"], [["A", f"B {v['of'] - v['newest']} of {v['of']}"], ["C", "D with an older hand"], ["End", f"No real arm has moved yet. {f['worked']} of {f['of']}"]])
                self.assertEqual((check.carded(note), check.in_reel(note)), ([], []))
                ran["hand"] = "cad_pair"                                                        # a run with the printed hands gets in: the card is wrong
                self.assertIn("other words", " ".join(check.why_not(check.carded, note)))
                ran["hand"], text = "broad", plan["parts"][1]["text"]
                plan["parts"][1]["text"] = "D"                                                  # the reel shows the newest hands, and no card says that they did nothing
                with self.assertRaisesRegex(SystemExit, "no card says that its jobs were done with {hand}"):
                    reel.cards(plan)
                plan["parts"][1]["text"] = text
                with patch.object(mock, "still_no_arm", lambda: "This is not the real arm"):    # the arm has moved: the card is out of date
                    self.assertEqual((len(check.carded(note)), len(check.in_reel(note))), (1, 1))
                with patch.object(claim, "read", lambda *a: dict(v, newest=v["newest"] - 1)):
                    self.assertIn(f"B {v['of'] - v['newest']} of {v['of']}", " ".join(check.carded(note)))
                self.assertEqual(len(check.carded({})), 1)
                plan["most_s"] = 1.2
                with self.assertRaisesRegex(SystemExit, "change the cuts"):
                    reel.main()
                (Path(d) / "two.mp4").unlink()
                with self.assertRaisesRegex(SystemExit, "1 of 2 clips are missing"):
                    reel.main()
                reel.main(drop_missing=True)
                self.assertEqual(json.loads((Path(d) / "r-short.json").read_text())["missing"], ["two"])
        note = dict(clip="x", seconds=20., event_at=[])
        self.assertEqual((reel.cut(note, dict(end=5)), reel.cut(note, dict(start=30))), ((15., 5.), (0., 20.)))
        with self.assertRaises(SystemExit):
            reel.cut(note, dict(event=[1, 1]))
        self.assertEqual(reel.cuts(dict(note, card_at=12.), [dict(span=[2, 5]), dict(card=[1, 30])]), [(2, 3), (11., 9.)])
        plan = pick.shots()["reel"]
        told = reel.cards(plan)
        for n, card in enumerate(told):
            self.assertNotRegex(" ".join(card), "[{}]")
            reel.title(*card, last=n == len(told) - 1)                              # and it fits
            self.assertLessEqual(len(" ".join(card).split()), 6.5 * (plan["end_s"] if n == len(told) - 1 else plan["parts"][n].get("card_s", plan["card_s"])), card)     # and can be read while it stays
        self.assertIn("simulated", told[-1][1])
        self.assertIn(f"grips a cup with {force.MOST:g} N, and in this simulation nothing can break", " ".join(x for _, x in told))
        self.assertIn("The real arm comes next", told[-1][0])
        self.assertEqual({x for x in re.findall(r"{(\w+)}", " ".join(p["title"] + p["text"] for p in (*plan["parts"], plan["end"])))}, {"of", "missed", "missed_unfamiliar", "squeeze", "hand", "still", "arms", "block", "block_tries", "spoon", "spoon_tries"})
        self.assertIn(f"tries on {len(json.loads((ROOT / mock.FORECAST).read_text())['arm_seeds'])} imagined arms", told[-1][1])       # 355 of 400 are not 400 arms
        cast = mock.forecast
        with patch.object(mock, "forecast", lambda path, thing, r: dict(cast(path, thing, r), **dict(arms=19) if thing == "spoon" else {})), self.assertRaises(ValueError):
            reel.numbers()                                                          # the two counts are of the same arms, or the card needs other words
        self.assertNotIn("plate", told[-1][1])                                      # its forecast may only be told with the count by the older rule

    def test_no_number_of_a_card_is_typed_in(self):
        """A digit in the words of the reel would go stale without a word: every one has to come from a file, by its name."""
        plan = pick.shots()["reel"]
        for p in (*plan["parts"], plan["end"]):
            self.assertNotRegex(re.sub(r"3D", "", p["title"] + p["text"]), r"\d")

    def test_every_frame_of_a_design_clip_in_the_reel_says_simulated(self):
        """That clip says MODEL, NOTHING IS BUILT YET, which is true and is not the word that the reel promises."""
        picture, said, pill = np.zeros((clip.H, clip.W, 3), np.uint8), [], draw.pill
        with patch.object(draw, "pill", lambda *a, **k: said.append(a[3]) or pill(*a, **k)):
            self.assertGreater(np.asarray(reel.stamped(picture, dict(kind="design"))).max(), 0)
            self.assertIs(reel.stamped(picture, dict(kind="pair")), picture)
        self.assertEqual(said, ["SIMULATED"])


def trial(folder, name, start=None, seconds=2., source="real", result=True, **more):
    """A made-up trial as package 4 writes it: ID.jsonl and a line of tries.jsonl."""
    folder.mkdir(exist_ok=True)
    head = dict(kind="header", format=record.STREAM, source=source, robot=dict(name="am-arm200-stock"), controller="arm.player", test=dict(object="block", pick="P1", goal="P3"))
    if start:
        head["started_at"] = start.isoformat()
    rows = [head, dict(kind="mark", t=0., name="approach"), dict(kind="cmd", t=0., raw=[1]), dict(kind="cmd", t=seconds, raw=[1]), dict(kind="end", t=seconds, outcome="finished", stop="done")]
    (folder / f"{name}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    if result:
        r = dict(made(), source=source)
        r["request"] = dict(r["request"], set=name.rsplit("-", 2)[0], task=name.split("-")[-2], index=int(name.split("-")[-1]))
        with open(folder / "tries.jsonl", "a") as f:
            f.write(json.dumps(dict(r, **more)) + "\n")


class Real(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.d = Path(d.name)
        self.films, self.tries = self.d / "real", self.d / "tries"
        self.films.mkdir()
        for name, value in (("FILMS", self.d), ("REAL", self.films)):               # a home of its own: the owner's index is not touched
            p = patch.object(match, name, value)
            p.start(), self.addCleanup(p.stop)
        self.noon = datetime.datetime(2027, 1, 2, 12, tzinfo=UTC)

    def at(self, minutes):
        return self.noon + datetime.timedelta(minutes=minutes)

    def index(self, **more):
        return match.index(self.films, [self.tries], **more)

    def main(self, *confirm, answer="yes"):
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            match.main(self.films, [self.tries], self.d / "real.json", confirm or None, lambda text: answer)
        return json.loads((self.d / "real.json").read_text()), said.getvalue()

    def test_every_way_a_film_finds_its_trial(self):
        for n in (1, 10, 11):
            trial(self.tries, f"p1-block-{n:02d}", self.at(n))
        trial(self.tries, "p1-block-101", self.at(30))                              # its id holds another one
        trial(self.tries, "p1-spoon-01", self.at(40), film="IMG_7.MOV")             # the record names the file
        trial(self.tries, "p1-spoon-02", self.at(50))                               # by time
        trial(self.tries, "p1-spoon-03", self.at(60), film="skipped: phone empty")
        trial(self.tries, "p1-spoon-04", self.at(70), result=False)                 # the program broke off: a trial all the same
        trial(self.tries, "p1-spoon-05", self.at(80), source="mock")                # no real trial
        film(self.films / "P1 block_01.MOV", 3, at="2027-01-02T12:01:00Z")
        film(self.films / "p1-block-10.mp4", 1, at="2027-01-02T12:10:00Z")          # shorter than the trial
        film(self.films / "p1-block-101.m4v", 3, at="2027-01-02T12:30:00Z")
        film(self.films / "IMG_7.mov", 3, at="2027-01-02T12:40:00Z")
        film(self.films / "IMG_8.MP4", 3, at="2027-01-02T12:50:00Z")
        film(self.films / "IMG_9.mp4", 3, at="2027-01-02T15:00:00Z")
        (self.films / "broken.mp4").write_text("no film")
        (self.films / "card.HEIC").write_text("x")
        before = {p.name: (p.stat().st_mtime_ns, shoot.sha(p)) for p in self.films.iterdir()}
        z, said = self.main()
        self.assertEqual({p.name: (p.stat().st_mtime_ns, shoot.sha(p)) for p in self.films.iterdir()}, before)
        tied = {f["file"]: (f["trial"], f["tied_by"], f["sure"]) for f in z["films"]}
        self.assertEqual(tied, {"P1 block_01.MOV": ("p1-block-01", "id", True), "p1-block-10.mp4": ("p1-block-10", "id", True), "p1-block-101.m4v": ("p1-block-101", "id", True),
                                "IMG_7.mov": ("p1-spoon-01", "record", True), "IMG_8.MP4": ("p1-spoon-02", "time", False), "IMG_9.mp4": (None, None, False), "broken.mp4": (None, None, False)})
        self.assertEqual(z["trials_without_film"], ["p1-block-11", "p1-spoon-03", "p1-spoon-04"])
        self.assertEqual(z["counts"], dict(trials=8, with_film=4, to_confirm=1, without_film=3, films=6, films_without_trial=1, unreadable=1, trials_with_several_films=0))
        self.assertEqual(z["other_files"], ["card.HEIC"])
        one = next(f for f in z["films"] if f["file"] == "P1 block_01.MOV")
        self.assertEqual((one["sha256"], one["seconds"], one["notes"]), (before["P1 block_01.MOV"][1], 3., []))
        for text in ("4 of 8 real trials have a film for certain, 1 have one to confirm, 3 have none", "phone empty", "not one uncut take", "TO CONFIRM: IMG_8.MP4 -> p1-spoon-02, by the clock alone",
                     "python -m film confirm 'IMG_8.MP4' p1-spoon-02"):
            self.assertIn(text, said)
        with self.assertRaisesRegex(SystemExit, "does not go into"):
            match.main(self.films, [self.tries], self.films / "index.json")

    def test_a_name_that_the_time_contradicts_is_no_proof(self):
        trial(self.tries, "p1-block-01", self.at(0))
        trial(self.tries, "p1-block-02", self.at(10))
        film(self.films / "p1-block-01.mp4", 3, at="2027-01-02T12:10:00Z")          # the wrong card, or a wrong name: recorded over the second trial
        film(self.films / "p1-block-02.mp4", 3, at="2027-01-02T14:10:00Z")
        film(self.films / "p1-block-07.mp4", 3, at="2027-01-02T16:00:00Z")          # no such trial
        z, said = self.main()
        self.assertEqual([(f["trial"], f["tied_by"], f["sure"]) for f in z["films"]], [("p1-block-01", "id", False), ("p1-block-02", "id", False), (None, None, False)])
        self.assertEqual((z["counts"]["with_film"], z["counts"]["to_confirm"]), (0, 2))
        for text in ("its name says p1-block-01, but it was recorded 10 min after that trial, during p1-block-02", "its name says p1-block-02, but it was recorded 2.0 h after that trial",
                     "p1-block-07.mp4: its name holds p1-block-07, and there is no such trial", "python -m film confirm 'p1-block-01.mp4' p1-block-01 (or p1-block-02, if the card says that)"):
            self.assertIn(text, said)
        film(self.films / "p1-block-07.mp4", 3)                                     # the file says no time, for example after a messenger sent it
        film(self.films / "p1-block-01.mp4", 3)
        z = self.index()
        self.assertEqual([f["sure"] for f in z["films"]], [False] * 3)
        self.assertIn("does not say when it was recorded", z["films"][0]["notes"][0])

    def test_a_guess_by_time_is_confirmed_by_the_owner_and_stands_in_the_index(self):
        trial(self.tries, "p1-cup-01", self.at(0))
        trial(self.tries, "p1-cup-02", self.at(20))
        path = film(self.films / "IMG_1.mp4", 3, at="2027-01-02T12:00:00Z")
        before = shoot.sha(path), path.stat().st_mtime_ns
        z, _ = self.main()
        self.assertEqual((z["counts"]["with_film"], z["counts"]["to_confirm"], z["films"][0]["tied_by"]), (0, 1, "time"))
        with self.assertRaisesRegex(SystemExit, "guess"):
            match.certain(path, self.tries / "p1-cup-01.jsonl")
        with self.assertRaises(SystemExit):
            self.main("IMG_1.mp4", "p1-cup-01", answer="")                          # anything but yes
        self.assertEqual(json.loads((self.d / "real.json").read_text())["confirmed"], [])
        for bad in (("IMG_9.mp4", "p1-cup-01"), ("IMG_1.mp4", "p1-cup-09")):
            with self.assertRaises(SystemExit):
                self.main(*bad)
        z, _ = self.main("IMG_1.mp4", "p1-cup-01")
        self.assertEqual((z["counts"]["with_film"], z["films"][0]["tied_by"], z["films"][0]["sure"], z["confirmed"][0]["trial"]), (1, "confirmed", True, "p1-cup-01"))
        self.assertEqual((shoot.sha(path), path.stat().st_mtime_ns, os.listdir(self.films)), (*before, ["IMG_1.mp4"]))
        self.assertEqual(match.certain(path, self.tries / "p1-cup-01.jsonl")[1]["trial"], "p1-cup-01")
        z, _ = self.main()                                                          # and it stays
        self.assertEqual((z["counts"]["with_film"], len(z["confirmed"])), (1, 1))
        path.rename(self.films / "other.mp4")                                       # the owner may rename: the decision follows the content
        self.assertEqual(self.main()[0]["films"][0]["tied_by"], "confirmed")
        z, _ = self.main("other.mp4", "none")                                       # and may take it back: the last word counts
        self.assertEqual((z["films"][0]["trial"], z["counts"]["with_film"], z["counts"]["to_confirm"]), (None, 0, 0))
        (self.d / "real.json").write_text("{ cut off")
        with self.assertRaisesRegex(SystemExit, "decisions"):                       # an index that cannot be read is not written over
            self.main()
        self.assertEqual((self.d / "real.json").read_text(), "{ cut off")

    def test_a_confirmation_does_not_pass_to_another_trial_of_that_name(self):
        trial(self.tries, "p1-cup-01", self.at(0))
        film(self.films / "IMG_1.mp4", 3, at="2027-01-02T12:00:00Z")
        self.main("IMG_1.mp4", "p1-cup-01")
        for p in self.tries.iterdir():
            p.unlink()
        trial(self.tries, "p1-cup-01", self.at(300))
        z, said = self.main()
        self.assertEqual((z["counts"]["with_film"], z["films"][0]["sure"]), (0, False))
        self.assertIn("confirm it again", said)

    def test_time_decides_only_when_it_is_clear(self):
        trial(self.tries, "p1-cup-01", self.at(0))
        trial(self.tries, "p1-cup-02", self.at(1))
        long = film(self.films / "a.mp4", 90, at="2027-01-02T11:59:58Z")            # over both trials
        z = self.index()
        self.assertEqual((z["films"][0]["trial"], len(z["films"][0]["notes"])), (None, 2))
        long.unlink()
        film(self.films / "b.mp4", 3, at="2027-01-02T12:00:00Z")
        film(self.films / "c.mp4", 3, at="2027-01-02T12:00:01Z")                    # two films of one trial
        z = self.index()
        self.assertEqual([f["trial"] for f in z["films"]], [None, None])

    def test_a_film_without_a_picture_is_no_film(self):
        for n in (1, 2, 3, 4):
            trial(self.tries, f"p1-cup-0{n}", self.at(n))
        whole = film(self.films / "p1-cup-01.mp4", 3, at="2027-01-02T12:01:00Z")
        (self.films / "p1-cup-02.mp4").write_bytes(whole.read_bytes()[:2000])       # the copy broke off
        (self.films / "p1-cup-03.mp4").write_bytes(b"")
        (self.films / "p1-cup-04.MOV").write_text("no film")
        z, said = self.main()
        self.assertEqual([f["readable"] for f in z["films"]], [True, False, False, False])
        self.assertEqual(z["counts"], dict(trials=4, with_film=1, to_confirm=0, without_film=3, films=1, films_without_trial=0, unreadable=3, trials_with_several_films=0))
        self.assertEqual(z["trials_without_film"], ["p1-cup-02", "p1-cup-03", "p1-cup-04"])
        self.assertIn("does not count as a film", said)
        with self.assertRaises(SystemExit):
            self.main("p1-cup-02.mp4", "p1-cup-02")                                 # nor can it be confirmed

    def test_a_line_that_was_cut_off_costs_no_other_trial(self):
        for n in (1, 2, 3):
            trial(self.tries, f"p1-cup-0{n}", self.at(n))
        rows = (self.tries / "tries.jsonl").read_text().splitlines()
        for text, there in (("\n".join(rows[:2]) + "\n" + rows[2][:150], {"p1-cup-01", "p1-cup-02"}), (rows[0] + "\n" + rows[1][:150] + "\n" + rows[2] + "\n", {"p1-cup-01", "p1-cup-03"}),
                            (rows[0] + "\n" + rows[1][:150] + rows[2] + "\n", {"p1-cup-01", "p1-cup-03"}), ("null\n[]\n" + "\n".join(rows) + "\n", {"p1-cup-01", "p1-cup-02", "p1-cup-03"})):
            (self.tries / "tries.jsonl").write_text(text)
            z, said = self.main()
            self.assertEqual({t["trial"] for t in z["trials"] if t["has_result"]}, there)
            self.assertEqual(len(z["trials"]), 3)                                   # the log is there all the same
            self.assertEqual(len(z["damaged_lines"]), 2 if text[0] == "n" else 1)
            self.assertIn("cut off or damaged", said)

    def test_every_format_of_a_phone_is_listed_and_portrait_is_reported(self):
        for name in ("a.3gp", "b.MTS", "c.hevc", "d.mov", "e.mkv"):
            film(self.films / name, 1)
        film(self.films / "tall.mp4", 1, size=(48, 64))
        flat = film(self.films / "flat.mp4", 1)
        subprocess.run([clip.ff.get_ffmpeg_exe(), "-loglevel", "error", "-display_rotation", "90", "-i", str(flat), "-c", "copy", str(self.films / "turned.mp4")], check=True)
        intact = film(self.films / "long.MTS", 6)                                   # its only whole picture is the first: its last second cannot be entered
        self.assertFalse(clip.opens(intact, 5.))
        for name, codec in (("cut.mkv", []), ("cut.mp4", ["-movflags", "+faststart"])):
            film(self.films / f"whole-{name}", 8)
            subprocess.run([clip.ff.get_ffmpeg_exe(), "-loglevel", "error", "-i", str(self.films / f"whole-{name}"), "-c", "copy", *codec, str(self.films / name)], check=True)
            (self.films / name).write_bytes((self.films / name).read_bytes()[:int(.8 * (self.films / name).stat().st_size)])
            (self.films / f"whole-{name}").unlink()
        z = self.index()
        self.assertEqual([f["file"] for f in z["films"] if any("breaks off" in n for n in f["notes"])], ["cut.mkv", "cut.mp4"])
        for name in ("long.MTS", "cut.mkv", "cut.mp4"):
            (self.films / name).unlink()
        z = self.index()
        self.assertEqual((z["counts"]["films"], z["other_files"]), (8, []))
        self.assertEqual([f["file"] for f in z["films"] if any("portrait" in n for n in f["notes"])], ["tall.mp4", "turned.mp4"])

    def test_a_log_that_was_set_aside_is_a_trial(self):
        trial(self.tries, "p1-cup-01", self.at(0), result=False)
        (self.tries / "p1-cup-01.jsonl").rename(self.tries / "p1-cup-01.1.old")
        trial(self.tries, "p1-cup-01", self.at(5))
        z = match.index(self.films, [self.tries])
        self.assertEqual(z["trials_without_film"], ["p1-cup-01", "p1-cup-01.1"])

    def test_a_repeat_does_not_take_the_film_of_the_try_that_broke_off(self):
        trial(self.tries, "p1-cup-01", self.at(0), result=False)
        (self.tries / "p1-cup-01.jsonl").rename(self.tries / "p1-cup-01.1.old")
        trial(self.tries, "p1-cup-01", self.at(5))
        film(self.films / "p1-cup-01.mp4", 3, at="2027-01-02T12:00:00Z")            # the first try, and the phone numbered the second
        film(self.films / "p1-cup-01 (1).mp4", 3, at="2027-01-02T12:05:00Z")
        z, said = self.main()
        self.assertEqual({f["file"]: (f["trial"], f["sure"]) for f in z["films"]}, {"p1-cup-01 (1).mp4": ("p1-cup-01", True), "p1-cup-01.mp4": ("p1-cup-01.1", False)})
        self.assertIn("its name says p1-cup-01, an id that several tries have, and it was recorded during p1-cup-01.1", said)
        self.assertIn("python -m film confirm 'p1-cup-01.mp4' p1-cup-01.1\n", said)               # the command names the try that the film shows
        self.assertNotIn("python -m film confirm 'p1-cup-01.mp4' p1-cup-01\n", said)
        with contextlib.redirect_stdout(io.StringIO()):
            asked = []
            match.main(None, [self.tries], None, ("p1-cup-01.mp4", "p1-cup-01.1"), lambda text: (asked.append(text), "yes")[1])
        self.assertIn("does its card say p1-cup-01, and is it the try that began at 2027-01-02T12:00:00+00:00, not p1-cup-01?", asked[0])      # both cards said the same
        z, _ = self.main()
        self.assertEqual((z["counts"]["with_film"], z["trials_without_film"]), (2, []))

    def test_a_clock_an_hour_off_gives_guesses_only(self):
        for n in range(3):
            trial(self.tries, f"p1-cup-0{n}", self.at(60 * n))
            film(self.films / f"IMG_{n}.mp4", 3, at=f"2027-01-02T{13 + n}:00:00Z")
        z, _ = self.main()
        self.assertEqual((z["counts"]["with_film"], z["counts"]["to_confirm"]), (0, 2))

    def test_a_log_that_was_cut_off_still_counts(self):
        trial(self.tries, "p1-cup-01", self.at(0), result=False)
        with open(self.tries / "p1-cup-01.jsonl", "a") as f:
            f.write('{"kind": "cmd", "t": 9')
        (self.tries / "p1-cup-02.jsonl").write_text("")
        z = match.index(self.films, [self.tries])
        self.assertEqual((z["trials_without_film"], z["unread_logs"]), (["p1-cup-01"], [str(self.tries / "p1-cup-02.jsonl")]))
        self.assertIn("by hand", match.report(z))

    def test_nothing_there_yet(self):
        z = match.index(self.films, [])
        self.assertIn("0 of 0 real trials have a film", match.report(z))

    def test_beside_says_what_is_real(self):
        for source, word in (("real", "REAL ARM"), ("mock", "NOT TIED TO A REAL TRIAL")):
            trial(self.tries, f"{source}-block-01", self.at(0), source=source)
            z, seen, pill = beside.facts(self.tries / f"{source}-block-01.jsonl"), [], draw.pill
            if source == "real":
                with self.assertRaisesRegex(ValueError, "Nothing ties"):
                    beside.frame(z, None, np.zeros((beside.HALF[1], beside.HALF[0], 3), np.uint8), 0.)
                z.tied = dict(tied_by="confirmed")
            left = next(clip.frames(film(self.films / f"{source}.mp4", 1), 0., .2, beside.HALF))
            right = np.zeros((beside.HALF[1], beside.HALF[0], 3), np.uint8)
            with patch.object(draw, "pill", lambda *a, **k: (seen.append(a[3]), pill(*a, **k))[1]):
                picture = beside.frame(z, left, right, z.last)
                beside.frame(z, None, right, 0.)                                    # the film was too short
            self.assertEqual(seen, [word, "SIMULATED"] * 2)
            self.assertEqual((picture.size, z.outcome, z.first, z.last), ((clip.W, clip.H), "finished", 0., 2.))

    def test_real_arm_stands_only_over_the_film_of_this_trial(self):
        for n in (1, 2):
            trial(self.tries, f"p1-block-0{n}", self.at(10 * n))
        good, wrong = film(self.films / "p1-block-01.mp4", 3, at="2027-01-02T12:10:00Z"), film(self.films / "p1-block-02.mp4", 3, at="2027-01-02T12:10:01Z")
        holiday = film(self.d / "holiday.mp4", 4, at="2027-01-02T12:10:00Z")
        with self.assertRaisesRegex(SystemExit, "film match first"):
            match.certain(good, self.tries / "p1-block-01.jsonl")
        self.main()
        self.assertEqual(match.certain(good, self.tries / "p1-block-01.jsonl")[0]["tied_by"], "id")
        (self.films / "p1-block-01 b.mp4").symlink_to(holiday)
        for path, n, why in ((good, 2, "tied to p1-block-01"), (wrong, 2, "only a guess"), (holiday, 1, "does not lie in"), (self.films / "p1-block-01 b.mp4", 1, "does not lie in")):
            with self.assertRaisesRegex(SystemExit, why):
                match.certain(path, self.tries / f"p1-block-0{n}.jsonl")
        self.main()
        z = self.index()                                                            # nor does a link in that folder count as a film
        self.assertEqual((z["counts"]["films"], [n.split(" (")[0] for n in z["other_files"]]), (2, ["p1-block-01 b.mp4"]))
        with patch.object(beside, "SIM", self.d), patch.object(beside, "folder", lambda log: self.fail("went on without a tie")):
            with self.assertRaisesRegex(SystemExit, "does not lie in"):             # and the command asks for it
                beside.main(SimpleNamespace(film=holiday, log=self.tries / "p1-block-01.jsonl", root=ROOT, start=0., name=None))

    def test_another_folder_never_gets_into_the_index_of_the_real_films(self):
        """match --films ELSEWHERE had replaced the owner's index, and REAL ARM then stood over a colour pattern."""
        trial(self.tries, "p1-block-01", self.at(0))
        good, away, mine = film(self.films / "p1-block-01.mp4", 3, at="2027-01-02T12:00:00Z"), self.d / "away", self.d / "real.json"
        away.mkdir()
        pattern = film(away / "p1-block-01.mp4", 4, at="2027-01-02T12:00:00Z")      # name and time of the trial, but no film of it
        (self.d / "door").symlink_to(away), (self.d / "other.json").symlink_to(mine)
        run = lambda *a: contextlib.redirect_stdout(io.StringIO()).__enter__() and match.main(*a)
        for there in (False, True):                                                 # before the owner has an index, and after
            if there:
                self.main()
            before = mine.read_bytes() if there else None
            for a in ((away, [self.tries]), (self.d / "door", [self.tries]), (away, [self.tries], mine), (away, [self.tries], self.d / "away" / ".." / "real.json"), (away, [self.tries], self.d / "other.json"),
                      (away, [self.tries], package.WORK / "films" / "real.json")):
                with self.assertRaisesRegex(SystemExit, "Name another file with --out"):
                    match.main(*a)
            said = subprocess.run([sys.executable, "-W", "ignore", "-m", "film", "match", "--films", str(away), "--tries", str(self.tries)], cwd=ROOT, env=dict(os.environ, FILM_HOME=str(self.d)), capture_output=True, text=True)
            self.assertNotEqual(said.returncode, 0)
            self.assertIn("--out", said.stderr)
            self.assertEqual(mine.read_bytes() if mine.exists() else None, before)
        with contextlib.redirect_stdout(io.StringIO()):
            match.main(away, [self.tries], self.d / "away.json")                    # an index of its own is fine
            match.main(away, [self.tries], self.d / "away.json")
            with self.assertRaisesRegex(SystemExit, "is the index of"):             # and just as safe from others
                match.main(self.films, [self.tries], self.d / "away.json")
        (self.d / "note.json").write_text("{}")
        with self.assertRaisesRegex(SystemExit, "no index of films"):
            match.main(away, [self.tries], self.d / "note.json")
        self.assertTrue(json.loads((self.d / "away.json").read_text())["films"][0]["sure"])
        log = self.tries / "p1-block-01.jsonl"
        with self.assertRaisesRegex(SystemExit, "does not lie in"):
            match.certain(pattern, log)
        self.assertEqual(match.certain(good, log)[1]["trial"], "p1-block-01")
        mine.write_bytes((self.d / "away.json").read_bytes())                       # an index of another folder put there by hand
        for path, why in ((pattern, "does not lie in"), (good, "is the index of")):
            with self.assertRaisesRegex(SystemExit, why):
                match.certain(path, log)
            with patch.object(beside, "folder", lambda log: self.fail("went on")), self.assertRaises(SystemExit):
                beside.main(SimpleNamespace(film=path, log=log, root=ROOT, start=0., name=None))

    def test_names_that_are_one_trial_off_have_to_be_confirmed(self):
        """Trials that follow each other quickly: every film carries the name of the trial before. The other reading of its time stamp fits that one."""
        for n in range(5):
            trial(self.tries, f"p1-block-0{n}", self.noon + datetime.timedelta(seconds=70 * n), seconds=18.)
        for n in range(1, 5):
            film(self.films / f"p1-block-0{n - 1}.mp4", 55, at=(self.noon + datetime.timedelta(seconds=70 * n - 20)).isoformat())
        z, said = self.main()
        self.assertEqual((z["counts"]["with_film"], z["counts"]["to_confirm"]), (0, 4))
        self.assertIn("its name says p1-block-00, but its time also fits p1-block-01: the card in the film decides", said)
        self.assertIn("python -m film confirm 'p1-block-00.mp4' p1-block-00 (or p1-block-01, if the card says that)", said)
        with self.assertRaisesRegex(SystemExit, "only a guess"):
            match.certain(self.films / "p1-block-00.mp4", self.tries / "p1-block-00.jsonl")
        # Whatever the pace, the length of the film and the end that the phone stamps: a wrong name is never certain, and a right one is when the trials lie apart
        s = lambda x: datetime.timedelta(seconds=x)
        for gap in range(30, 400, 10):
            known = {f"t-{k}": dict(trial=f"t-{k}", id=f"t-{k}", start=self.noon + s(gap * k), seconds=18., said=None) for k in range(5)}
            for lead, tail in ((2, 1), (20, 17), (25, 120)):
                for end in (0, lead + 18 + tail):
                    films = lambda off: match.tie([dict(file=f"t-{k - off}.mp4", sha256=str(k), seconds=lead + 18. + tail, recorded=self.noon + s(gap * k - lead + end), readable=True, trial=None, tied_by=None, sure=False,
                                                        notes=[]) for k in range(1, 5)], known)
                    self.assertFalse([f["file"] for f in films(1) if f["sure"]], (gap, lead, tail, end))
                    if gap > 2 * (lead + 18 + tail) + 20:
                        self.assertTrue(all(f["sure"] for f in films(0)), (gap, lead, tail, end))

    def beside(self, path, log, name=None):
        """The command, up to the point where it would ask for the replay."""
        with patch.object(beside, "SIM", self.d), patch.object(beside, "folder", side_effect=RuntimeError("went on")):
            beside.main(SimpleNamespace(film=path, log=log, root=ROOT, start=0., name=name))

    def test_a_film_that_may_show_a_real_trial_goes_beside_no_mock_log(self):
        """Two real films had come out as TEST FILM: one that was not in the owner's folder yet, and a cut copy that still had its time. And nobody had checked that the others were made up."""
        trial(self.tries, "p1-block-02", self.at(0), seconds=20., film="IMG_0815.MOV")
        trial(self.d / "other", "m-block-00", self.at(60), source="mock", result=False)
        trial(self.d / "other", "rehearsal-block-03", self.at(90), source="mock")
        log = self.d / "other" / "m-block-00.jsonl"
        noon = lambda s: (self.noon + datetime.timedelta(seconds=s)).isoformat()
        cases = (("p1-block-02.mp4", None, "its name holds p1-block-02, the id of a real trial"), ("copy of P1 block 02 (1).mp4", None, "its name holds"), ("img_0815.mov", None, "names a film of this name"),
                 ("cut.mp4", noon(5), "it was recorded during p1-block-02, by its own time"), ("ends.mp4", noon(25), "it was recorded during"), ("p1-block-02b.mp4", None, None), ("p1-block-021.mp4", None, None),
                 ("later.mp4", noon(300), None), ("rehearsal-block-03.mp4", noon(5400), None), ("bare.mp4", None, None))
        for known in ("log", "index"):                                              # by the logs in the worktrees, and by the index when these are gone
            if known == "index":
                film(self.films / "p1-block-02.mp4", 25, at=noon(0))
                self.main()
                (self.films / "p1-block-02.mp4").unlink()
            with patch.object(match, "folders", lambda: [self.tries, self.d / "other"] if known == "log" else []):
                for name, at, why in cases:
                    path = film(self.d / name, 3, at=at)
                    with self.subTest(name, known=known), self.assertRaisesRegex(*((SystemExit, f"may show a real trial, because .*{why}") if why else (RuntimeError, "went on"))):
                        self.beside(path, log)
                    if why:                                                         # nor under another name through a link
                        (self.d / "x.mp4").unlink(missing_ok=True), (self.d / "x.mp4").symlink_to(path)
                        with self.assertRaisesRegex(SystemExit, "may show a real trial"):
                            self.beside(self.d / "x.mp4", log)
        picture, said = None, []
        z = beside.facts(log)
        with patch("PIL.ImageDraw.ImageDraw.text", autospec=True, side_effect=lambda d, at, text, *b, **k: said.append(text)):
            picture = beside.frame(z, None, np.zeros((beside.HALF[1], beside.HALF[0], 3), np.uint8), z.last)
        self.assertEqual(picture.size, (clip.W, clip.H))
        for x in ("NOT TIED TO A REAL TRIAL", "Nothing says what this film shows: it is no result", "Replay of mock trial m-block-00: block, P1 to P3", "The mock log ends: finished"):
            self.assertIn(x, said)
        self.assertFalse(re.search("test|made up", " ".join(said), re.I))           # nobody has checked that

    def test_a_film_of_the_real_arm_is_never_called_a_test(self):
        """beside had looked at the log alone: a film out of the owner's folder with a log of the mock arm came out as TEST FILM, NOT A REAL TRIAL."""
        trial(self.tries, "p1-block-01", self.at(0))
        for n, source in enumerate(("mock", "sim", "Real", "real ", None)):
            trial(self.d / "other", f"m-block-{n:02d}", self.at(60), source=source, result=False)
        mock_ = self.d / "other" / "m-block-00.jsonl"
        good, holiday = film(self.films / "p1-block-01.mp4", 3, at="2027-01-02T12:00:00Z"), film(self.d / "holiday.mp4", 4)
        self.main()
        (self.films / "sub").mkdir()
        deep = film(self.films / "sub" / "x.mp4", 2)
        (self.d / "link.mp4").symlink_to(good), os.link(good, self.d / "second.mp4"), shutil.copy(good, self.d / "copy.mp4")
        (self.films / "door.mp4").symlink_to(holiday), (self.d / "way").symlink_to(self.films)
        for path in (good, deep, self.d / "link.mp4", self.d / "second.mp4", self.d / "copy.mp4", self.films / "door.mp4", self.d / "way" / "p1-block-01.mp4", self.d / "other" / ".." / "real" / "p1-block-01.mp4"):
            for log in sorted((self.d / "other").glob("*.jsonl")):
                with self.assertRaisesRegex(SystemExit, "is a film of the real arm, because", msg=(path, log)):
                    self.beside(path, log)
        with patch.object(match, "REAL", self.d / "elsewhere"), patch.object(match, "WORK", self.d / "w"):
            (self.d / "w" / "films").mkdir(parents=True), self.films.rename(self.d / "w" / "films" / "real")               # FILM_HOME names another folder: the owner's counts all the same
            with self.assertRaisesRegex(SystemExit, "it lies in"):
                self.beside(self.d / "w" / "films" / "real" / "sub" / "x.mp4", mock_)
        (self.d / "w" / "films" / "real").rename(self.films)
        good.rename(self.d / "gone.mp4")                                            # moved out of the folder: the index still knows it
        (self.d / "second.mp4").unlink(), (self.d / "copy.mp4").unlink(), (self.films / "door.mp4").unlink()
        with self.assertRaisesRegex(SystemExit, "in the index"):
            self.beside(self.d / "gone.mp4", mock_)
        for log in sorted((self.d / "other").glob("*.jsonl")):                      # any other film: a test beside a log of the mock arm, and nothing beside one that is neither
            with self.assertRaisesRegex(*(RuntimeError, "went on") if log == mock_ else (SystemExit, "neither real nor mock"), msg=log):
                self.beside(holiday, log)
        with self.assertRaisesRegex(SystemExit, "does not lie in"):
            self.beside(holiday, self.tries / "p1-block-01.jsonl")

    def test_a_mock_or_a_rehearsal_never_gets_the_label_real(self):
        trial(self.tries, "rehearsal-block-01", self.at(0), source="mock")          # as arm.run rehearse writes it
        mine = film(self.films / "rehearsal-block-01.mp4", 3, at="2027-01-02T12:00:00Z")
        z, said = self.main()
        self.assertEqual((z["counts"]["trials"], z["films"][0]["trial"], z["films"][0]["sure"]), (0, None, False))
        with self.assertRaisesRegex(SystemExit, "film of the real arm"):            # nobody knows what it is, so it gets no label at all
            self.beside(mine, self.tries / "rehearsal-block-01.jsonl")
        mine.unlink()
        for n, (rec, log) in enumerate((("mock", "real"), ("real", "mock"), ("real", None), ("sim", "real")), 1):          # record and log contradict each other: no trial, and it is said
            trial(self.tries, f"p1-block-0{n}", self.at(10 * n), source=log)
            rows = [json.loads(x) for x in (self.tries / "tries.jsonl").read_text().splitlines()]
            (self.tries / "tries.jsonl").write_text("".join(json.dumps(r) + "\n" for r in [*rows[:-1], dict(rows[-1], source=rec)]))
            path = film(self.films / f"p1-block-0{n}.mp4", 3, at=self.at(10 * n).isoformat())
            z, said = self.main()
            self.assertEqual((z["counts"]["trials"], [f["trial"] for f in z["films"]]), (0, [None] * n))
            self.assertIn(f"p1-block-0{n} is not counted as a real trial, because its record says {rec!r} and its log says {log!r}", said)
            with self.assertRaises(SystemExit):
                self.beside(path, self.tries / f"p1-block-0{n}.jsonl")
        trial(self.tries, "p1-block-07", self.at(100), result=False)                # the index was made before the record said mock
        path = film(self.films / "p1-block-07.mp4", 3, at=self.at(100).isoformat())
        self.main()
        self.assertEqual(match.certain(path, self.tries / "p1-block-07.jsonl")[1]["trial"], "p1-block-07")
        r = json.loads((self.tries / "tries.jsonl").read_text().splitlines()[-1])
        with open(self.tries / "tries.jsonl", "a") as f:
            f.write(json.dumps(dict(r, source="mock", request=dict(r["request"], index=7))) + "\n")
        with self.assertRaisesRegex(SystemExit, "not the log of a real trial today"):
            self.beside(path, self.tries / "p1-block-07.jsonl")

    def test_a_name_that_says_mock_or_another_trial_is_no_proof(self):
        trial(self.tries, "p1-block-01", self.at(0), film="p1-block-02.mp4")        # the record names a film whose name says something else
        trial(self.tries, "p1-block-05", self.at(60), film="IMG_5.mp4")
        for name, minute in (("p1-block-02", 0), ("IMG_5", 60)):
            film(self.films / f"{name}.mp4", 3, at=self.at(minute).isoformat())
        self.assertEqual({f["file"]: (f["trial"], f["sure"]) for f in self.index()["films"]}, {"p1-block-02.mp4": ("p1-block-01", False), "IMG_5.mp4": ("p1-block-05", True)})
        for p in self.films.iterdir():
            p.unlink()
        trial(self.tries, "p1-spoon-01", self.at(120))
        for name in ("rehearsal p1-spoon-01", "p1-spoon-01 mock", "rehearsed_p1-spoon-01"):
            path = film(self.films / f"{name}.mp4", 3, at=self.at(120).isoformat())
            f = self.index()["films"][0]
            self.assertEqual((f["trial"], f["sure"]), ("p1-spoon-01", False), name)
            self.assertIn("so it may show no real trial", " ".join(f["notes"]))
            path.unlink()

    def test_a_whole_film_beside_its_replay(self):
        """The arm's picture is made up here; film/replay.py arm was tried by hand on a log of the mock arm."""
        trial(self.tries, "mock-block-01", self.at(0), source="mock", seconds=1.)
        log, phone = self.tries / "mock-block-01.jsonl", film(self.d / "phone.MOV", 3)

        class Arm:
            said = dict(replay=dict(worked=True))

            def __init__(self, *a):
                self.r = SimpleNamespace(close=lambda: None)

            def picture(self, t):
                return np.full((beside.HALF[1], beside.HALF[0], 3), 90, np.uint8)
        a = SimpleNamespace(film=phone, log=log, root=ROOT, start=.5, name=None)
        with patch.object(beside, "SIM", self.d), patch.object(clip, "SIM", self.d), patch.object(beside, "Arm", Arm), patch("film.board.drawing", lambda names: contextlib.nullcontext()):
            beside.folder(log).mkdir(parents=True)
            (beside.folder(log) / "take.json").write_text("{}")
            with contextlib.redirect_stdout(io.StringIO()):
                beside.main(a)
            with self.assertRaisesRegex(SystemExit, "does not lie in it"):
                beside.main(SimpleNamespace(**dict(vars(a), start=5.)))
            for name in ("real", "real-block-01", "the Real arm", "beside_real"):
                with self.assertRaisesRegex(SystemExit, "does not say real"):
                    beside.main(SimpleNamespace(**dict(vars(a), name=name)))
        note = json.loads((self.d / "beside-mock-block-01.json").read_text())
        with patch.object(check, "SIM", self.d), patch.object(check, "load", lambda p: {}):
            self.assertEqual(check.pair(note), ([], []))
            self.assertEqual(check.pair(dict(note, real=True))[1], ["its left half says 'what nobody had checked', and today that is 'NOT TIED TO A REAL TRIAL'"])
            self.assertEqual(check.pair(dict(note, real=True, label="REAL ARM"))[1], ["its left half says 'REAL ARM', and today that is 'NOT TIED TO A REAL TRIAL'"])
            self.assertEqual(len(check.pair({k: v for k, v in note.items() if k != "label"})[1]), 1)      # drawn when it said TEST FILM
            shutil.copy(phone, self.films / "p1-block-01.MOV")                      # the owner puts that very film among the real ones
            self.assertIn("is a film of the real arm", check.pair(note)[1][0])
            (self.films / "p1-block-01.MOV").unlink()
        self.assertEqual((note["real"], note["simulated"], note["right_half_simulated"]), (False, True, True))
        self.assertAlmostEqual(note["seconds"], 4., delta=.1)               # 1 s of trial and 3 s of the last picture
        self.assertEqual(note["film"]["sha256"], shoot.sha(phone))


if __name__ == "__main__":
    unittest.main()
