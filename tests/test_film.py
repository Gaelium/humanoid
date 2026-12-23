"""Films: the replay must be the scored run, rules come before pictures, every frame says simulated, words agree with the record, real films
find their trials and are never written over. One second of physics, twice, and films of a few pictures made up here. No GPU."""
import ast
import contextlib
import copy
import datetime
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
from PIL import Image
import numpy as np

import control
import film as package
from film import beside, board, clip, draw, match, pick, proof, reel, replay as again, shoot, view, words
from rig import g7 as sim, record
from robot.home import state_hash
from score import conditions, controllers, leaks, replay, sets
from tests.test_score_verdict import run as made

ROOT = Path(__file__).resolve().parents[1]
UTC = datetime.timezone.utc


def film(path, seconds=1., at=None, size=(64, 48)):
    """A made-up film: a grey that changes."""
    out = clip.ff.write_frames(str(path), size, fps=10, codec="libx265" if path.suffix.lower() == ".hevc" else "libx264", quality=None, macro_block_size=2,
                               output_params=["-loglevel", "error"] + (["-x265-params", "log-level=none"] if path.suffix.lower() == ".hevc" else []) + (["-metadata", f"creation_time={at}"] if at else []))
    out.send(None)
    for n in range(round(10 * seconds)):
        out.send(np.full((size[1], size[0], 3), 20 * n % 250, np.uint8).tobytes())
    out.close()
    return path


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
            for name in ("job.json", "said.json", "model.mjb", "take.npz"):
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
        self.assertTrue(self.job(lambda r: (r.update(plan_s=9., sim_s=9.), r["metrics"].update(order=3)))[0]["same_final_state"])      # clocks may differ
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


class Hidden(unittest.TestCase):
    def test_no_controller_can_import_films(self):
        self.assertNotIn("film", replay.OPEN)
        with tempfile.TemporaryDirectory() as d:                # the folder in which score/replay.py runs a controller again
            for name in replay.OPEN:
                os.symlink(ROOT / name, Path(d) / name)
            said = subprocess.run([sys.executable, "-I", "-B", "-c", f"import sys; sys.path.insert(0, {d!r}); import control; import film"], cwd=d, capture_output=True, text=True)
        self.assertIn("No module named 'film'", said.stderr)
        self.assertIn("Observer", leaks.FORBIDDEN)
        self.assertEqual(again.Observer.__name__, "Observer")   # so a controller that holds it is refused

    def test_nothing_on_the_robot_side_uses_films(self):
        for name in (*replay.OPEN, "score"):
            for path in (ROOT / name).glob("*.py"):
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

    def test_the_plan(self):
        plan = pick.shots()
        for name, c in plan["clips"].items():
            self.assertIn(c["kind"], ("single", "pair", "grid", "arm"), name)
            self.assertLessEqual({*c["of"]}, {*plan["who"]}, name)
        for part in plan["reel"]["parts"]:
            self.assertTrue(part["clip"] in plan["clips"], part)
        for who in plan["who"].values():                        # until the lead says that it was reproduced
            if who.get("batch") == "base02":
                self.assertEqual(who["label"], "baseline, not yet checked")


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
                    draw.header(d, words.TASKS[task], f"{words.room(r).capitalize()}, camera controller, {words.errors(r['condition'], True)}, baseline, not yet checked", "picture stopped", "12.3 s of 45.6 s")
                    draw.side(d, r, None)
        self.assertEqual({*seen}, {"SIMULATED"})
        self.assertEqual(len(seen), len(words.TASKS) * len(conditions.CONDITIONS))
        with self.assertRaisesRegex(ValueError, "No room"):
            clip.put(d, 0, 0, "word " * 200, 40, width=600)

    def test_words(self):
        self.assertEqual(words.hit("blpad", "surface", [], "mug"), ("The right fingers hit the table", "hit the table"))
        self.assertEqual(words.hit("upper_unit", "aupper", [], "mug")[0], "The left upper arm hit the wall cabinet")
        self.assertEqual([words.hit("alpad", g, [], t)[1] for g, t in (("surface", "shelf"), ("draining_board", "rack"), ("sill", "drawer"))], ["hit the shelf", "hit the draining board", "hit the cabinet"])
        self.assertIn("extra step", words.phase("+Second look"))
        self.assertEqual(words.reason(made(refusal="no_path"), []), "The robot did not move.")
        self.assertEqual(words.cause(made(refusal="no_path")), "Cause: refusing, it found no safe way")
        for few in ("hit unseen cabinet", "brushed unseen cabinet", "hit the canister", "hit the draining board", "hit the cabinet below", "hit the right upper arm", "did not get a firm grip", "nearly tipped over",
                    "turned the wrong way", "did not stand still", "found no safe way"):
            draw.strip(clip.canvas(size=(372, 222))[1], (372, 222), False, few)
        self.assertEqual(words.told(dict(count=[15, 30])), "15 of 30 requests delivered by this controller with these errors")
        self.assertIn("(baseline, not yet checked)", words.told(dict(count=[15, 30], label="baseline, not yet checked")))

    def take(self, r, touches=(), hands="a", article=("cup",)):
        return dict(record=r, touches=[(t, a, b, [0., 0., 1.]) for t, a, b in touches], about=dict(article=list(article), hands=list(hands), phases=[]), ref=dict(batch="x", index=0), commit="0" * 40)

    def test_a_grip_that_never_was_is_not_called_lost(self):
        for held, event, t, text in ((0., True, 6.7, "The left hand did not get a firm grip on the mug"), (90., True, 6.7, "The left hand did not get a firm grip on the mug"),
                                     (120., False, 8., "The left hand lost its grip on the mug")):
            r = made([("acquire", 6.7)] * event + [("place", 16.)], first_loss=[t, "Lift", ""], acquired_ms=held, end_mm=200.)
            z, = words.moments(self.take(r))
            self.assertEqual((z["text"], z["t"], z["at"]), (text, t, ["a"]))        # and the ring goes to the hand, not to the middle of the mug
        self.assertEqual(words.cause(r), "Cause: carrying, it went wrong between the grip and the release")
        r = made([("acquire", 6.7), ("place", 16.)], first_loss=[6.7, "Lift", "b"], acquired_ms=0., end_mm=200.4, task="bowl")
        z, = words.moments(self.take(r, hands="ab", article=["wall0"]))
        self.assertEqual((z["text"], z["short"], z["at"]), ("The left hand did not get a firm grip on the bowl", "did not get a firm grip", ["a"]))
        self.assertEqual(words.reason(r, [z]), "The left hand did not get a firm grip on the bowl. The bowl ended 200 mm from its goal, 25 mm is allowed.")
        self.assertEqual(words.cause(r), "Cause: gripping, it did not get a firm grip")
        r["metrics"]["first_loss"] = [6.7, "Lift", ""]
        self.assertEqual([words.moments(self.take(r, hands="ab"))[0][k] for k in ("text", "at")], ["The hands did not get a firm grip on the bowl", ["a", "b"]])
        r = made([("place", 16.)], first_loss=[9.1, "Yield", "a"], acquired_ms=120., end_mm=200., task="handoff")        # the second hand loses what it held
        r["metrics"]["observed"]["windows"] = dict(r["metrics"]["observed"]["windows"], share=9.)
        self.assertEqual(words.moments(self.take(r, hands="ab"))[0]["text"], "The right hand lost its grip on the box")

    def test_only_what_is_drawn_is_up_to(self):
        c = conditions.CONDITIONS["firstbuild"].record()
        self.assertEqual(words.errors(c), "errors of a first build: scene shifted by 10 mm, 6 mm higher, joints off by up to 0.3 degrees, slack 0.9 degrees, grip friction at 70%")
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

    def test_a_part_the_camera_missed_is_named_however_short_the_contact(self):
        """Request 6 of base02, camera: the forearm brushes the wall cabinet for 10 ms at most, then the robot nearly tips over."""
        r = made([("tip", 5.885)], interference=["abeltcase", "upper_unit"], unseen=["upper_unit"], pose=dict(meets=True), task="scrubber", end_mm=2.3)
        self.assertEqual(r["cause"], "seeing")
        z = words.moments(self.take(r, [(5.82, "abeltcase", "upper_unit"), (5.825, "abeltcase", "upper_unit"), (5.835, "abeltcase", "upper_unit")]))
        self.assertEqual([(x["t"], x["text"], x["at"], x["missed"]) for x in z], [(5.82, "The left forearm brushed the wall cabinet, which the camera had missed", [[0., 0., 1.]], "wall cabinet"),
                                                                                    (5.885, "The robot came close to tipping over", [], "")])
        self.assertEqual(words.reason(r, z), "The left forearm brushed the wall cabinet, which the camera had missed. The robot came close to tipping over. The end state is right, but that alone counts as a failure.")
        self.assertEqual((words.cause(r), words.short(r, z)), ("Cause: seeing, the camera had missed the wall cabinet", "brushed unseen cabinet"))
        hard = made([("collision", 5.83)], interference=["abeltcase", "upper_unit"], unseen=["upper_unit"], pose=dict(meets=True))
        z = words.moments(self.take(hard, [(5.6, "abeltcase", "upper_unit"), *((5.835 + .005 * n, "abeltcase", "upper_unit") for n in range(5))]))
        self.assertEqual([x["text"] for x in z], ["The left forearm hit the wall cabinet, which the camera had missed"])      # brushed and hit: one event
        fine = made(interference=["aupper", "side_return"], end_mm=5.)
        z = words.moments(self.take(fine, [(5.6, "aupper", "side_return")]))
        self.assertEqual(([x["bad"] for x in z], words.reason(fine, z)), ([False], "No collision, no drop, and nothing was pressed too hard. The mug ended 5 mm from its goal, 25 mm is allowed. "
                                                                                   "The left upper arm brushed the side panel, too briefly to count."))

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
            card = draw.last_card(type("T", (dict,), dict(moments=[]))(z), dict(count=[1, 2], label="baseline, not yet checked"))
            self.assertIn(want, " ".join(row[0] for row in card))
            self.assertIn("(baseline, not yet checked)", " ".join(row[0] for row in card))
            draw.card(Image.new("RGB", (clip.W, clip.H)), card, r["delivered_with_touch"])
        for why in record.CAUSES[1:]:
            self.assertTrue(why == "seeing" or words.STAGES[why])
        off = dict(meets=False, xy_mm=131.03, dz_mm=.3, width_error_mm=-16.4, size_error_mm=[-16.4, -16.4, -7.1], angle_deg=21.8)
        self.assertEqual(words.cause(made([("place", 16.)], pose=off, end_mm=90.)), "Cause: seeing, the camera placed the mug 131 mm away from where it was")
        self.assertIn("width of the mug wrong by 16 mm", words.cause(made([("place", 16.)], pose=dict(off, xy_mm=2.), end_mm=90.)))

    def test_the_checker_knows_a_wrong_sentence(self):
        """film/proof.py must not say yes to everything: each of these is wrong in one place."""
        r = made([("collision", 8.85), ("acquire", 6.7), ("place", 16.)], interference=["blpad", "surface"], end_mm=200.4, task="bowl", first_loss=[6.7, "Lift", "a"], acquired_ms=0.)
        r["metrics"]["observed"]["touches"] = [dict(start=8.84, end=9.3, hand="b", peak_N=6.34, deliberate=False, geom="blpad"), dict(start=8.87, end=9.3, hand="a", peak_N=9.03, deliberate=False, geom="alpad")]
        r["cause"], r["metrics"]["observed"]["windows"], r["metrics"]["first_loss"][0] = "reaching", dict(grip=9., take=9.5, share=None, release=12., stop=16.), 9.5
        z = proof.Run(r, dict(contacts=[[8.855, 9.3, "blpad", "surface", [0, 0, 0]], [8.875, 9.3, "alpad", "surface", [0, 0, 0]]], about=dict(hands=["a", "b"], article=["wall0"])))
        right = ("The right fingers hit the table with up to 6 N", "The right hand did not get a firm grip on the bowl", "The bowl ended 200 mm from its goal, 25 mm is allowed", "Cause: reaching, it went wrong before the hand closed")
        wrong = ("The right fingers hit the table with up to 9 N", "The right fingers hit the table", "The right hand hit the table with up to 6 N", "The right fingers hit the wall cabinet", "The right fingers hit the table, which the camera had missed",
                 "The right hand lost its grip on the bowl", "The left hand did not get a firm grip on the bowl", "The bowl ended 199 mm from its goal, 25 mm is allowed", "The mug ended 200 mm from its goal, 25 mm is allowed",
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
        for text in ("The bowl ended 12 degrees off its direction, 10 is allowed", "The hand did not let go", "The hand wiped 119.7 mm, at least 120 mm is wanted and pressed with 30.4 N, 30 N is allowed", "camera: works from one camera picture + feel",
                     "Cause: seeing, the camera judged the direction of the mug wrong by 21 degrees"):
            self.assertIn(text, said)

    def test_no_clip_with_a_sentence_that_its_record_does_not_bear_out(self):
        r = made([("acquire", 6.7), ("place", 16.)], first_loss=[6.7, "Lift", ""], acquired_ms=0., end_mm=200.)
        take, ref = self.take(r), dict(count=[1, 2], batch="x", controller="known", options={}, index=0, condition="none")
        self.assertEqual(proof.clip(take, ref), [])
        a = SimpleNamespace(do="draw", clip=None, run=["x/known/0/none"], name="x", speed=1., stills=None)
        with patch.object(words, "never_held", lambda *_: False):                   # the words of before: "lost its grip"
            self.assertTrue(any("lost its grip" in x for x in proof.clip(take, ref)))
            with patch.object(draw, "Take", lambda *_: take), patch.object(shoot, "parse", lambda x: dict(ref)), patch.object(shoot, "folder", lambda r: Path("/nowhere")), \
                    patch.object(pick, "runs", lambda *_: []), patch.object(pick, "count", lambda *_: [1, 2]), self.assertRaisesRegex(SystemExit, "does not bear out"):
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
            t, grip = np.array([0., 1.]), 0.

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
            for more, camera, label in ((cut, cut[0][2], ["wall cabinet, not seen by the camera"]), ((), hidden, [])):
                one = draw.Eye(take, hidden, *size, more)
                with patch.object(one, "mark", lambda picture, at, text: rings.append(text)):
                    one.picture(.4, one.now(.4)), one.picture(.6, one.now(.6) or event)
                self.assertEqual(([c is camera for c in used], rings), ([True, True], label))
                used.clear(), rings.clear()
            picture = Image.new("RGB", size)
            one.mark(picture, (1200, 400), "wall cabinet, not seen by the camera")       # near the edge the words go to the other side
            self.assertIsNotNone(picture.crop((500, 380, 1100, 420)).getbbox())

    def test_limits_of_the_board(self):
        good = dict(temp=60, free=6000, cpu=50, foreign=[], locked=False)
        look = lambda beside=(), age=0., **z: (w := board.Watch(SimpleNamespace(read=lambda pid: dict(good, **z)), list(beside)), setattr(w, "t0", w.t0 - age), w.look())
        look()
        for bad in (dict(temp=85), dict(free=1300), dict(foreign=[1]), dict(beside=["base02"], age=6.)):
            with self.assertRaises(board.Hot):
                look(**bad)
        look(beside=["base02"], age=3.)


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
                        patch.object(shoot, "folder", lambda r: sim), patch.object(pick, "runs", lambda *_: (_ for _ in ()).throw(pick.Waits())), self.assertRaisesRegex(SystemExit, "no slash"):
                    draw.main(a)
                with self.assertRaisesRegex(SystemExit, "no slash"):
                    trial(d / "tries", "p1-block-09")
                    beside.main(SimpleNamespace(film=film(d / "x.mp4", 1), log=d / "tries" / "p1-block-09.jsonl", root=ROOT, start=0., name="../real/x"))
            self.assertEqual({p.name: p.read_text() for p in real.iterdir()}, {"p1-block-01.mp4": "precious", "p1-block-01.json": "precious"})
        with patch.object(package, "REAL", Path("/nowhere")), self.assertRaises(SystemExit):        # FILM_HOME does not open the owner's folder
            package.safe(package.WORK / "films" / "real" / "x.mp4")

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
            self.assertEqual([(p["clip"], a, b) for p, _, a, b in ready], [("good", 5., 7.)])
            self.assertEqual([n for n, _ in missing], ["hand", "changed", "gone"])
        with tempfile.TemporaryDirectory() as d, patch.object(reel, "SIM", Path(d)), patch.object(clip, "SIM", Path(d)), patch.object(pick, "fixed", lambda: ("0", "1")):
            for name in ("one", "two"):
                with clip.Writer(Path(d) / f"{name}.mp4", (64, 48)) as out:
                    out.put(np.full((48, 64, 3), 90, np.uint8), 60)
                out.note(clip=name, picked=dict(rule=1), event_at=[1.])
            plan = dict(name="r", card_s=.2, least_s=1., most_s=3., parts=[dict(clip="one", title="A", text="B", cut=dict(end=.5)), dict(clip="two", title="C", text="D", cut=dict(event=[.3, .2]))])
            said = io.StringIO()
            with patch.object(pick, "shots", lambda: dict(reel=plan)), contextlib.redirect_stdout(said):
                reel.main()
                note = json.loads((Path(d) / "r.json").read_text())
                self.assertEqual(([p["clip"] for p in note["parts"]], note["missing"], note["seconds"], clip.probe(Path(d) / "r.mp4")["size"]), (["one", "two"], [], 1.4, [1920, 1080]))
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
        for part in pick.shots()["reel"]["parts"]:
            reel.title(part["title"], part["text"])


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
        for text in ("its name says p1-block-01, but it was recorded 10 min after that trial, over p1-block-02", "its name says p1-block-02, but it was recorded 2.0 h after that trial",
                     "p1-block-07.mp4: its name holds p1-block-07, and there is no such trial"):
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
            match.certain(path, self.tries / "p1-cup-01.jsonl", self.d / "real.json")
        with self.assertRaises(SystemExit):
            self.main("IMG_1.mp4", "p1-cup-01", answer="")                          # anything but yes
        self.assertEqual(json.loads((self.d / "real.json").read_text())["confirmed"], [])
        for bad in (("IMG_9.mp4", "p1-cup-01"), ("IMG_1.mp4", "p1-cup-09")):
            with self.assertRaises(SystemExit):
                self.main(*bad)
        z, _ = self.main("IMG_1.mp4", "p1-cup-01")
        self.assertEqual((z["counts"]["with_film"], z["films"][0]["tied_by"], z["films"][0]["sure"], z["confirmed"][0]["trial"]), (1, "confirmed", True, "p1-cup-01"))
        self.assertEqual((shoot.sha(path), path.stat().st_mtime_ns, os.listdir(self.films)), (*before, ["IMG_1.mp4"]))
        self.assertEqual(match.certain(path, self.tries / "p1-cup-01.jsonl", self.d / "real.json")[1]["trial"], "p1-cup-01")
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
        self.assertEqual({f["file"]: (f["trial"], f["sure"]) for f in z["films"]}, {"p1-cup-01 (1).mp4": ("p1-cup-01", True), "p1-cup-01.mp4": ("p1-cup-01", False)})
        self.assertIn("recorded 5 min before that trial, over p1-cup-01.1", said)
        z, _ = self.main("p1-cup-01.mp4", "p1-cup-01.1")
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
        for source, word in (("real", "REAL ARM"), ("mock", "TEST FILM, NOT A REAL TRIAL")):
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
        out = self.d / "real.json"
        with self.assertRaisesRegex(SystemExit, "film match first"):
            match.certain(good, self.tries / "p1-block-01.jsonl", out)
        self.main()
        self.assertEqual(match.certain(good, self.tries / "p1-block-01.jsonl", out)[0]["tied_by"], "id")
        for path, n, why in ((good, 2, "tied to p1-block-01"), (wrong, 2, "only a guess"), (holiday, 1, "not in the index")):
            with self.assertRaisesRegex(SystemExit, why):
                match.certain(path, self.tries / f"p1-block-0{n}.jsonl", out)
        with patch.object(match, "FILMS", self.d), patch.object(beside, "SIM", self.d), patch.object(beside, "folder", lambda log: self.fail("went on without a tie")):
            with self.assertRaisesRegex(SystemExit, "not in the index"):            # and the command asks for it
                beside.main(SimpleNamespace(film=holiday, log=self.tries / "p1-block-01.jsonl", root=ROOT, start=0., name=None))

    def test_a_whole_film_beside_its_replay(self):
        """The arm's picture is made up here; film/replay.py arm was tried by hand on a log of the mock arm."""
        trial(self.tries, "mock-block-01", self.at(0), source="mock", seconds=1.)
        log, phone = self.tries / "mock-block-01.jsonl", film(self.films / "phone.MOV", 3)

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
        note = json.loads((self.d / "beside-mock-block-01.json").read_text())
        self.assertEqual((note["real"], note["simulated"], note["right_half_simulated"]), (False, True, True))
        self.assertAlmostEqual(note["seconds"], 4., delta=.1)               # 1 s of trial and 3 s of the last picture
        self.assertEqual(note["film"]["sha256"], shoot.sha(phone))


if __name__ == "__main__":
    unittest.main()
