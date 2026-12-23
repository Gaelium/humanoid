"""Films: the replay must be the scored run, rules come before pictures, every frame says simulated, real films find their trials.
One second of physics, twice, and films of a few pictures made up here. No GPU."""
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
from film import beside, board, clip, draw, match, pick, reel, replay as again, shoot, view, words
from rig import g7 as sim, record
from robot.home import state_hash
from score import conditions, controllers, leaks, replay, sets
from tests.test_score_verdict import run as made

ROOT = Path(__file__).resolve().parents[1]
UTC = datetime.timezone.utc


def film(path, seconds=1., at=None, size=(64, 48)):
    """A made-up film: a grey that changes."""
    out = clip.ff.write_frames(str(path), size, fps=10, codec="libx264", quality=None, macro_block_size=2, output_params=["-metadata", f"creation_time={at}"] if at else [])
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
        for change, name in ((lambda r: r["hashes"].update(final="3" * 64), "final"), (lambda r: r["hashes"].pop("final"), "final"), (lambda r: r["hashes"].update(more="1"), "more"),
                             (lambda r: r.update(cause="carrying"), "cause"), (lambda r: r["event_s"].update(slip=1.), "event_s")):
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
            take = dict(record=old, same_final_state=True, mujoco="3.3.7", files={"model.mjb": "0"})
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
                    draw.side(d, dict(record=r), 0., None, "")
        self.assertEqual({*seen}, {"SIMULATED"})
        self.assertEqual(len(seen), len(words.TASKS) * len(conditions.CONDITIONS))
        with self.assertRaisesRegex(ValueError, "No room"):
            clip.put(d, 0, 0, "word " * 200, 40, width=600)

    def test_words(self):
        self.assertEqual(words.hit("blpad", "surface", [], "mug"), "The right fingers hit the table")
        self.assertEqual(words.hit("upper_unit", "aupper", [], "mug"), "The left upper arm hit the wall cabinet")
        self.assertIn("extra step", words.phase("+Second look"))
        r = made([("collision", 9.)], interference=["apalm", "upper_unit"])
        r["metrics"]["observed"]["touches"] = [dict(start=9., end=9.1, hand="a", peak_N=40., deliberate=False)]
        z = words.moments(dict(record=r, touches=[(9., "apalm", "upper_unit", [0., 0., 1.])], about=dict(article=["cup"], hands=["a"])))[0]
        self.assertEqual((z["text"], z["short"], z["t"], z["at"]), ("The left hand hit the wall cabinet with 40 N", "hit the wall cabinet", 9., [0., 0., 1.]))
        for cause in record.CAUSES[1:]:
            self.assertTrue(words.CAUSES[cause] and words.SHORT[cause])
        self.assertIn("did not move", words.reason(made(refusal="no_path"), []))
        for short in (*words.SHORT.values(), "hit the wall cabinet", "hit the object beside it", "hit the cabinet below", "closed on nothing", "pressed too hard", "nearly tipped over", "simulator broke"):
            draw.strip(clip.canvas(size=(372, 228))[1], (372, 228), False, short)
        lost = made([("collision", 9.)], interference=["blpad", "brpad"], first_loss=[8., "Lift", "a"], task="plate")
        seen = words.moments(dict(record=lost, touches=[], about=dict(article=["plate"], hands=["a", "b"])))
        self.assertEqual(words.reason(lost, seen), "The grip on the plate was lost. The right fingers closed on nothing. The plate ended where it should, but such a contact counts as a failure.")
        self.assertEqual(words.short(lost, seen), "closed on nothing")      # it stands on its goal: the grip is not why it failed
        self.assertEqual(draw.told(dict(count=[15, 30]), None), "15 of 30 requests delivered by this controller with these errors")
        self.assertIn("(baseline, not yet checked)", draw.told(dict(count=[15, 30], label="baseline, not yet checked"), None))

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
        names = ["a.mp4", "a.MP4", "film/b.MoV", "x/c.M4V", "d.HEIC", "e.heic", "f.Mp4"]
        said = subprocess.run(["git", "-C", str(ROOT), "check-ignore", "--no-index", *names], capture_output=True, text=True).stdout.split()
        self.assertEqual(said, names)
        self.assertFalse(subprocess.run(["git", "-C", str(ROOT), "check-ignore", "--no-index", "film/clip.py"], capture_output=True).stdout)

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

    def test_every_way_a_film_finds_its_trial(self):
        for n in (1, 10, 11):
            trial(self.tries, f"p1-block-{n:02d}", self.at(n))
        trial(self.tries, "p1-block-101", self.at(30))                              # its id holds another one
        trial(self.tries, "p1-spoon-01", self.at(40), film="IMG_7.MOV")             # the record names the file
        trial(self.tries, "p1-spoon-02", self.at(50))                               # by time
        trial(self.tries, "p1-spoon-03", self.at(60), film="skipped: phone empty")
        trial(self.tries, "p1-spoon-04", self.at(70), result=False)                 # the program broke off: a trial all the same
        trial(self.tries, "p1-spoon-05", self.at(80), source="mock")                # no real trial
        film(self.films / "P1 block_01.MOV", 3)
        film(self.films / "p1-block-10.mp4", 1)                                     # shorter than the trial
        film(self.films / "p1-block-101.m4v", 3)
        film(self.films / "IMG_7.mov", 3)
        film(self.films / "IMG_8.MP4", 3, at="2027-01-02T12:50:00Z")
        film(self.films / "IMG_9.mp4", 3, at="2027-01-02T15:00:00Z")
        (self.films / "broken.mp4").write_text("no film")
        (self.films / "card.HEIC").write_text("x")
        before = {p.name: (p.stat().st_mtime_ns, shoot.sha(p)) for p in self.films.iterdir()}
        out, said = self.d / "real.json", io.StringIO()
        with contextlib.redirect_stdout(said):
            match.main(self.films, [self.tries], out)
        self.assertEqual({p.name: (p.stat().st_mtime_ns, shoot.sha(p)) for p in self.films.iterdir()}, before)
        z = json.loads(out.read_text())
        tied = {f["file"]: (f["trial"], f["tied_by"]) for f in z["films"]}
        self.assertEqual(tied, {"P1 block_01.MOV": ("p1-block-01", "id"), "p1-block-10.mp4": ("p1-block-10", "id"), "p1-block-101.m4v": ("p1-block-101", "id"), "IMG_7.mov": ("p1-spoon-01", "record"),
                                "IMG_8.MP4": ("p1-spoon-02", "time"), "IMG_9.mp4": (None, None), "broken.mp4": (None, None)})
        self.assertEqual(z["trials_without_film"], ["p1-block-11", "p1-spoon-03", "p1-spoon-04"])
        self.assertEqual(z["counts"], dict(trials=8, with_film=5, without_film=3, films=7, films_without_trial=2, trials_with_several_films=0))
        self.assertEqual(z["other_files"], ["card.HEIC"])
        one = next(f for f in z["films"] if f["file"] == "P1 block_01.MOV")
        self.assertEqual((one["sha256"], one["seconds"]), (before["P1 block_01.MOV"][1], 3.))
        for text in ("5 of 8 real trials have a film", "phone empty", "not one uncut take", "cannot read"):
            self.assertIn(text, said.getvalue())
        with self.assertRaisesRegex(SystemExit, "does not go into"):
            match.main(self.films, [self.tries], self.films / "index.json")

    def test_time_decides_only_when_it_is_clear(self):
        trial(self.tries, "p1-cup-01", self.at(0))
        trial(self.tries, "p1-cup-02", self.at(1))
        long = film(self.films / "a.mp4", 90, at="2027-01-02T11:59:58Z")            # over both trials
        z = match.index(self.films, [self.tries])
        self.assertEqual((z["films"][0]["trial"], len(z["films"][0]["notes"])), (None, 2))
        long.unlink()
        film(self.films / "b.mp4", 3, at="2027-01-02T12:00:00Z")
        film(self.films / "c.mp4", 3, at="2027-01-02T12:00:01Z")                    # two films of one trial
        z = match.index(self.films, [self.tries])
        self.assertEqual([f["trial"] for f in z["films"]], [None, None])

    def test_a_log_that_was_set_aside_is_a_trial(self):
        trial(self.tries, "p1-cup-01", self.at(0), result=False)
        (self.tries / "p1-cup-01.jsonl").rename(self.tries / "p1-cup-01.1.old")
        trial(self.tries, "p1-cup-01", self.at(5))
        z = match.index(self.films, [self.tries])
        self.assertEqual(z["trials_without_film"], ["p1-cup-01", "p1-cup-01.1"])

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
            left = next(clip.frames(film(self.films / f"{source}.mp4", 1), 0., .2, beside.HALF))
            right = np.zeros((beside.HALF[1], beside.HALF[0], 3), np.uint8)
            with patch.object(draw, "pill", lambda *a, **k: (seen.append(a[3]), pill(*a, **k))[1]):
                picture = beside.frame(z, left, right, z.last)
                beside.frame(z, None, right, 0.)                                    # the film was too short
            self.assertEqual(seen, [word, "SIMULATED"] * 2)
            self.assertEqual((picture.size, z.outcome, z.first, z.last), ((clip.W, clip.H), "finished", 0., 2.))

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
