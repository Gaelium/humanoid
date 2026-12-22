"""Runner, observer, table and regression. One second of physics, twice; the full-length proof is score.run:neutral."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import control
from rig import g7 as sim
from robot.home import state_hash
from score import conditions, controllers, regress, run, sets, table, verdict
from score.observe import Observer
from tests.test_score_verdict import run as made


class Watching(unittest.TestCase):
    def test_observer_changes_nothing(self):
        r = sets.request(sets.DEV, 1)
        prog = controllers.known(controllers.brief(r, {}), r["room"]).prog
        e, final = conditions.Errors(conditions.CONDITIONS["firstbuild"], 5), []
        world = e.world(r["room"])
        for watch in ((), (Observer(),)):
            with conditions.scene(e, r["room"], world):
                bot = sim.G7Robot(dict(prog.c, mode="A", seed=6), prog, world=world, zero=e.zero, play=e.play, observers=watch)
            player, reading = control.make(prog, bot.spec, bot.kin), bot.connect()
            bot.enable()
            while bot.i * bot.dt < 1.:
                reading = bot.step(player.step(reading))
            final.append((state_hash(bot.v), dict(bot.mon.events), bot.v.qacc_warmstart.tobytes()))
        self.assertEqual(final[0], final[1])
        self.assertEqual([p for p, _ in watch[0].phases], ["Stand by", "Approach"])
        self.assertIsNone(watch[0].report()["touch"])

    def fly(self, heights, hold=0):
        o = Observer()
        o.closed = "a"
        for i, z in enumerate(heights):
            o.flight(.005 * i, "Transfer", z, i <= hold or i == len(heights) - 1)
        return o.drop

    def test_drop(self):
        self.assertIsNone(self.fly([.1, .1, .099, .096, .0905]))            # settles 9.5 mm: not a drop
        d = self.fly([.1, .1, .098, .09, .07, .04, .0])
        self.assertEqual((d["t"], d["phase"], d["held"]), (.005, "Transfer", True))
        self.assertAlmostEqual(d["fall_mm"], 100.)


class Planning(unittest.TestCase):
    def test_fast_search_finds_the_same_program(self):
        """cx/motion.py repeats parts of the planner. Fails when package 3 changes the original and not the copy."""
        for i in (0, 1, 4, 5):                      # cup, mug, spoon, block
            r = sets.request(sets.DEV, i)
            case = controllers.brief(r, {})
            a, b = (controllers.known(case, copy.deepcopy(r["room"]), **o) for o in ({}, dict(fast=True)))
            self.assertEqual(run.sha(a.prog.recipe()), run.sha(b.prog.recipe()), r["task"])
            self.assertEqual(a.info["checks"], b.info["checks"])

    def test_brief(self):
        r = sets.request(sets.DEV, 3)
        self.assertEqual(controllers.brief(r, dict(variant="flatfore")),
                         dict(task="plate", design="outboard155", mode="M", seed=0, load_audit=True, variant="flatfore"))
        with self.assertRaises(ValueError):
            controllers.brief(r, dict(wheels=3))


def batch(folder, name, runs):
    path = Path(folder) / name
    path.write_text("".join(json.dumps(dict(status="done", commit="c" * 40, machine="m", params={}, record=dict(runs=[r]))) + "\n" for r in runs))
    return str(path)


class Counting(unittest.TestCase):
    def runs(self):
        out = []
        for i, r in enumerate((made(), made([("collision", 4.)]), made(refusal="no_path"), made([("deep_contact", 4.)]))):
            r["request"].update(index=i, familiar=i % 2 == 0)
            out.append(r)
        return out

    def test_table(self):
        with tempfile.TemporaryDirectory() as d:
            runs, bad = table.load([batch(d, "a", self.runs())])
            rows = table.summary(runs)
            z = next(z for z in rows if z["rooms"] == "all")
            self.assertEqual([z[k] for k in ("n", "ran", "delivered", "strict", "touch", "doubt")], [4, 3, 2, 1, 2, 1])
            self.assertEqual(z["causes"], dict(reaching=1, refusing=1))
            self.assertAlmostEqual(z["wilson95"][0], .1500, places=3)
            self.assertIn("2/4", table.text(rows, runs, bad))
            with self.assertRaises(ValueError):
                table.load([batch(d, "a", self.runs()), batch(d, "b", self.runs()[:1])])

    def test_regression_check(self):
        old = {str(i): table.compact(dict(r, commit="x")) for i, r in enumerate(self.runs())}
        self.assertEqual(regress.compare(old, copy.deepcopy(old)), (4, []))
        new = copy.deepcopy(old)
        new["0"].update(delivered=False, cause="gripping")
        del new["3"]
        same, changed = regress.compare(old, new)
        self.assertEqual((same, len(changed)), (3, 2))
        self.assertIn("delivered True -> False", changed[0])
        self.assertEqual(len(regress.jobs()), 30)


if __name__ == "__main__":
    unittest.main()
