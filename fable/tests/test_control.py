"""The matched-control runner must reproduce the frozen Codex evidence, and cohorts must reach it."""
import csv
import json
import tempfile
import unittest
from pathlib import Path

from robot import home_domain as domain

from fable import cohort, control, g7

ROOT = Path(__file__).resolve().parents[2]


class Control(unittest.TestCase):
    def test_request_carries_the_registered_task_options(self):
        scene = json.loads((ROOT / "scenes" / "homesone.json").read_text())
        for case in scene["cases"][:60]:
            ours = control.request(dict(cohort.COMMON, task=case["task"], cell=case["cell"], seed=case["seed"],
                                        block="homesone", index=0), "M")
            self.assertEqual(ours, dict(scene["common"], **case, mode="M"))

    def test_changed_room_cup_reproduces_the_frozen_row(self):
        case = next(c for c in g7.requests({"cup"}, {"room"}, [0]))
        rec = control.attempt(case, "E")
        with open(ROOT / "evidence" / "homesone.csv") as stream:
            frozen = next(r for r in csv.DictReader(stream)
                          if (r["task"], r["cell"], r["mode"], int(r["seed"])) == ("cup", "room", "E", case["seed"]))
        self.assertEqual(rec["room"], frozen["room"])
        self.assertEqual(rec["stage"], frozen["stage"])
        self.assertEqual((rec["executed"], rec["passed"]), (int(frozen["executed"]), int(frozen["passed"])))
        self.assertAlmostEqual(rec["screen_mm"], float(frozen["screen_mm"]), places=3)


class Cohort(unittest.TestCase):
    def test_installed_cohort_serves_its_frozen_room_to_the_inherited_resolver(self):
        case = next(c for c in g7.requests({"mug"}, {"both"}, [0]))
        room = domain.conditions(dict(case, mode="M"))
        changed = dict(room, under=.5, layout="fxtest")
        old = cohort.SCENES
        with tempfile.TemporaryDirectory() as folder:
            cohort.SCENES = Path(folder)
            (Path(folder) / "fxtest.json").write_text(json.dumps(dict(name="fxtest", cases=[
                dict(task="mug", cell="kitchen", seed=7, room=changed)])))
            try:
                (req,) = cohort.requests("fxtest")
                cohort.install("fxtest")
                self.assertEqual(domain.conditions(dict(req, mode="M")), changed)
                self.assertEqual(req["cell"], "kitchen")
            finally:
                cohort.restore()
                cohort.SCENES = old
        self.assertEqual(domain.conditions(dict(case, mode="M")), room)


class Variant(unittest.TestCase):
    def test_hardware_variant_is_served_to_inherited_builders_and_restored(self):
        from robot import home_room, home_motion as motion, home_transfer as transfer
        from fable import control, world
        case = dict(next(c for c in g7.requests({"shelf"}, {"room"}, [0])), mode="M")
        c = world.settings(case, domain.conditions(case))
        c["room"] = domain.conditions(case)
        plan = world.stub_plan()
        original = home_room.build
        top = lambda m: m.geom("afore").size.copy()
        reference = top(home_room.build(c, plan)[1])
        control.install_variant("flatslim")
        try:
            self.assertIsNot(home_room.build, original)
            changed = home_room.build(c, plan)[1]
            self.assertFalse((top(changed) == reference).all())
            self.assertLess(changed.geom("alpad").size[2], .03)
        finally:
            control.install_variant(None)
        self.assertIs(home_room.build, original)
        self.assertTrue((top(home_room.build(c, plan)[1]) == reference).all())


if __name__ == "__main__":
    unittest.main()
