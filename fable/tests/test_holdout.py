"""Fresh held-out generator: structure only. No controller or planner is imported or run here."""
import copy
import hashlib
import json
import unittest
from pathlib import Path

from fable import cohort, holdout
from robot import home_domain, home_holdout, home_layout

PILOT = dict(name="fxpilot01", per_task=5, seed0=53100000, created="2026-12-13")
G7 = range(12420000, 12424000)


def plain(value):
    if isinstance(value, dict):
        return all(isinstance(k, str) and plain(v) for k, v in value.items())
    if isinstance(value, list):
        return all(plain(v) for v in value)
    return type(value) in (int, float, str, bool)


class Holdout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pilot = holdout.assemble(**PILOT)
        cls.rooms = [(c["task"], c["cell"], c["seed"], c["room"]) for c in cls.pilot["cases"]]

    def test_deterministic(self):
        again = holdout.assemble(**PILOT)
        self.assertEqual(holdout.dumps(again), holdout.dumps(self.pilot))
        for task, family, seed, room in self.rooms[::7]:
            self.assertEqual(holdout.fresh(task, seed, family), room)
        # Another seed or another family is another room.
        task, family, seed, room = self.rooms[0]
        self.assertNotEqual(holdout.fresh(task, seed + 4, family), room)
        self.assertNotEqual(holdout.fresh(task, seed, "island")["z"], room["z"])

    def test_json_round_trip(self):
        text = holdout.dumps(self.pilot)
        self.assertEqual(json.loads(text), self.pilot)
        for *_, room in self.rooms:
            self.assertTrue(plain(room))
            self.assertEqual(json.loads(json.dumps(room)), room)
            for value in (room["x"], room["z"], room["aisle"], *room["dims"]):
                self.assertEqual(value, round(value, 7))
        self.assertEqual(self.pilot["generator_sha256"],
                         hashlib.sha256(Path(holdout.__file__).read_bytes()).hexdigest())
        self.assertEqual(self.pilot["families"], list(holdout.FAMILIES))

    def test_frozen_pilot_file(self):
        if not cohort.path(PILOT["name"]).exists():
            self.skipTest("pilot file not written")
        stored = cohort.read(PILOT["name"])
        self.assertEqual(stored["cases"], self.pilot["cases"])
        self.assertEqual((stored["name"], stored["created"]), (PILOT["name"], PILOT["created"]))

    def test_balance(self):
        self.assertEqual(tuple(holdout.TASKS), tuple(home_layout.FULL))
        self.assertEqual(len(holdout.TASKS), 15)
        for per_task in (5, 100):
            listed = holdout.requests(per_task, 53100000)
            self.assertEqual(len(listed), 15 * per_task)
            for task in holdout.TASKS:
                families = holdout.applies(task)
                counts = [sum(t == task and f == family for t, f, _ in listed) for family in families]
                self.assertEqual(sum(counts), per_task)
                self.assertLessEqual(max(counts) - min(counts), 1)
                self.assertFalse(any(t == task and (f, t) in holdout.EXCLUDED for t, f, _ in listed))
        listed = holdout.requests(100, 53100000)
        for task in holdout.TASKS:
            for family in holdout.applies(task):
                seeds = [s for t, f, s in listed if t == task and f == family]
                self.assertEqual(len(seeds), 100 // len(holdout.applies(task)))
                # Standard and variant articles, and the two options of a family, split evenly.
                self.assertLessEqual(abs(sum(s & 1 for s in seeds) - len(seeds) / 2), .5)
                self.assertLessEqual(abs(sum(s >> 1 & 1 for s in seeds) - len(seeds) / 2), 1)
        self.assertEqual({(f, t) for f, t in holdout.EXCLUDED}, {("kitchen", "shelf"), ("lowhigh", "sink")})
        subset = holdout.requests(8, 53100000, ["sink", "cup"])
        self.assertEqual([sum(t == k for t, _, _ in subset) for k in ("sink", "cup")], [8, 8])
        # A subset keeps the seeds of the full set.
        self.assertLess(set(subset), set(holdout.requests(8, 53100000)))

    def test_seeds(self):
        for per_task in (5, 100):
            listed = holdout.requests(per_task, 53100000)
            seeds = [s for _, _, s in listed]
            self.assertEqual(len(set(seeds)), len(seeds))
            self.assertGreaterEqual(min(seeds), holdout.SEED_MIN)
            self.assertFalse(any(s in G7 or s + 700000 in G7 for s in seeds))
        with self.assertRaises(ValueError):
            holdout.requests(5, 12420000)
        with self.assertRaises(ValueError):
            holdout.fresh("shelf", 53100000, "kitchen")
        with self.assertRaises(ValueError):
            holdout.fresh("sock", 53100000, "island")

    def test_inherited_item_stream(self):
        """The article is exactly the inherited standard or variant draw for the same seed."""
        fields = ("item", "dims", "yaw", "mu", "material", "item_id", "shape", "facets", "base_fraction", "brush_k")
        for task, family, seed, room in self.rooms:
            cell = "item" if seed & 1 else "same"
            self.assertEqual(holdout.item(task, seed, bool(seed & 1)), home_holdout.unseen(task, seed, cell))
            source = home_holdout.unseen(task, seed, cell)
            self.assertEqual({k: room.get(k) for k in fields}, {k: source.get(k) for k in fields})
            self.assertEqual(room["shape"], "variant" if seed & 1 else "standard")
            # No key of the inherited room is lost.
            self.assertLessEqual(set(source), set(room))
        self.assertTrue(any(r["shape"] == "variant" for *_, r in self.rooms))
        self.assertTrue(any(r["shape"] == "standard" for *_, r in self.rooms))

    def test_admitted(self):
        for task, family, seed, room in self.rooms:
            ok, reasons = holdout.admit(room)
            self.assertTrue(ok, (task, family, seed, reasons))
            self.assertGreaterEqual(min(home_holdout.structural_margins(room)), 0.)
            self.assertEqual((room["cohort"], room["layout"], room["item"]), ("unseen1", "fx-" + family, task))
            self.assertIsInstance(room["fx_redraws"], int)
            self.assertGreaterEqual(room["aisle"], .929)
            self.assertEqual(room["clutter"], len(room["neighbors"]))

    def test_inherited_diagnostics(self):
        for task, family, seed, room in self.rooms:
            report = home_holdout.diagnostics(room)
            self.assertTrue(report["valid"], (task, family, seed, report))
            self.assertEqual(report["layout"], "fx-" + family)

    def test_families(self):
        rise = {"drawer": .161, "cupboard": .339}
        seen = set()
        for task, family, seed, room in self.rooms:
            seen.add(family)
            top = room["z"] + (room["lip"] if task in ("sink", "rack") else rise.get(task, 0.))
            walls = room.get("observed_sides", [])
            if family == "kitchen":
                self.assertTrue(.85 <= top <= .95 and .30 <= room["overhang"] <= .37)
                self.assertTrue(.42 <= room["z"] + room["under"] - top <= .60)
            else:
                self.assertNotIn("overhang", room)
            if family == "island":
                self.assertTrue(.70 <= top <= .78)
                if task not in home_layout.FURNITURE:
                    self.assertGreaterEqual(room["wall"] - room["front"], .80)
            if family == "narrow":
                self.assertTrue(.93 <= room["aisle"] < 1.0)
                self.assertEqual(sorted(w["sign"] for w in walls), [-1, 1])
                self.assertTrue(all(w["height"] == 2. for w in walls))
            else:
                self.assertGreaterEqual(room["aisle"], 1.41)
            if family == "lowhigh":
                level = room["z"] if task in home_layout.FURNITURE else top
                low, high = (1.00, 1.20) if seed >> 1 & 1 else (.45, .60)
                self.assertTrue(low <= level <= high, (task, level))
            if family == "sidepanel":
                self.assertEqual(len(walls), 1)
                self.assertTrue(1.40 <= walls[0]["height"] <= 2.00)
                self.assertEqual(walls[0]["sign"], 1 if seed >> 1 & 1 else -1)
            if walls:
                self.assertEqual(room["skirt"], walls[0]["sign"])
                self.assertNotIn("other_return", room)
            else:
                self.assertEqual(room["skirt"], 0)
            if task in home_layout.FURNITURE:
                self.assertEqual(room["neighbors"], [])
        self.assertEqual(seen, set(holdout.FAMILIES))

    def test_admission_rejects(self):
        task, family, seed, room = next(r for r in self.rooms if r[0] == "cup" and r[1] == "island")
        goal, _ = holdout.goal(room)

        def reasons(**changes):
            bad = copy.deepcopy(room)
            bad.update(changes)
            ok, why = holdout.admit(bad)
            self.assertFalse(ok)
            return " ".join(why)

        on_goal = [[goal[0] - room["x"] + .07, goal[1] - room["y"], 0.]]
        self.assertIn("destination", reasons(neighbors=on_goal, clutter=1))
        self.assertIn("article", reasons(neighbors=[[.07, .0, 0.]], clutter=1))
        self.assertIn("another canister", reasons(neighbors=[[.2, .2, 0.], [.22, .22, 0.]], clutter=2))
        self.assertIn("off the support", reasons(neighbors=[[room["front"] - room["x"], .2, 0.]], clutter=1))
        self.assertIn("aisle", reasons(aisle=.90))
        self.assertIn("lift range", reasons(z=1.32))
        self.assertIn("structural", reasons(x=room["front"] + .01))
        wall = dict(sign=1, start=room["drive"] + room["front"], end=room["drive"] + room["wall"], height=1.8,
                    clear=room["y"] + .04)
        self.assertIn("within tolerance of the article", reasons(observed_sides=[wall], skirt=1))
        early = dict(wall, clear=.46, start=.20)
        self.assertIn("stowed machine", reasons(observed_sides=[early], skirt=1))
        self.assertIn("wall unit", reasons(overhang=.9, under=room["dims"][2] + .01))
        sink = next(r[3] for r in self.rooms if r[0] == "sink")
        bad = copy.deepcopy(sink)
        bad["neighbors"], bad["clutter"] = [[.16, 0., 0.]], 1
        self.assertIn("intersects lip_x1", " ".join(holdout.admit(bad)[1]))

    def test_compiled_rooms(self):
        """Compile every pilot room without the machine and without a planner."""
        added = 0
        for task, family, seed, room in self.rooms:
            report = holdout.rest_check(room)
            tag = (task, family, seed, report)
            self.assertLessEqual(report["article_overlap_mm"], .01, tag)
            self.assertEqual(report["added_overlap"], [], tag)
            expected = len(room["neighbors"]) + len(room.get("observed_sides", [])) + ("overhang" in room)
            self.assertEqual(report["added"], expected, tag)
            if expected:
                added += 1
                self.assertGreaterEqual(report["start_gap_mm"], 25., tag)
                self.assertGreaterEqual(report["goal_gap_mm"], 25., tag)
        self.assertGreater(added, 30)

    def test_compiled_check_detects(self):
        """The compiled check is independent of ``admit``: it must fail on rooms doctored by hand."""
        task, family, seed, room = next(r for r in self.rooms if r[0] == "cup" and r[1] == "island")
        goal, _ = holdout.goal(room)
        inside = copy.deepcopy(room)
        inside["neighbors"], inside["clutter"] = [[.02, 0., 0.]], 1
        self.assertGreater(holdout.rest_check(inside)["article_overlap_mm"], 1.)
        self.assertEqual(holdout.rest_check(room)["article_overlap_mm"], 0.)
        near = copy.deepcopy(room)
        near["neighbors"], near["clutter"] = [[goal[0] - room["x"] + .07, goal[1] - room["y"], 0.]], 1
        report = holdout.rest_check(near)
        self.assertLess(report["goal_gap_mm"], 10.)
        self.assertGreater(report["start_gap_mm"], 25.)
        sink = copy.deepcopy(next(r[3] for r in self.rooms if r[0] == "sink"))
        sink["neighbors"], sink["clutter"] = [[.16, 0., .001]], 1
        self.assertIn("lip_x1", str(holdout.rest_check(sink)["added_overlap"]))
        wall = dict(sign=1, start=room["drive"] + room["front"], end=room["drive"] + room["wall"], height=1.8,
                    clear=room["y"] + .04)
        self.assertLess(holdout.rest_check(dict(room, observed_sides=[wall], skirt=1))["start_gap_mm"], 10.)

    def test_served_to_inherited_code(self):
        """``fable.cohort`` serves the frozen room through the inherited request path."""
        if not cohort.path(PILOT["name"]).exists():
            self.skipTest("pilot file not written")
        listed = cohort.requests(PILOT["name"])
        self.assertEqual(len(listed), 75)
        try:
            cohort.install(PILOT["name"])
            for case, (task, family, seed, room) in list(zip(listed, self.rooms))[::9]:
                self.assertEqual((case["task"], case["cell"], case["seed"]), (task, family, seed))
                self.assertEqual(home_domain.conditions(case), room)
        finally:
            cohort.restore()
        self.assertEqual(home_holdout.unseen.__module__, "robot.home_holdout")


if __name__ == "__main__":
    unittest.main()
