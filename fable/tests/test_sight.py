"""Camera-guided evaluation (fable.sight): input boundary, one camera request end to end,
equality of the known-scene path with the G7-style path, and pairing with the frozen Codex rows."""
import csv
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from robot import depth_pose, home_layout as layout, home_view as view
from robot.ledger import canonical, digest

from fable import g7, perception, sight
from fable.world import World, settings

ROOT = Path(__file__).resolve().parents[2]
# Fields of a room description that a depth frame cannot give.
PRIVATE = ("mu", "aisle", "tire", "floor_mu", "pull", "room_id", "item_id", "material", "layout", "shape")


def one(task, cell):
    (case,) = sight.requests({task}, {cell})
    return case


def frozen_sides():
    with open(ROOT / "evidence" / "sides.csv") as stream:
        return {(r["task"], r["cell"]): r for r in csv.DictReader(stream)}


class Requests(unittest.TestCase):
    def test_the_75_requests_are_the_inherited_ones_in_both_sets(self):
        reqs = sight.requests()
        self.assertEqual(len(reqs), 75)
        for name, mode in (("sightmove", "A"), ("sidescan", "S")):
            scene = json.loads((ROOT / "scenes" / f"{name}.json").read_text())
            for case, inherited in zip(reqs[::7], scene["cases"][::7]):
                self.assertEqual(sight.inherited(case, mode), dict(inherited, **scene["common"], mode="A"))
        self.assertFalse(sight.inherited(reqs[0], "A").get("sense_sides"))
        self.assertTrue(sight.inherited(reqs[0], "S")["sense_sides"])

    def test_the_frame_is_the_frame_of_the_checkpoint(self):
        case = one("cup", "room")
        c = sight.inherited(case, "S")
        world = view.environment(c)
        frame = sight.observe(c, world)
        row = frozen_sides()[("cup", "room")]
        self.assertEqual(frame["image_sha256"], row["image"])
        self.assertEqual(digest(canonical(world).encode()), row["room"])
        self.assertEqual(frame["initial_sha256"], row["after_initial_state"])


class Boundary(unittest.TestCase):
    """What reaches the planner in the camera modes."""

    def capture(self, case, modes, options=None):
        calls = []

        def fake(case_for_planner, room, options_):
            calls.append((case_for_planner, room))
            return None, None, dict(plan_s=0., checks=0, candidates=0, search={})

        with mock.patch.object(sight, "plan", fake):
            rows = sight.attempt((case, modes, options or {}, "fxtest"))
        return calls, rows

    def test_planner_receives_only_the_brief_and_the_estimate(self):
        case = one("mug", "both")
        c = sight.inherited(case, "A")
        world = view.environment(c)
        calls, rows = self.capture(case, ["A"])
        self.assertEqual(len(calls), 1)
        brief, room = calls[0]
        # Request side: task category, mount, machine options; no cell, no generator seed.
        self.assertLessEqual(set(brief), {*sight.BRIEF, "mode", "seed"})
        self.assertEqual(brief["seed"], 0)
        self.assertNotEqual(c["seed"], 0)
        for key in ("cell", "room", "room_spec", "cohort"):
            self.assertNotIn(key, brief)
        # Room side: exactly the output of the inherited estimator on (task, calibration, frame).
        frame = sight.observe(c, world)
        expect, _ = depth_pose.estimate("mug", frame["camera"], frame["image"])
        self.assertEqual(canonical(g7.plain(room)), canonical(g7.plain(expect)))
        nominal = layout.nominal("mug")
        for key in ("mu", "aisle", "tire", "floor_mu", "pull"):
            self.assertNotEqual(room[key], world[key], key)        # the true value differs ...
        for key in ("aisle", "tire", "floor_mu", "pull"):
            self.assertEqual(room[key], nominal[key], key)         # ... and the planner has the category prior
        self.assertEqual((room["mu"], room["room_id"], room["item_id"]), (.50, "depth", "category"))
        self.assertEqual(room["dims"][3], nominal["dims"][3])      # mass is the category mass
        self.assertNotEqual(room["dims"][3], world["dims"][3])
        self.assertEqual(rows[0]["stage"], "path")                 # the fake planner refused

    def test_changing_what_a_camera_cannot_see_changes_nothing_the_planner_gets(self):
        case = one("cup", "item")
        world = view.environment(sight.inherited(case, "A"))
        other = dict(world, mu=.11, tire=.33, floor_mu=.61, pull=9., room_id="x", item_id="y", material="z",
                     dims=[*world["dims"][:3], 5.])
        first, _ = self.capture(case, ["A"])
        second, _ = self.capture(dict(case, room_spec=other), ["A"])
        self.assertEqual(canonical(g7.plain(first[0])), canonical(g7.plain(second[0])))

    def test_side_planes_enter_only_in_the_side_mode(self):
        case = one("cup", "room")
        calls, rows = self.capture(case, ["A", "S"])
        self.assertEqual(len(calls), 2)
        self.assertNotIn("observed_sides", calls[0][1])
        self.assertEqual(calls[0][1]["skirt"], 0)
        self.assertEqual(len(calls[1][1]["observed_sides"]), 1)
        self.assertEqual([r["mode"] for r in rows], ["A", "S"])
        self.assertEqual([r["block"] for r in rows], ["sightmove", "sidescan"])

    def test_known_scene_modes_get_the_true_room(self):
        case = one("block", "same")
        world = view.environment(sight.inherited(case, "M"))
        calls, _ = self.capture(case, ["M", "E"])
        self.assertEqual(len(calls), 1)                            # one plan shared by M and E, as in G7
        self.assertEqual(calls[0][1], world)
        self.assertEqual(calls[0][0]["seed"], case["seed"])

    def test_nominal_room_gets_an_empty_neighbour_list_and_the_same_model(self):
        case = one("cup", "nominal")
        c = sight.inherited(case, "M")
        world = view.environment(c)
        self.assertNotIn("neighbors", world)
        room = sight.known_room(world)
        self.assertEqual(room["neighbors"], [])
        self.assertEqual(World(settings(c, room)).xml, World(settings(c, world)).xml)


class Mount(unittest.TestCase):
    def test_camera_mount_is_in_the_planning_copy_and_in_the_dynamic_model(self):
        case = one("cup", "same")
        c = sight.inherited(case, "A")
        world = view.environment(c)
        frame = sight.observe(c, world)
        d, _ = sight.estimate("cup", frame["camera"], frame["image"])
        copy = World(settings(sight.brief(c), d))
        for name in ("depth_unit", "camera_seat", "riser-1"):
            self.assertTrue(copy.robot[copy.m.geom(name).id], name)
        # The model the frame was taken in is the planning copy of the true room, mount included.
        true_copy = World(settings(sight.brief(c), world))
        self.assertEqual(digest(true_copy.xml.encode()), frame["assets_sha256"])
        from fable import hardware
        from fable.world import stub_plan
        _, m, _, xml, _ = hardware.build(dict(settings(sight.brief(c), d), room=world, mode="A", seed=c["seed"]),
                                         stub_plan())
        self.assertGreaterEqual(m.geom("depth_unit").id, 0)
        self.assertEqual(digest(xml.encode()), frame["assets_sha256"])


class EndToEnd(unittest.TestCase):
    def test_one_camera_request_runs_in_the_true_room_and_is_scored(self):
        case = one("drawer", "same")
        (rec,) = sight.attempt((case, ["A"], {}, "fxtest"))
        self.assertNotIn("error", {k for k, v in rec.items() if isinstance(v, str) and k == "error"})
        self.assertEqual(rec["image_sha256"], frozen_sides()[("drawer", "same")]["image"])
        self.assertEqual(rec["room"], frozen_sides()[("drawer", "same")]["room"])
        self.assertEqual(rec["estimate"]["room_id"], "depth")
        self.assertTrue(rec["error"]["meets"])                     # inherited pose gate (scoring side)
        self.assertLess(rec["error"]["xy_mm"], 10.)
        self.assertEqual(rec["executed"], 1)
        self.assertIn("mm", rec["true_room"]["transit"])
        self.assertIn("dock_mm", rec["metrics"])                   # parked at the requested stop, true room
        self.assertLess(rec["metrics"]["dock_mm"], 15.)
        self.assertEqual(rec["stage"], "complete", rec["events"])
        self.assertEqual((rec["passed"], rec["credited"]), (1, 1))
        self.assertGreaterEqual(rec["metrics"]["open_result"], 120.)
        self.assertEqual(rec["run"], "fxtest-sightmove-%04d-A" % case["index"])


class KnownScene(unittest.TestCase):
    def test_m_row_equals_the_g7_style_path_on_the_same_room(self):
        """Same plan, same settings and same execution call as ``fable.g7.attempt``; the
        dynamics are replaced by a recorder so the comparison costs no simulation."""
        from fable import execute
        case = one("cup", "room")
        seen = []

        def record(c, plan, row, capture=None, film=None, world=None):
            seen.append((canonical(g7.plain({k: v for k, v in c.items()})),
                         digest(canonical(g7.plain(plan.recipe())).encode()), world))
            row.update(outcome="pass", events=[], event_s={}, cause="none", metrics={}, assets_sha256="x")

        with mock.patch.object(execute, "run", record):
            (ours,) = sight.attempt((case, ["M"], {}, "fxtest"))
            (theirs,) = g7.attempt((dict(sight.inherited(case, "M"), block="sightmove", index=case["index"]),
                                    ["M"], {}, "fxtest"))
        self.assertEqual(len(seen), 2)
        self.assertEqual(seen[0][:2], seen[1][:2])                 # identical settings and motion
        self.assertIsNone(seen[0][2])                              # no separate true room in M
        for key in ("room", "path_sha256", "screen_mm", "notes", "duration", "executed", "passed", "candidates"):
            self.assertEqual(ours[key], theirs[key], key)


class Pairing(unittest.TestCase):
    def rows(self, flip=()):
        base = sight.baseline()
        out = []
        for (task, cell, mode), b in base.items():
            ok = b["credited"] ^ ((task, cell, mode) in flip)
            out.append(dict(task=task, cell=cell, mode=mode, room=b["room"], credited=int(ok), executed=int(ok),
                            passed=int(ok), seed=0, index=len(out), run=f"r{len(out)}", stage="complete" if ok else "path"))
        return out

    def test_frozen_codex_counts(self):
        t = sight.tally(self.rows())
        self.assertEqual([t[f"{m}/all"]["old"] for m in "MEAS"], [63, 63, 54, 60])
        self.assertEqual([t[f"{m}/all"]["n"] for m in "MEAS"], [75] * 4)
        self.assertEqual([(t[f"{m}/all"]["gain"], t[f"{m}/all"]["loss"]) for m in "MEAS"], [(0, 0)] * 4)
        self.assertEqual(t["A/familiar"]["n"] + t["A/changed"]["n"], 75)
        self.assertEqual(t["A/changed"]["n"], 30)

    def test_gains_losses_and_mode_pairs(self):
        # Codex: mug room passes in A and is refused with side planes; shelf room fails everywhere.
        rows = self.rows(flip={("mug", "room", "A"), ("shelf", "room", "A"), ("shelf", "room", "E")})
        t = sight.tally(rows)
        self.assertEqual((t["A/all"]["new"], t["A/all"]["gain"], t["A/all"]["loss"]), (54, 1, 1))
        self.assertEqual((t["E/all"]["new"], t["E/all"]["gain"], t["E/all"]["loss"]), (64, 1, 0))
        both, first, second, neither = sight.pairs(rows, "E", "A")
        self.assertEqual(both + first + second + neither, 75)
        self.assertEqual((both + first, both + second), (64, 54))
        lo, hi = t["A/all"]["wilson95"]
        self.assertTrue(lo < 54 / 75 < hi)

    def test_a_different_room_is_rejected(self):
        rows = self.rows()
        rows[0]["room"] = "0" * 64
        with self.assertRaises(ValueError):
            sight.tally(rows)

    def test_export_writes_the_paired_record(self):
        rows = self.rows(flip={("mug", "room", "A")})
        for r in rows:
            r.update(error=dict(meets=True, xy_mm=2.), image_sha256="", events=[], source="abc")
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            runs = root / ".local" / "fable" / "runs" / "fxtest"
            runs.mkdir(parents=True)
            (runs / "runs.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
            (runs / "config.json").write_text(json.dumps(dict(revision="r", source_sha256="s", dirty=True, args={})))
            with mock.patch.object(sight, "RUNS", root / ".local" / "fable" / "runs"), \
                    mock.patch.object(sight, "EVIDENCE", root / "evidence"):
                manifest = sight.export("fxtest")
            self.assertEqual(manifest["attempts"], 300)
            self.assertEqual(manifest["summary"]["A/all"]["loss"], 1)
            self.assertEqual(manifest["source_sha256"], "s")
            with open(root / "evidence" / "fxtest.csv") as stream:
                table = list(csv.DictReader(stream))
            self.assertEqual(len(table), 300)
            row = next(r for r in table if (r["task"], r["cell"], r["mode"]) == ("mug", "room", "A"))
            self.assertEqual((row["credited"], row["old_credited"]), ("0", "1"))
            self.assertTrue(row["old_run"].startswith("sightmove-"))
            side = next(r for r in table if (r["task"], r["cell"], r["mode"]) == ("mug", "room", "S"))
            self.assertTrue(side["old_run"].startswith("sidescan-"))


class Perception(unittest.TestCase):
    def test_category_assumptions_touch_only_friction_and_mass(self):
        d = layout.nominal("cup")
        d.update(dims=[.080, .080, .12, d["dims"][3]], neighbors=[])
        out = perception.assume(d)
        self.assertEqual({k for k in d if d[k] != out[k]}, {"mu", "dims", "material"})
        self.assertEqual(out["dims"][:3], d["dims"][:3])
        self.assertEqual(out["mu"], perception.SLICK)
        self.assertAlmostEqual(out["dims"][3], layout.DIMS["cup"][3] * (.080 / .069) ** 2 * perception.HEAVY)

    def test_depth_field_blocks_a_side_return_the_estimate_lacks(self):
        case = one("cup", "room")
        c = sight.inherited(case, "A")
        world = view.environment(c)
        frame = sight.observe(c, world)
        d, _ = sight.estimate("cup", frame["camera"], frame["image"])
        copy = World(settings(sight.brief(c), d))
        self.assertNotIn("side_return", copy.names)
        field = perception.Field(frame["camera"], frame["image"], copy)
        self.assertGreater(field.pixels, 5000)
        # Scoring side: the visible inner face of the true side return is at the blocked space.
        y = world["skirt"] * (.5 * world["aisle"] - .021)
        x0, x1 = world["drive"] + world["front"] - .156, world["drive"] + world["wall"] - .35
        face = np.array([[x, y, z] for x in np.linspace(x0 + .01, x1 - .01, 12)
                         for z in np.linspace(world["z"] + .03, 1.05, 8)])
        self.assertGreater(np.mean(field.exact(face) < .015), .95)
        # The stowed robot is in the clear, in the frame pose and short of the return.
        copy.set()
        self.assertGreater(field.clearance()[0], .05)
        perception.attach(copy, field, slack=.006)
        truth = World(settings(sight.brief(c), world))
        low = copy.stow["a"].copy()
        low[0] -= .3
        for q, clash in ((copy.stow["a"], False), (low, True)):
            copy.set(q, None, (x0 - .12, 0., 0.))
            truth.set(q, None, (x0 - .12, 0., 0.))
            room, _, _, pair = copy.clearance()
            actual, _, _, witness = truth.clearance()
            if clash:
                # A lowered elbow inside the true return: seen through the depth field only.
                self.assertLess(actual, .001)
                self.assertIn("side_return", witness)
                self.assertLess(room, .004)
                self.assertEqual(pair[1], "depth_point")
            else:
                self.assertGreaterEqual(actual, .012)
                self.assertGreaterEqual(room, .012)

    def test_margin_is_subtracted_from_room_clearance_only(self):
        case = one("cup", "same")
        c = sight.inherited(case, "A")
        world = view.environment(c)
        plain = World(settings(c, world))
        wide = perception.attach(World(settings(c, world)), None, margin=.003)
        q = plain.stow["a"].copy()
        q[0] = world["z"] + .04 - .0                                   # carriage near the worktop height
        for w in (plain, wide):
            w.set(q, None, (world["drive"] + .05, 0., 0.))
        a, b = plain.clearance(), wide.clearance()
        self.assertEqual(a[1:3], b[1:3])                             # self and grasp clearances unchanged
        if a[0] < plain.margin:
            self.assertAlmostEqual(b[0], a[0] - .003, places=6)
        else:
            self.assertGreaterEqual(b[0], a[0] - .003)

    def test_measured_margin_depends_on_the_kind_of_estimated_geometry(self):
        table = perception.MEASURED
        self.assertEqual(perception.margin_of(("neighbor1", "acarrier"), table), table["neighbor"])
        self.assertEqual(perception.margin_of(("surface", "blpad"), table), table["support"])
        self.assertEqual(perception.margin_of(("aupper", "basket_x-1"), table), table["support"])
        self.assertEqual(perception.margin_of(("apalm", "back_wall"), table), table["wall"])
        self.assertEqual(perception.margin_of(("apalm", "spout"), table), table["other"])
        self.assertEqual(perception.margin_of(None, table), 0.)

    def test_handle_side_is_taken_from_the_frame(self):
        # The estimate carries the category's standard mug; the changed item has its handle on
        # the other side at the same yaw. The frame decides which side the planning copy uses.
        case = one("mug", "item")
        c = sight.inherited(case, "A")
        world = view.environment(c)
        frame = sight.observe(c, world)
        d, _ = sight.estimate("mug", frame["camera"], frame["image"])
        fixed, counts = perception.resolve_handle(sight.brief(c), d, frame["camera"], frame["image"])
        self.assertEqual(min(counts), 0)
        self.assertGreater(max(counts), 30)
        self.assertEqual(world["shape"], "variant")
        side = world["yaw"] + np.pi                                           # scoring side: true handle side
        gap = (fixed["yaw"] - side + np.pi) % (2. * np.pi) - np.pi
        self.assertLess(abs(gap), .1)
        self.assertEqual({k for k in d if d[k] != fixed[k]} - {"yaw"}, set())


if __name__ == "__main__":
    unittest.main()
