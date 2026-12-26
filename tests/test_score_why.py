"""What went wrong first: hand-made records, and the 17 failures that a separate agent grouped by hand."""
from collections import Counter
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from score import controllers, press, table, verdict, why
from tests.test_score_run import batch
from tests.test_score_verdict import run as made

# p3d-steps at 304a000, known, firstbuild, delivered without errors. The report counted: "about 10 where the hand meets furniture or an object, 3 where a fingertip hits
# the table unfelt (32 to 123 N), 4 lost grips". It gave no list; which run it put where follows from its counts and forces, but for 63 only by elimination.
THEIRS = {**dict.fromkeys((20, 50, 99), why.TABLE), **dict.fromkeys((48, 63, 134, 137), why.LOST), **dict.fromkeys((15, 28, 57, 61, 75, 88, 117, 118, 121, 148), "hand")}


def hit(kind, part, thing, t, n=30.):
    return dict(kind=kind, part=part, thing=thing, phase="Enter", start=t, end=t + .01, peak_N=n)


class Groups(unittest.TestCase):
    def test_the_first_thing_decides(self):
        room = [hit("room", "apalm", "case", 4.)]
        for want, r in (
                (why.ROOM, made(hits=room)),
                (why.ROOM, made([("collision", 4.), ("place", 16.)], hits=[*room, hit("article", "acarrier", "wall3", 6.)])),
                (why.OBJECT, made(hits=[hit("article", "acarrier", "wall3", 3.), *room])),
                (why.OBJECT, made(hits=[hit("room", "bguide", "neighbor1", 3.)])),              # a canister is an object that stands beside
                (why.LOST, made([("slip", 12.), ("place", 16.)], first_loss=[6.8, "Lift", "a"], hits=[hit("robot", "alpad", "arpad", 9.)])),
                (why.LOST, made(hits=[hit("robot", "alpad", "arpad", 5.5)])),                    # it closed on nothing
                (why.ELSE, made(hits=[hit("robot", "apalm", "bpalm", 5.5)])),                    # hand on hand
                (why.OBJECT, made([("disturb", 5.), ("reorient", 16.)], prior_mm=12.)),
                (why.OBJECT, made([("tip", 4.), ("place", 16.)], prior_mm=40., hits=[hit("room", "apalm", "case", 4.5)])),
                (why.END, made([("place", 16.)], end_mm=25., prior_mm=7.9)),
                (why.TABLE, made([("place", 16.)], tap=50.)),
                (why.OBJECT, made([("collision", 6.)], interference=["bguide", "wall13"])),      # below 10 N, by its names alone
                (why.ELSE, made([("schedule", 9.)])),
                (why.ELSE, made([("error", 3.)], broke="controller", end_s=3.)),
                (why.ELSE, made(refusal="no_path"))):
            for z in r["metrics"].get("observed", {}).get("touches", []):
                z.update(end=z["start"] + .01, deliberate=False, geom="alpad", phase="Enter")
            self.assertEqual(why.first(r)[0], want, r["events"])

    def test_the_contact_of_the_accident_is_named(self):
        """The pair that the old monitor names is the first forbidden contact of the run, not the one that lasted 20 ms."""
        r = made([("collision", 6.)], interference=["bguide", "wall13"])
        r["metrics"]["accident"] = hit("tip", "alpad", "surface", 6., 4.)
        self.assertEqual(why.first(r)[0], why.TABLE)

    def test_a_deliberate_touch_is_nothing_wrong(self):
        r = made([("collision", 4.8), ("place", 16.)], felt=6., accident=None, interference=["alnose", "surface"])
        r["metrics"]["observed"]["touches"][0].update(end=4.9, deliberate=True, geom="alnose", phase="+feel")
        self.assertEqual(why.first(r)[0], why.END)

    def test_an_article_that_slid_without_a_push(self):
        """Request 106 of base04, known, firstbuild: dragged over its support while no push stands in the record. The words for the part that pushed asked None for it."""
        still = dict(pushed_mm=0., turned_deg=0., dragged_mm=60., scrapes=0, slid_mm=0., from_s=8.)
        for push, said in ((None, "dragged 60 mm over its support"), (dict(t=12.3, held=True, part=None), "dragged 60 mm over its support"), (dict(t=12.3, held=False, part="alpad"), "pushed 60 mm over its support by alpad")):
            r = made(hits=[], way=dict(still, push=push), press=dict(press.NOTHING))
            z, = [w for _, g, w in why.moments(r) if g == why.END and "over its support" in w]
            self.assertEqual(z, "set down elsewhere and " + said)

    def test_only_what_the_errors_spoil(self):
        runs = []
        for i, (free, wrong) in enumerate(((True, True), (True, False), (False, False), (True, None))):
            for n, good in (("none", free), ("firstbuild", wrong)):
                if good is not None:
                    r = made([] if good else [("place", 16.)])
                    r["request"].update(index=i)
                    r["condition"] = dict(r["condition"], name=n)
                    runs.append(verdict.judge(r))
        found, n = why.spoiled(runs)
        self.assertEqual(([r["request"]["index"] for r, *_ in found], n), ([1], 2))
        with tempfile.TemporaryDirectory() as d, patch("sys.argv", ["why", batch(d, "a", runs)]), contextlib.redirect_stdout(io.StringIO()) as out:
            why.main()
        self.assertIn("simulated: 1 of the 2 requests delivered with none fail with firstbuild. What went wrong first: wrong end place 1", out.getvalue())
        self.assertNotIn("ASSUMED", out.getvalue())

    def test_what_a_switch_assumes_stands_above_the_reasons_and_the_presses(self):
        runs = [verdict.judge(made([]))]
        runs[0]["options"] = dict(planner=dict(tops=True))
        with tempfile.TemporaryDirectory() as d:
            file = Path(d) / "why.json"
            for tool, more in ((why, ["--out", str(file)]), (press, [])):
                with patch("sys.argv", ["x", batch(d, "a", runs), *more]), contextlib.redirect_stdout(io.StringIO()) as out:
                    tool.main()
                self.assertEqual(out.getvalue().splitlines().count("ASSUMED: " + controllers.ASSUMES["tops"]), 1)
            self.assertEqual(json.loads(file.read_text())["assumes"], [controllers.ASSUMES["tops"]])

    def test_against_the_grouping_by_hand(self):
        from simq import store
        if not (store.HOME / "results" / "p3d-steps.jsonl").exists():
            self.skipTest("no p3d-steps on this machine")
        runs, _ = table.load(["p3d-steps"], table.ODD)
        found, n = why.spoiled([r for r in runs if r["controller"] == "known"])
        mine = {r["request"]["index"]: g for r, g, _ in found}
        self.assertEqual((n, mine.keys()), (141, THEIRS.keys()))
        self.assertEqual(Counter(mine.values()), {why.TABLE: 3, why.ROOM: 5, why.OBJECT: 6, why.LOST: 3})
        same = lambda g: "hand" if g in (why.ROOM, why.OBJECT) else g
        self.assertEqual({i for i in mine if same(mine[i]) != THEIRS[i]}, {63})      # it lost the grip too, 20 s after a pad had pressed a canister with 13 N


if __name__ == "__main__":
    unittest.main()
