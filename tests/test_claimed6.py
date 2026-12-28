"""The claim of round 6 (plant/claimed6.py): its lists, its sample size, and its reader on made-up results. No physics, and no room of a once set but of throw-away ones in a temporary folder."""
from collections import Counter
import contextlib
import copy
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from plant import candidate, candidate6, claimed, claimed6
from robot.home_layout import FULL
from score import compare, sets
from tests import test_score_sets

COMMIT = "a" * 40
JOBS = Path(claimed6.__file__).resolve().parent / "jobs"


def result(p, won, press=0., commit=COMMIT, sides=claimed6.SIDES):
    """A line of the queue for the job ``p``. ``won``(side, condition) says what was delivered; the side of a job that belongs to none is None."""
    side = next((k for k, z in sides.items() if p["controller"] in z and all(p.get(x) == z[p["controller"]].get(x) for x in ("options", "planner"))), None)
    j, runs = p["index"] % 15, []
    cell = sets.dev_cells(j)[p["index"] // 15]
    for c in p["conditions"]:
        yes = bool(won(side, c))
        metrics = dict(way=dict.fromkeys(("pushed_mm", "turned_deg", "dragged_mm", "slid_mm", "scrapes"), 0.), hits=[], press=dict(push_N=0., peak_N=press)) if yes else {}
        runs.append(dict(request=dict(set=p["set"], index=p["index"], task=FULL[j], cell=cell, familiar=cell in sets.FAMILIAR, seed=p["index"], salt="s", offset="scene", start="held", claim=p.get("claim")),
                         controller=p["controller"], options={k: v for k, v in dict(p.get("options", {}), planner=p.get("planner")).items() if v}, body="outboard155", hand="broad", stepper="c",
                         condition=dict(name=c, size=1), executed=yes, delivered_with_touch=yes, delivered=yes, strict=yes, cause="none" if yes else "refusing",
                         refusal=None if yes else "no_path", events=[], metrics=metrics, hashes={}))
    return dict(status="done", params=p, commit=commit, machine="m", entry="score.run:one", record=dict(runs=runs))


def entry(name, say=claimed6.SAY, commit=COMMIT):
    return dict(kind="once", sha256="0", cases=150, bytes=1, claim=claimed6.number(name, commit), commit=commit, say=say, at="now")


class Lists(unittest.TestCase):
    def test_600_jobs_a_set_as_the_lead_named_them(self):
        a, b = (list(claimed6.jobs(k)) for k in claimed6.SETS)
        self.assertEqual([dict(p, set="x") for p in a], [dict(p, set="x") for p in b])
        for name, mine in zip(claimed6.SETS, (a, b)):
            self.assertEqual([json.loads(x) for x in (JOBS / f"claim-r6-{name}.jsonl").read_text().splitlines()], mine)
            self.assertEqual({p["set"] for p in mine}, {name})
            self.assertEqual((len(mine), len({sets.print_of(p) for p in mine}), {p["index"] for p in mine}), (600, 600, set(range(150))))
            self.assertFalse(any("claim" in p for p in mine))
        four, wide = ["none", "mid", "firstbuild", "firstbuild-high"], candidate6.PLANNER["camera"]
        mine = [p for p in a if p["index"] == 7]
        self.assertEqual([(p["controller"], p["conditions"], p.get("planner")) for p in mine],
                         [("camera", four, None), ("camera", four, candidate.PLANNER["camera"]), ("camera", four, wide), ("known", ["mid", "firstbuild"], candidate.PLANNER["known"])])
        self.assertEqual([p.get("options") for p in mine], [None, *[candidate.OPTIONS] * 3])
        self.assertTrue(all(wide[k] for k in ("force", "unfold", "stroke", "walls")) and wide["wide"]["stem"])

    def test_the_sentence_and_the_order_say_the_same(self):
        for n, (condition, other) in enumerate(claimed6.ORDER, 1):
            self.assertIn(f"({n}) {condition}, {claimed6.NEW} against {claimed.WORDS[other]}", claimed6.SAY)
        self.assertNotIn(f"({len(claimed6.ORDER) + 1})", claimed6.SAY)
        for word in (*claimed6.SETS, "300 requests", "outboard155", "broad", "delivered with touch", "level 5 percent", *(f"{round(300 * x)} of 300 at {c}" for c, x in claimed6.TARGETS.items())):
            self.assertIn(word, claimed6.SAY)
        self.assertFalse(set('"$`\\\n') & set(claimed6.SAY))                                # it goes through a shell
        self.assertEqual(claimed6.SAY, claimed6.SAY.strip())

    def test_the_sample_size_that_the_file_names(self):
        for line in claimed6.size():
            self.assertIn(line, claimed6.__doc__)
        n, won, lost = 300, .05, .01                                                        # worked out once more, without score.compare
        sure = lambda g, m: 2 * sum(math.comb(m, k) for k in range(min(g, m - g) + 1)) < .05 * 2 ** m
        chance = sum(math.comb(n, m) * (1 - won - lost) ** (n - m) * sum(math.comb(m, g) * won ** g * lost ** (m - g) for g in range(m + 1) if sure(g, m)) for m in range(70))
        self.assertAlmostEqual(chance, compare.power(n, won + lost, won - lost), places=6)
        self.assertIn(f"{chance:.2f}", claimed6.size()[2])


class Reader(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = Path(d.name)
        self.index = {name: entry(name) for name in claimed6.SETS}
        for p in (patch.object(compare, "detectable", lambda *a: 0.), patch.object(compare, "DRAWS", 4000), patch.object(sets, "listed", lambda: self.index)):
            p.start()
            self.addCleanup(p.stop)

    def lines(self, won, press=lambda p: 0.):
        """Finished jobs of both lists. ``won``(set, index, side, condition)"""
        return [result(dict(p, claim=self.index.get(p["set"], {}).get("claim")), lambda side, c: won(p["set"], p["index"], side if p["controller"] == "camera" else "known", c), press(p))
                for name in claimed6.SETS for p in claimed6.jobs(name)]

    def file(self, lines, name="batch"):
        path = self.root / name
        path.write_text("\n".join(map(json.dumps, lines)))
        return str(path)

    def refused(self, lines, why):
        with self.assertRaisesRegex(ValueError, why):
            claimed6.gather([self.file(lines)])

    @staticmethod
    def usual(name, i, side, c):
        """Of each set the base delivers 60, round 4 105, round 6 120 and known 126, in every condition. Round 6 wins the first 16 that round 4 has not, and loses one of its own."""
        if side == "base":
            return i < 60
        if side == "round4":
            return i < 105
        if side == "known":
            return i < 126
        return i < 121 and i != 3

    def test_what_it_prints_for_a_claim(self):
        lines = self.lines(self.usual, lambda p: 14. if p["index"] < 10 and p.get("planner", {}).get("force") else 0.)
        for r in lines[-1]["record"]["runs"]:
            r["metrics"]["broke"] = "planner"
        half = len(lines) // 2
        text, data = claimed6.report([self.file(lines[:half], "a"), self.file(lines[half:], "b")])
        self.assertIn(f"4200 simulated runs of once02 and once03 from {self.root / 'a'}, {self.root / 'b'}, commits aaaaaaaaa; 2 programs broke and count as failures\nclaims {self.index['once02']['claim']}, "
                      f"{self.index['once03']['claim']}: {claimed6.SAY}", text)
        self.assertNotIn("NO CLAIM", text)
        self.assertNotIn("Left out", text)
        self.assertEqual(data["stands"], [1, 2, 3])
        one, two, three = data["comparisons"]
        self.assertEqual([(z["condition"], z["against"], z["a"], z["b"], z["n"], z["gains"], z["losses"]) for z in data["comparisons"]],
                         [("firstbuild", "base", 120, 240, 300, 122, 2), ("firstbuild", "round4", 210, 240, 300, 32, 2), ("mid", "round4", 210, 240, 300, 32, 2)])
        self.assertAlmostEqual(two["p"], 2 * sum(math.comb(34, k) for k in range(3)) / 2 ** 34)
        self.assertIn("lost once02 [3], once03 [3]", text)
        # whole tasks over both sets: 15 of them with 20 requests each, and not 30 with 10
        net = Counter(FULL[i % 15] for i in range(105, 121))
        net[FULL[3]] -= 1
        self.assertEqual(two["tasks"], 15)
        inside = [float(x) for x in compare.interval(300, 32, 2)]
        want = compare.over_tasks([2 * net[t] for t in FULL], [20] * 15, inside)
        self.assertEqual(two["tasks95_points"], [round(100 * x, 1) for x in want])
        self.assertEqual({c: (z["delivered"], z["target"], z["reached"]) for c, z in data["targets"].items()}, dict(mid=(240, 270, False), firstbuild=(240, 225, True)))
        self.assertIn("240 of 300, target 270: MISSED. 95% by request", text)
        self.assertIn("240 of 300, target 225: REACHED. 95% by request", text)
        self.assertEqual((data["pressed_above_10_N"]["candidate camera mid"], data["pressed_above_10_N"]["round4 camera mid"]), (18, 0))
        self.assertIn("camera, candidate: in 72 of 1200 runs the article was delivered and pressed above 10 N", text)
        self.assertEqual({c: (z["a"], z["b"], z["losses"], z["gains"]) for c, z in data["known"].items()}, dict.fromkeys(("mid", "firstbuild"), (252, 240, 12, 0)))
        more = {(z["against"], z["what"]): (z["a"], z["b"], z["n"]) for z in data["secondary"]}
        self.assertEqual(more["round4", "firstbuild, once03"], (105, 120, 150))
        self.assertEqual(more["round4", "gentle, mid"], (210, 222, 300))
        self.assertEqual(more["base", "strict, none"], (120, 240, 300))
        self.assertEqual(more["base", "mid"], (120, 240, 300))
        self.assertEqual(more["round4", "mid, familiar"][2], 150)
        self.assertNotIn(("round4", "mid"), more)
        _, found, *_ = claimed6.gather([self.file(lines)])
        a, b = claimed6.by_column(found, "round4", "mid", "delivered_with_touch"), claimed.test(found, "camera", "round4", "mid")
        self.assertEqual({k: a[k] for k in a if k != "by"}, {k: b[k] for k in a if k != "by"})      # the comparison by delivered and strict is that of score.compare

    def test_the_list_ends_at_the_first_that_does_not_come_out(self):
        for name, won, word in (("none", lambda s, i, side, c: self.usual(s, i, side, c) if c != "firstbuild" or side == "base" else i < 100 + 2 * (side == "candidate"), "NOT SIGNIFICANT: THE LIST ENDS HERE"),
                                ("worse", lambda s, i, side, c: self.usual(s, i, side, c) if c != "firstbuild" or side == "base" else i < 100 - 9 * (side == "candidate"), "delivers LESS: THE LIST ENDS HERE")):
            with self.subTest(name):
                _, found, kinds, *_ = claimed6.gather([self.file(self.lines(won))])
                out, stands, all_ = claimed6.primary(found, kinds)
                self.assertEqual(stands, [1])
                self.assertIn(word, "\n".join(out))
                self.assertIn("(3) mid, the candidate of round 6 against the candidate of round 4: NOT CLAIMED", out[-1])
                self.assertLess(all_[3]["p"], .05)                                          # it would have come out

    def test_what_is_refused(self):
        good = self.lines(self.usual)
        claimed6.gather([self.file(good)])
        half, change = len(good) // 2, lambda f, i=700: [f(copy.deepcopy(x)) if k == i else x for k, x in enumerate(good)]

        def run(**new):
            def f(x):
                for r in x["record"]["runs"]:
                    r.update({k: v for k, v in new.items() if k != "claim"})
                    r["request"].update({k: v for k, v in new.items() if k == "claim"})
                return x
            return f
        self.refused(good[:half], "once02 and once03 together, and these are runs of once02. Neither set is read without the other")
        self.refused(good[1:], r"Not complete. Missing: 1 of 150 requests of once02, base, camera, none; 1 of 150 requests of once02, base, camera, mid;")
        self.refused(change(lambda x: dict(x, status="timeout", record=None)), "1 jobs left no result, the first: timeout")
        self.refused(change(lambda x: dict(x, record=dict(runs=x["record"]["runs"][1:]))), "Missing: 1 of 150 requests of once03, .*none")
        self.refused(change(run(hand="slim")), "Not a side of the claim: . runs of camera")
        self.refused([*good, result(dict(set="dev150", index=0, controller="known", conditions=["none"]), lambda *a: True)], "these are runs of dev150, once02, once03")
        self.refused([*good, result(dict(set="once02", index=0, controller="known", conditions=["none"], claim=self.index["once02"]["claim"]), lambda *a: True)], "Not a side of the claim: 1 runs of known")
        self.refused([*good, good[0]], "is there twice")
        self.refused(change(run(claim=None)), "4 of 2100 runs don't carry claim once03-")
        self.refused(change(lambda x: dict(x, commit="b" * 40)), "4 of 2100 runs don't carry claim once03-.* or are not from its commit")
        for new, why in ((dict(entry("once03"), claim="once03-000000000000"), "don't carry claim"), (entry("once03", say="Another claim"), "once03 was opened for another claim: Another claim"),
                         ({k: v for k, v in entry("once03").items() if k in ("kind", "sha256", "cases", "bytes")}, "names no claim on once03"), (None, "names no claim on once03")):
            with patch.dict(self.index, once03=new) if new else patch.object(self, "index", {"once02": self.index["once02"]}):
                self.refused(good, why)
        for name, new, why in (("another list", dict(entry("once03"), claim="once03-000000000000"), "with another sentence or another list than those of this plan"),
                               ("another commit", entry("once03", commit="b" * 40), "opened for two commits: once02 for aaaaaaaaa, once03 for bbbbbbbbb")):
            with self.subTest(name), patch.dict(self.index, once03=new):                     # the runs belong to that claim, but the claim is not this one
                self.refused([dict(x, commit=self.index[x["params"]["set"]]["commit"]) for x in self.lines(self.usual)], why)

    def test_development_sets_make_no_claim_and_strangers_stay_out(self):
        self.index = {"dev150": dict(cases=150, sha256="0"), "once01": dict(entry("once02"), kind="development", say=candidate.SAY)}
        lines = [result(dict(p, set=name), lambda side, c: self.usual(name, p["index"], side if p["controller"] == "camera" else "known", c), commit="c" * 40) for name in self.index for p in claimed6.jobs("once02")]
        strange = result(dict(set="once01", index=0, conditions=["none"], controller="known"), lambda *a: True)
        text, data = claimed6.report([self.file([*lines, strange])])
        self.assertIn("NO CLAIM. dev150 and once01 are development sets", text)
        self.assertIn("As a claim nothing does, because of the sets", text)
        self.assertIn("a condition that it does not have: 1 runs", text)
        self.assertEqual((data["claims"], data["left_out"], data["strangers"], data["comparisons"][1]["b"]), (None, 1, dict(known=1), 240))
        self.refused(lines[:600], "nor two development sets, on which the plan can be tried: dev150")
        self.index["once01"]["kind"] = "once"                                               # a set that is shut is no development set
        self.refused(lines, "nor two development sets")

    def test_the_reader_of_the_claim_before_still_reads_its_own(self):
        self.index = {"once01": dict(entry("once02"), claim="once01-x", say=candidate.SAY)}
        lines = [result(dict(p, claim="once01-x"), lambda side, c: p["index"] < dict(base=60, steps=100, candidate=103)[side], sides=candidate.SIDES) for p in candidate.jobs("once01", candidate.SIDES)]
        text, data = claimed.report([self.file(lines)])
        self.assertEqual((data["claim"], data["stands"]), ("once01-x", [1, 2]))
        self.assertIn("(3) camera, the candidate against the options of p3d-steps: 100 -> 103 of 150, won 3, lost 0, p = 0.25", text)
        self.assertIn("(4) known, the candidate against the options of p3d-steps: NOT CLAIMED", text)
        with self.assertRaisesRegex(ValueError, "Not a side of the claim"):
            claimed.gather([self.file([*lines, result(dict(next(claimed6.jobs("once02")), set="once01", planner=candidate6.PLANNER["camera"], options=candidate.OPTIONS), lambda *a: True)])])


class Lead(unittest.TestCase):
    """The way of the lead from the draw to the reading, with two throw-away sets of 15 requests in a throw-away checkout, as tests/test_score_sets.py draws them. The results are made up."""
    setUp, at, git, commit = (getattr(test_score_sets.Once, k) for k in ("setUp", "at", "git", "commit"))

    def test_two_sets_one_commit_two_claims(self):
        names = "tryone", "trytwo"
        with patch.multiple(claimed6, SETS=names, REQUESTS=15), patch.object(compare, "DRAWS", 4000), patch.object(compare, "detectable", lambda *a: 0.):
            for name in names:
                sets.draw(name, 15)
            rev, files = self.commit("both sets and the frozen controller"), []
            for name in names:
                jobs = sets.claim(name, rev, list(claimed6.jobs(name)), claimed6.SAY)
                self.assertEqual({p["claim"] for p in jobs}, {claimed6.number(name, rev)})
                self.assertEqual(len(jobs), 60)
                files.append(self.root.parent / name)
                files[-1].write_text("\n".join(json.dumps(result(p, lambda side, c: side != "base", commit=rev)) for p in jobs))
                self.commit(f"{name} is claimed")
            text, data = claimed6.report([str(x) for x in files])
        self.assertEqual((data["stands"], data["comparisons"][0]["gains"], list(data["claims"])), ([1], 30, list(names)))
        self.assertNotIn("NO CLAIM", text)


class Command(unittest.TestCase):
    def test_what_the_shell_gets(self):
        def cli(*a):
            out = io.StringIO()
            with patch("sys.argv", ["claimed6", *a]), contextlib.redirect_stdout(out):
                try:
                    claimed6.main()
                except SystemExit as stop:
                    return str(stop)
            return out.getvalue()
        self.assertEqual(cli("say"), claimed6.SAY + "\n")
        self.assertEqual(cli("jobs", "once03"), (JOBS / "claim-r6-once03.jsonl").read_text())
        self.assertEqual(cli("jobs", "once01"), "REFUSED. The claim is about once02 and once03")
        self.assertIn("REFUSED. The list of which set", cli("jobs"))


if __name__ == "__main__":
    unittest.main()
