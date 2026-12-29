"""The frozen development set, and the lock on the final one. The final set is never read here."""
from collections import Counter
import contextlib
import io
import json
import os
from pathlib import Path
import resource
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from score import conditions, run, sets, table


class Development(unittest.TestCase):
    def test_contents(self):
        cases = sets.read(sets.DEV)["cases"]
        self.assertEqual(len(cases), 150)
        self.assertEqual(set(Counter(c["task"] for c in cases).values()), {10})
        self.assertEqual(Counter(c["cell"] for c in cases), dict(same=38, item=37, room=38, both=37))
        for t in {c["task"] for c in cases}:
            self.assertEqual(Counter(c["cell"] in sets.FAMILIAR for c in cases if c["task"] == t), {True: 5, False: 5})
        seeds = [c["seed"] for c in cases]
        self.assertEqual(len(set(seeds)), 150)
        self.assertTrue(all(61_000_000 <= s < 61_001_000 for s in seeds))
        first = cases[:30]                              # the regression: every task once in each kind of room
        self.assertEqual(set(Counter((c["task"], c["cell"] in sets.FAMILIAR) for c in first).values()), {1})

    def test_rooms_and_options(self):
        from robot import home_holdout
        for i, c in enumerate(sets.read(sets.DEV)["cases"]):
            self.assertEqual(c["room"]["item"], c["task"])
            self.assertGreaterEqual(min(home_holdout.structural_margins(c["room"])), 0.)
            self.assertEqual(bool(c["options"].get("load_audit")), c["task"] in ("plate", "bowl", "spoon"))
            self.assertEqual(sets.request(sets.DEV, i)["room"], c["room"])

    def test_a_changed_file_is_refused(self):
        with patch.dict(sets._cache, clear=True), patch.object(sets.hashlib, "sha256") as h:
            h.return_value.hexdigest.return_value = "0" * 64
            with self.assertRaises(ValueError):
                sets.read(sets.DEV)

    def test_never_written_twice(self):
        with self.assertRaises(FileExistsError):
            sets.store(sets.SCENES / f"{sets.DEV}.json", sets.DEV, "x", [])


class Public(unittest.TestCase):
    """The fresh block of round 7: open to everybody, and for no claim."""

    def test_the_rule_alone(self):
        got = sets.public()
        self.assertEqual((len(got), Counter(t for t, *_ in got)), (440, sets.FRESH))
        for task, n in sets.FRESH.items():
            homes = Counter(c in sets.FAMILIAR for t, c, _ in got if t == task)
            self.assertEqual(homes, {False: n} if task in sets.STRANGE else {True: n // 2, False: n // 2}, task)
        seeds = [s for *_, s in got]
        self.assertEqual(len({*seeds}), 440)
        self.assertGreaterEqual(min(seeds), 70_000_000)
        self.assertLess(max(seeds) + 1_000_003, 80_000_000)

    def test_contents(self):
        from robot import home_holdout
        cases = sets.read(sets.PUBLIC)["cases"]
        self.assertEqual([(c["task"], c["cell"], c["seed"]) for c in cases], sets.public())
        self.assertEqual(sets.listed()[sets.PUBLIC]["kind"], "public")
        for i, c in enumerate(cases):
            self.assertEqual(c["room"]["item"], c["task"])
            self.assertGreaterEqual(min(home_holdout.structural_margins(c["room"])), 0.)
            self.assertEqual(bool(c["options"].get("load_audit")), c["task"] in ("plate", "bowl", "spoon"))
        self.assertEqual(sets.request(sets.PUBLIC, 7)["familiar"], cases[7]["cell"] in sets.FAMILIAR)
        others = [c["seed"] for name in (sets.DEV, "once01", "once02", "once03") for c in sets.read(name)["cases"]]
        self.assertFalse({c["seed"] for c in cases} & {*others})

    def test_no_claim_can_use_it(self):
        job = dict(set=sets.PUBLIC, index=0, controller="known", conditions=["none"])
        with self.assertRaisesRegex(ValueError, "never for a claim"):
            sets.claim(sets.PUBLIC, "HEAD", [job], "With this the camera delivers more at firstbuild than without")
        with self.assertRaisesRegex(ValueError, "is taken"):
            sets.draw(sets.PUBLIC)
        with self.assertRaisesRegex(PermissionError, "No job on it belongs to a claim"):
            run.one(dict(job, claim="fresh7-000000000000"))


class Final(unittest.TestCase):
    def test_refused_without_a_claim(self):
        for claim in (None, "", "yes", True):
            with self.assertRaises(PermissionError):
                run.one(dict(set=sets.FINAL, index=0, controller="known", conditions=["none"], claim=claim))

    def test_only_the_hash_is_in_the_repository(self):
        self.assertFalse((sets.SCENES / f"{sets.FINAL}.json").exists())
        z = json.loads(sets.INDEX.read_text())[sets.FINAL]
        self.assertEqual((len(z["sha256"]), z["cases"]), (64, 1500))


class Once(unittest.TestCase):
    """A throw-away set of 15 requests in a throw-away checkout. The queue is played by a folder that is named like an export."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = Path(d.name) / "work" / "track"
        (self.root / "score" / "scenes").mkdir(parents=True)
        self.index = self.root / "score" / "scenes" / "index.json"
        self.index.write_text(json.dumps({sets.FINAL: json.loads(sets.INDEX.read_text())[sets.FINAL]}))
        self.at(self.root)
        there = patch.dict(os.environ, SIMQ_HOME=str(self.root.parent / "simq"))         # the queue beside this checkout, not that of the machine
        there.start()
        self.addCleanup(there.stop)
        self.git("init", "-q")
        self.commit("start")

    def at(self, root):
        for p in (patch.multiple(sets, ROOT=root, SCENES=root / "score" / "scenes", INDEX=root / "score" / "scenes" / "index.json"), patch.dict(sets._cache, clear=True)):
            p.start()
            self.addCleanup(p.stop)

    def git(self, *a):
        return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", *a], cwd=self.root, capture_output=True, text=True, check=True).stdout.strip()

    def commit(self, text):
        self.git("add", "-A")
        self.git("commit", "-q", "-m", text)
        return self.git("rev-parse", "HEAD")

    def export(self, commit):
        """As simq makes it: work/simq/src/COMMIT, without .git."""
        path = self.root.parent / "simq" / "src" / commit
        shutil.copytree(self.root, path, ignore=shutil.ignore_patterns(".git"))
        self.at(path)

    def cli(self, *a):
        out = io.StringIO()
        with patch("sys.argv", ["sets", *map(str, a)]), contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            try:
                sets.main()
            except SystemExit as stop:
                return f"{out.getvalue()}{stop}"
        return out.getvalue()

    SAY = "With feel the known controller delivers more at firstbuild than without it"

    def test_from_the_draw_to_a_development_set(self):
        said = [self.cli("once", "tryone", "--first", 15)]
        vault = self.root.parent / "once"
        self.assertIn("tryone: 15 requests", said[0])
        self.assertEqual([p.name for p in vault.iterdir()], ["tryone.once"])            # beside the checkout, not in it
        self.assertEqual(set(json.loads(self.index.read_text())["tryone"]), {"kind", "sha256", "cases", "bytes"})
        self.assertNotIn(b"room", (vault / "tryone.once").read_bytes())                  # a text search finds nothing
        self.assertIn("is taken", self.cli("once", "tryone", "--first", 15))
        ask = dict(set="tryone", controller="known", conditions=["none"])
        jobs = [dict(ask, index=i) for i in range(3)]
        file, out = self.root.parent / "jobs", self.root.parent / "claimed"
        file.write_text("\n".join(map(json.dumps, jobs)))
        claim = lambda *more, rev="HEAD", say=self.SAY, to=out: self.cli("claim", "tryone", "--commit", rev, "--jobs", file, "--say", say, "--out", to, *more)

        def shut(p, why):
            for f in (lambda: run.one(p), lambda: sets.request(p["set"], p["index"], p.get("claim")), lambda: sets.salt(p["set"], p.get("claim"))):
                with self.assertRaisesRegex(PermissionError, why):
                    f()
        shut(jobs[0], "tryone is shut. It opens for one claim")
        shut(dict(jobs[0], claim="a sentence that is long enough"), "is shut")
        said += [self.cli("retire", "tryone"), self.cli("check")]
        self.assertIn("has not been used", said[-2])
        self.assertIn("tryone 15 requests, as frozen, shut", said[-1])
        self.assertIn("no commit that has tryone in its index", claim())                # drawn, but not committed
        rev = self.commit("the set and the frozen controller")
        self.assertIn("in a sentence", claim(say="better"))
        file.write_text(json.dumps(dict(jobs[0], set=sets.DEV)))
        self.assertIn("must hold jobs of score.run:one on tryone", claim())
        file.write_text("\n".join(map(json.dumps, [*jobs, jobs[0]])))
        self.assertIn("in the list twice", claim())
        file.write_text("\n".join(map(json.dumps, jobs)))
        self.assertFalse((vault / "opened.jsonl").exists() or out.exists())             # nothing so far has opened it
        said.append(claim())
        self.assertIn("for nothing else: 3 jobs", said[-1])
        log, = map(json.loads, (vault / "opened.jsonl").read_text().splitlines())
        self.assertEqual((log["set"], log["commit"], log["say"], len(log["jobs"])), ("tryone", rev, self.SAY, 3))
        again = claim(to=self.root.parent / "second", say="Another sentence, for another claim on the same set")
        self.assertRegex(again, "tryone was opened on .* for commit .* and the claim \"With feel.*A set is unseen only once. Draw a new one")
        self.assertFalse((self.root.parent / "second").exists())
        good = [json.loads(x) for x in out.read_text().splitlines()]
        self.assertEqual([{k: v for k, v in p.items() if k != "claim"} for p in good], jobs)
        shut(good[0], "in the queue only, and this is a working tree")
        later = self.commit("a change after the claim") if (self.root / "x").write_text("x") else None
        self.assertNotIn("cell", "".join(said))
        for commit, why in ((later, f"open for commit {rev[:9]} in the queue only, and this is {later[:14]}"), (rev, None)):
            self.export(commit)
            if why:
                shut(good[0], why)
        # From here on this is the export of the claimed commit.
        shut(jobs[0], "names none")
        shut(dict(good[0], claim="tryone-000000000000"), "A set is unseen only once")
        for wrong in (dict(good[0], options=dict(feel=True)), dict(good[0], index=3), dict(good[0], conditions=["none", "mid"])):
            sets.request("tryone", wrong["index"], wrong["claim"])                      # the set is open to this process
            with self.assertRaisesRegex(PermissionError, "not in the list for which tryone was opened"):
                run.one(wrong)
        sets.admit(good[1])
        with patch.object(sets, "read", side_effect=AssertionError):                    # a job that failed is named without its room
            names = [sets.identity("tryone", i) for i in range(15)]
        cases = [sets.request("tryone", i, good[0]["claim"]) for i in range(15)]
        self.assertEqual([(z["task"], z["cell"], z["familiar"]) for z in names], [(z["task"], z["cell"], z["familiar"]) for z in cases])
        self.assertEqual(len({z["task"] for z in cases}), 15)
        lost = table.failed(dict(status="timeout", params=good[2], record=None, error="died", commit=rev))
        self.assertEqual(lost[0]["request"]["index"], 2)
        salt = sets.salt("tryone", good[0]["claim"])
        self.at(self.root)
        self.assertIn("tryone is a development set now: 15 requests", self.cli("retire", "tryone"))
        self.assertEqual([sets.request("tryone", i)["room"] for i in range(15)], [z["room"] for z in cases])
        self.assertEqual(sets.salt("tryone"), salt)                                     # so the same runs have the same hidden errors
        kept = sets.listed()["tryone"]
        self.assertTrue(kept["say"] and kept["commit"] and kept["at"])                  # what was claimed stays on record
        sets.admit(jobs[0])
        self.assertIn("is no once set", self.cli("retire", "tryone"))
        self.assertIn("it is open to everybody", claim(to=self.root.parent / "third"))
        self.assertIn("tryone 15 requests, as frozen\n", self.cli("check"))

    def test_a_changed_file_is_refused(self):
        self.cli("once", "trytwo", "--first", 15)
        path = self.root.parent / "once" / "trytwo.once"
        path.chmod(0o600)
        path.write_bytes(path.read_bytes() + b"x")
        self.commit("x")
        with self.assertRaisesRegex(ValueError, "not the frozen set"):
            sets.claim("trytwo", "HEAD", [dict(set="trytwo", index=0, controller="known", conditions=["none"])], self.SAY)
        self.assertEqual(sets.claims(), {})

    def test_nothing_is_opened_when_something_is_missing_afterwards(self):
        """The set was on record as open before the job list was written: a folder that was not there spent it for nothing."""
        self.cli("once", "trythree", "--first", 15)
        self.commit("the set")
        work, vault = self.root.parent, self.root.parent / "once"
        file, good, simq = work / "jobs", work / "claimed", work / "simq"
        file.write_text("\n".join(json.dumps(dict(set="trythree", index=i, controller="known", conditions=["none"])) for i in range(3)))
        (work / "kept").write_text("somebody's list")
        (work / "link").symlink_to(work / "nowhere")
        for name in ("shut", "simq"):
            (work / name).mkdir()
        before = self.index.read_bytes()
        claim = lambda out: self.cli("claim", "trythree", "--commit", "HEAD", "--jobs", file, "--say", self.SAY, "--out", out)

        def refused(said, *words):
            self.assertTrue(said.startswith("trythree was not opened: "), said)
            for w in words:
                self.assertIn(w, said)
            self.assertEqual((self.index.read_bytes(), sets.claims(), (vault / "opened.jsonl").exists(), good.exists()), (before, {}, False, False))
            self.assertIn("trythree 15 requests, as frozen, shut", self.cli("check"))

        def closed(path, mode):
            was = path.stat().st_mode
            self.addCleanup(path.chmod, was)
            path.chmod(mode)
            return lambda: path.chmod(was)
        refused(claim(work / "kept"), "kept is there already, and --out must be a new file")
        self.assertEqual((work / "kept").read_text(), "somebody's list")
        refused(claim(work / "link"), "link is there already")
        refused(claim(work / "none" / "claimed"), "none, the folder of --out, is not there")
        refused(claim(file / "claimed"), "jobs, the folder of --out, is not there")
        refused(claim(work / ("x" * 300)), "can't be written (File name too long)")
        for path, mode, out, words in ((work / "shut", 0o500, work / "shut" / "claimed", "nothing can be written into"), (self.index, 0o400, good, "index.json can't be written"),
                                       (vault, 0o500, good, "opened.jsonl can't be written"), (simq, 0o500, good, "the queue can't unpack the commit into")):
            with self.subTest(path.name):
                back = closed(path, mode)
                refused(claim(out), words)
                back()
        with patch.dict(os.environ, SIMQ_HOME=str(work / "other" / "simq")):
            refused(claim(good), "its jobs look for the set in", "not in " + str(vault))
        with patch.object(sets, "ROOM", 1e30):
            refused(claim(good), "are free on the disk of")
        back = closed(self.index, 0o400)
        refused(claim(work / "none" / "claimed"), "the folder of --out, is not there; ", "index.json can't be written")        # all of it at once
        back()
        # Somebody else was faster: it is refused as before, and no list is left that looks like an open one.
        first = [{}, *[dict(trythree=dict(set="trythree", claim="trythree-other", commit="c" * 40, say="x", at="today"))] * 3]
        with patch.object(sets, "claims", side_effect=first):
            self.assertIn("A set is unseen only once", claim(good))
        self.assertFalse(good.exists())
        # The log takes only half of the line: the reason is named, no list is left, and what stood in the log is there to the letter, so that every command can still read it.
        book, limits = vault / "opened.jsonl", resource.getrlimit(resource.RLIMIT_FSIZE)
        book.write_text(json.dumps(dict(set="tryother", claim="tryother-1", commit="c" * 40, say="x" * 2000, at="today", jobs=[])) + "\n")
        was = book.read_bytes()
        resource.setrlimit(resource.RLIMIT_FSIZE, (len(was) + 100, limits[1]))
        try:
            said = claim(good)
        finally:
            resource.setrlimit(resource.RLIMIT_FSIZE, limits)
        self.assertEqual(said, f"trythree was not opened: {book} can't be written (File too large)")
        self.assertEqual((book.read_bytes(), good.exists(), self.index.read_bytes()), (was, False, before))
        self.assertIn("trythree 15 requests, as frozen, shut", self.cli("check"))
        # The index can't be written after all: the set is open, and the message says so and where the jobs are.
        with patch.object(sets, "enter", side_effect=OSError(28, "No space left on device")):
            self.assertRegex(claim(good), "trythree IS OPEN for claim trythree-.*its jobs are in .*claimed. Only .*index.json could not be written .No space left on device.: copy the claim there from .*opened.jsonl")
        self.assertEqual({json.loads(x)["claim"] for x in good.read_text().splitlines()}, {sets.claims()["trythree"]["claim"]})
        # Two people with the very same claim: the slower one is refused and keeps no list, and the list of the other one stays.
        real, mine = sets.claims(), good.read_bytes()
        with patch.object(sets, "claims", side_effect=[{}, *[real] * 3]):
            self.assertIn("A set is unseen only once", claim(work / "twin"))
        self.assertEqual(((work / "twin").exists(), good.read_bytes(), sets.claims()), (False, mine, real))

    def test_names_and_sizes(self):
        for name, n, why in (("dev150", 150, "taken"), ("Once", 150, "small letters"), ("../x", 150, "small letters"), ("once01", 15, "Only a throw-away one"), ("tryx", 20, "15, 30")):
            self.assertRegex(self.cli("once", name, "--first", n), why)
        self.assertFalse((self.root.parent / "once").exists())

    def test_a_room_that_does_not_fit_names_no_request(self):
        with patch.object(sets, "case", side_effect=ValueError("mug both 2000000123 does not fit together")):
            text = self.cli("once", "tryone", "--first", 15)
        self.assertIn("does not fit together. Nothing was written", text)
        self.assertNotIn("2000000123", text)
        self.assertFalse((self.root.parent / "once").exists())

    def test_seeds_and_cells(self):
        """Built like dev150, with seeds that no other set can have and that the generator and the noise take. Draws no room."""
        seen = []
        with patch.object(sets, "case", side_effect=lambda task, cell, seed: seen.append((task, cell, seed)) or dict(seed=seed)):
            sets.once("salt")
            mine, seen = seen, []
            sets.dev()
        self.assertEqual([x[:2] for x in mine], [x[:2] for x in seen])                  # the same tasks and cells in the same places
        self.assertEqual(Counter(c in sets.FAMILIAR for _, c, _ in mine), {True: 75, False: 75})
        seeds = [x[2] for x in mine]
        self.assertGreaterEqual(min(seeds), 2_000_000_000)
        self.assertLess(max(seeds) + 1_000_003, 2**32)                                  # with everything that is added to a seed
        self.assertEqual(sets.ONCE[0], 2_000_000_000)
        self.assertLess(100_000_000 + 1_900_000_000 - 1, sets.ONCE[0])                  # the last seed that ``final`` can give
        self.assertGreater(2**52, sets.ONCE[1])                                         # cxbench
        for seed in (*sets.ONCE, seeds[0]):
            np.random.default_rng(seed + 1_000_003), np.random.default_rng([seed, 7])
            np.random.RandomState(seed)
            conditions.hidden("salt", dict(set="x", index=0, seed=seed), "errors")


if __name__ == "__main__":
    unittest.main()
