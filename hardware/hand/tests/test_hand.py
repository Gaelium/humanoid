"""The CAD, the MuJoCo hand and the parts list say the same thing. python -m unittest hardware.hand.tests.test_hand

The CAD kernel is not installed in the simulator's Python. The manifest stands in for it: it is measured from the
solids and carries the hash of params.py's values and of cad.py. Set HAND_CAD_PYTHON to a Python with CadQuery to
rebuild every solid and compare as well (about 4 minutes), and to build every number that the printing page allows (about 15 minutes).
"""
import contextlib
import copy
import csv
import hashlib
from itertools import combinations, product
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from hardware.hand import bricks, cell, grip, joint, loop, mjcf, onrobot, order, params as P, price, reach, spring, sprung, teeth, wrist, wristparams as W, yoke
from robot.machine import DESIGNS, Build

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
# all STL files of coupons and hands as somebody else read them with the page, commit 6afd3a9, and the numbers of the page at that time, in the order of order.TYPED
READ = "71bf66e0f1686167a75ac0112d61374228cad38e113f3047a5c147f2476355c6", ("0.15", "9.1", "0.0", "0.15", "2.5", "6.2", "6.1", "0.25", "7.0", "1500.0")


def free_hand(hand, spring="ideal"):
    """The bench hand alone, compiled."""
    b = Build(DESIGNS["outboard155"], grip.DT)
    mjcf.bench(b, "a", hand, [0., 0., 0.], [1., 0., 0., 0.], 0., spring)
    return mj.MjModel.from_xml_string(b.xml())


def drift(data, mm=.5, share=.005):
    """Where the compiled bench hand leaves the solids. Names of the differences. pad is the fixed heel, strip and nose the toe:
    each is compared with its own solids, so the gap between them counts too."""
    found = []
    if data["params_sha256"] != P.sha():
        found.append("params")
    for hand, cad in data["hands"].items():
        m = free_hand(hand)
        v = mj.MjData(m)
        mj.mj_forward(m, v)
        base = v.xpos[m.body("awrist").id]
        for name, x in cad["measured"].items():
            if name in ("sleeve_front", "servo", "frame", "palm"):
                continue
            g = m.geom("al" + name).id
            half = m.geom_size[g].copy()
            if m.geom_type[g] == mj.mjtGeom.mjGEOM_CYLINDER:
                half = np.array([half[0], half[0], half[1]])
            mid = v.geom_xpos[g] - base
            box = np.stack([mid - half, mid + half], 1).ravel() * 1e3
            if name == "nose":                          # the half cylinder behind the flat end is inside the strip
                box[0] = P.FLAT_END
            if np.abs(box - x).max() > mm:
                found.append(f"{hand} {name}: model {box.round(2)} against CAD {x}")
        g = m.geom("acarrier").id
        front = 1e3 * (v.geom_xpos[g] - base + m.geom_size[g])
        if np.abs(front - np.array(cad["measured"]["frame"])[[1, 3, 5]]).max() > mm or cad["measured"]["sleeve_front"] > front[0]:
            found.append(f"{hand} frame")
        whole = cad["bodies"]["palm"]["g"] + cad["bodies"]["fixed"]["g"]
        if abs(1e3 * (m.body("awrist").mass[0] + m.body("arotor").mass[0]) - whole) > .05:
            found.append(f"{hand} mass of palm and frame")          # the rotor has 5 g of its own, counted once
        for key, name in (("l", "alfinger"), ("r", "arfinger"), ("ltip", "altip"), ("rtip", "artip")):
            b, i = cad["bodies"][key], m.body(name).id
            if abs(m.body_mass[i] * 1e3 - b["g"]) > share * b["g"] or np.abs(m.body_ipos[i] * 1e3 - b["mm"]).max() > .05:
                found.append(f"{hand} mass of {key}")
            if not np.allclose(np.sort(np.linalg.eigvalsh(b["g_mm2"])) * 1e-9, np.sort(m.body_inertia[i]), rtol=.01):
                found.append(f"{hand} inertia of {key}")
    return found


def gram_rows(text):
    """The gram table as it stands on the page: [[what stands on the left, all its words]]."""
    rows = []
    for line in text[text.index("   Your grams"):text.index("\n\n   Flow: ")].splitlines()[1:]:
        if line[:order.INDENT].strip():
            rows.append([line[:order.INDENT].strip(), ""])
        rows[-1][1] += " " + line[order.INDENT:]
    return rows


def holds(left, g):
    """Does a row of that table hold a reading? The words as an owner reads them, on scales that show tenths."""
    m = re.fullmatch(r"(under |over |)([\d.]+)(?: to (under |)([\d.]+))?", left)
    if not m:
        return False
    a, b = float(m[2]), float(m[4] or "inf")
    if m[1] == "under ":
        return g < a
    return (g > a if m[1] else g >= a) and (g < b if m[3] else g <= b)


def cad_names(data):
    """Everything that has a printing file."""
    return [*data["coupons"], *(n for h in data["hands"].values() for n in h["parts"])]


def flat(text):
    """Without the line breaks."""
    return " ".join(text.split())


class Hand(unittest.TestCase):
    def test_model_matches_cad(self):
        self.assertEqual(drift(mjcf.manifest()), [])

    def test_cad_source_unchanged(self):
        """An edit of cad.py or spring.py without a new export fails here. The wrist concept has an identity of its own: the films and the simulated hand ask for that of the hands, and a
        change to the concept must not make them look out of date."""
        source = b"".join((ROOT / f).read_bytes() for f in ("hardware/hand/cad.py", "hardware/hand/spring.py", "robot/tooth.py"))
        self.assertEqual(mjcf.manifest()["source_sha256"], hashlib.sha256(source).hexdigest())
        self.assertEqual(mjcf.manifest()["wrist"]["sha256"], W.sha())
        self.assertFalse(set(W.NUMBERS) & set(P.SHARED))

    def test_drift_is_caught(self):
        """The check above must fail when either side moves alone."""
        cad = copy.deepcopy(mjcf.manifest())
        cad["hands"]["slim"]["measured"]["pad"][3] += .8
        self.assertTrue(any("slim pad" in d for d in drift(cad)))
        cad = copy.deepcopy(mjcf.manifest())
        cad["hands"]["slim"]["measured"]["strip"][0] -= 3.5         # as if the toe began at the heel
        self.assertTrue(any("slim strip" in d for d in drift(cad)))
        cad = copy.deepcopy(mjcf.manifest())
        cad["hands"]["slim"]["bodies"]["palm"]["g"] += 5.
        self.assertIn("slim mass of palm and frame", drift(cad))
        cad = copy.deepcopy(mjcf.manifest())
        cad["hands"]["broad"]["bodies"]["l"]["g"] *= 1.02
        self.assertIn("broad mass of l", drift(cad))
        cad = mjcf.manifest()
        with mock.patch.object(P, "TOE_WIDTH", 60.):    # the model follows params.py at once, the solids do not
            self.assertTrue(any("strip" in d for d in drift(cad)))
        with mock.patch.dict(P.SHARED, TOE_WIDTH=60.):
            self.assertIn("params", drift(cad))
            mjcf.manifest.cache_clear()
            self.assertRaises(ValueError, mjcf.manifest)
        mjcf.manifest.cache_clear()

    def test_agreed_numbers(self):
        self.assertEqual((P.TOE_WIDTH, P.R_PITCH, P.K_TIP, P.GIVE), (64., 10., 1.4, 3.))
        for name, h in P.HANDS.items():
            self.assertEqual(h.opening, 105.)
            self.assertLess(P.turn(h), 330.)
            cad = mjcf.manifest()["hands"][name]
            self.assertEqual(cad["overlaps"], [])                   # screws and their heads included, closed to open
            self.assertEqual(cad["assembly"], [])                   # both finger sets go in from the front, then the rods
            self.assertGreaterEqual(cad["gaps_mm"]["rack to bearing"], P.BEARING_GAP - 1e-6)
            self.assertGreater(cad["gaps_mm"]["rack to gear"], .04)
            for name in set(cad["gaps_mm"]) - {"rack to bearing", "rack to gear"}:
                self.assertGreaterEqual(cad["gaps_mm"][name], .4 - 1e-6, name)
            lo, hi = np.array([[40., -80., -25.], [88., 80., 23.]])  # the palm of the simulated robot
            self.assertTrue((np.array(cad["measured"]["palm"])[::2] >= lo).all() and (np.array(cad["measured"]["palm"])[1::2] <= hi).all())
            self.assertEqual(cad["measured"]["strip"][5] - cad["measured"]["strip"][4], 64.)
        self.assertEqual(P.problems(), [])

    def test_spring_force(self):
        """1.4, 2.8 and 4.2 N at 1, 2 and 3 mm within 10 %, for every plastic the page allows. By calculation, the pull of the bent blades on the rails included."""
        for e in (1200., 1275., 1350., 1500., 1650., 1800., 1925., 2050.):
            with mock.patch.object(P, "E_PETG", e):
                self.assertAlmostEqual(spring.height() / P.LAYER, round(spring.height() / P.LAYER), 6)       # whole layers
                for give in (1., 2., 3.):
                    self.assertLess(abs(spring.force(give) / (P.K_TIP * give) - 1.), .1, (e, give))
                    self.assertLess(abs(spring.force(give, press="middle") / spring.force(give) - 1.), .05, (e, give))
                self.assertLess(spring.bulge()[0], .5 * P.LIMITS["SLIDE"][0])                                # the rails don't jam in the pocket
                self.assertLess(spring.strain(), .02)
        self.assertLess(spring.neck_stress(mjcf.PEAK), .5 * P.BEND[0])
        self.assertEqual(P.BLADE_T, .8)
        lines = .42 + (.42 - P.LAYER * (1. - np.pi / 4.))                                                    # two outer walls that touch
        self.assertAlmostEqual(P.BLADE_T, lines, 2)

    def test_spring_against_solid_elements(self):
        """The same shape in 20-node bricks, about 10 s. And the shape of 23 December, which a separate agent calculated at 6.5 to 6.7 N."""
        bricks = spring.solid(steps=3)[1]
        for give, n in zip((1., 2., 3.), bricks):
            self.assertLess(abs(n / spring.force(give) - 1.), .04, give)
            self.assertLess(abs(n / (P.K_TIP * give) - 1.), .1, give)
        with mock.patch.multiple(P, BLADE_L=21.6, LEAN=0., NECK=(157.5, 4.5)):
            self.assertAlmostEqual(spring.force(1., tall=4.594), 1.42, delta=.05)
            self.assertAlmostEqual(spring.force(3., tall=4.594), 6.6, delta=.2)

    def test_every_good_reading_can_be_exported(self):
        """All ends of all numbers of the page at once. The numbers only: test_limits builds the solids, and test_gram_table reads the weights."""
        def refused(**values):
            with contextlib.ExitStack() as s:
                for k, v in values.items():
                    s.enter_context(mock.patch.object(P, k, v))
                return P.problems()
        for ends in product(*P.LIMITS.values()):
            self.assertEqual(refused(**dict(zip(P.LIMITS, ends))), [])
        for k, (a, b) in P.LIMITS.items():
            for v in (a - .011 * (b - a), b + .011 * (b - a)):
                self.assertIn(f"{k} = ", " ".join(refused(**{k: v})), (k, v))            # refused in words, with the place to look
                self.assertIn("step 2 of the page", " ".join(refused(**{k: v})))

    def test_gram_table(self):
        """Read from the page itself. Every reading, tenths of a gram too, has exactly one row. A reading that is off by the reserve is never called a bad print,
        and whoever types what the row says gets a spring that reads well. After that the page tells nobody to type E_PETG a second time."""
        low, high = order.fine()
        self.assertTrue(.03 <= order.RESERVE <= .08)
        with mock.patch.object(P, "E_PETG", order.E_UNTYPED):
            rows, told = gram_rows(order.text()), {}
            row = lambda g: [words for left, words in rows if holds(left, g)]
            for g in range(12000):
                self.assertEqual(len(row(.1 * g)), 1, (.1 * g, rows))
                self.assertEqual("within 10%" in row(.1 * g)[0], low <= .1 * g <= high, .1 * g)
            self.assertEqual(rows[-1][0], "SECOND WEIGHING")
            self.assertIn(f"only {low} to {high} is good. Anything else: type nothing", flat(rows[-1][1]))
            for plastic, error in product((1200., 1300., 1400., 1700., 1900., 2050.), (-order.RESERVE, 0., order.RESERVE)):
                (words,) = row((1. + error) * spring.grams(plastic))
                self.assertFalse("Dry the" in words or "press again" in words, (plastic, error))
                m = re.search(r"E_PETG = (\d+) x your grams / (\d+), but at (least|most) (\d+)", words)
                if m and not error:
                    typed = float(m[1]) * round(spring.grams(plastic)) / float(m[2])
                    told[plastic] = (max if m[3] == "least" else min)(typed, float(m[4]))
            self.assertEqual(set(told), {1200., 1300., 1700., 1900., 2050.})
        for plastic, typed in told.items():
            with mock.patch.object(P, "E_PETG", typed):
                self.assertEqual(P.problems(), [])
                self.assertTrue(low <= spring.grams(plastic) <= high, (plastic, typed))
                rows = gram_rows(order.text())
                self.assertEqual([left for left, _ in rows], [f"{low} to {high}", "anything else"])
                self.assertIn("Type nothing", rows[1][1])
                self.assertNotIn("x your grams", order.text())

    def test_scales(self):
        """The ruler comes after the zero and its weight stays: the usual habit gives a toe that is too stiff. Paper is thicker than foil and reads low."""
        text = order.text()
        steps = flat(text[text.index("   A. "):text.index("   Your grams")])
        words = ["Push the toe end", "ALONE", "ZERO", "ONLY THEN lay the ruler", "LEAVE ITS WEIGHT IN THE READING AND DON'T ZERO AGAIN", "foil", "With paper", "six readings",
                 "the middle one of the three on each side", "halfway between these two"]
        self.assertEqual(sorted(words, key=steps.index), words)
        self.assertNotIn("ruler", steps[:steps.index("ZERO")])
        self.assertTrue(.03 < order.short_by(.1) < .05 and order.short_by(.02) < .01)
        self.assertIn(f"add {order.short_by(.1):.0%} to the reading", steps)
        self.assertIn(f"only {P.OUT:g} mm of air", steps)

    def test_short_list(self):
        """A few lines at the top say what to print, what to measure and when to stop."""
        text, (low, high) = order.text(), order.fine()
        short = text[text.index("THE FIRST EVENING IN SHORT"):text.index("\n\nProject folder")]
        self.assertLessEqual(len(short.splitlines()), 14)
        self.assertLess(text.index(short), 200)
        x, y, _ = mjcf.manifest()["coupons"]["coupon_mesh"]["print_box_mm"]
        for w in ("coupon_mesh alone first", "Shrinkage", "coupons_petg", "coupons_tpu", f"{x:.1f} x {y:.1f} mm", "ZERO, only THEN", f"{low} to {high} g", "\n  STOP ", "SETTINGS", "step 2",
                  "step 3", "step 4"):
            self.assertIn(w, short)
        self.assertLess(short.index("coupon_mesh"), short.index("coupons_petg"))
        self.assertIn("PETG Basic", (HERE / "parts.csv").read_text())

    def test_settings(self):
        """The names are those of Bambu Studio 2.9.2.65, from its own files, and the example of the shrinkage is right. Slicing coupon_mesh with 99.5% gave
        44.22 mm and with 100.4% 43.82 mm, so the number does mean measured over drawn."""
        text = flat(order.text())
        for w in ("0.20mm Standard", "Wall loops 4", "Sparse infill density 35%", "Gyroid", "For TPU density 100%: answer Yes", "rectilinear pattern", "same type of spool", "PETG Basic",
                  "Enable support, On build plate only", '"Outer brim only"', "Brim width 5 mm", "floating cantilever", "supports OFF", "2 walls and 15% grid", "Flow ratio = old value x 0.80", "Switch ADVANCED on", "Take the long side"):
            self.assertIn(w, text)
        m = re.search(r"Shrinkage = old value x your length / ([\d.]+)\. .*?Example: ([\d.]+) mm measured, 100 x ([\d.]+) / ([\d.]+) = ([\d.]+)%\. \(([\d.]+) mm gives ([\d.]+)%", text)
        base, short, again, same, less, long, more = map(float, m.groups())
        self.assertEqual((base, short), (same, again))
        self.assertAlmostEqual(less, 100. * short / base, delta=.05)
        self.assertAlmostEqual(more, 100. * long / base, delta=.05)
        self.assertTrue(base - short > order.OFF[0] and long - base > order.OFF[0])

    def test_screws_of_the_pocket(self):
        """The long screw passes the spring, the short one ends in a blind hole. The page says so in both places where these screws are used."""
        (near, short), (far, long) = P.FACE_SCREWS
        self.assertTrue(near < P.CAVITY < far < P.CAVITY + 6. and short < long)          # the base of the spring is the 6 mm behind the pocket's back wall
        self.assertIn(f"M3x{long:.0f} through the two round holes of the spring, M3x{short:.0f} into the two others: those end 7.5 mm deep",
                      flat(" ".join(line[order.INDENT:] for line in order.table()[0].splitlines())))
        self.assertIn(f"M3x{long:.0f} through the round holes of the spring, M3x{short:.0f} into the two others", flat(order.assembly()))
        self.assertLess(short - P.FACE, 7.5)                                             # and it doesn't reach their floor

    def test_narrow_window(self):
        """No line above 120 characters, whatever is typed, and no table or picture above 80. The command survives its line breaks."""
        for ends in (dict(), *({k: v} for k, x in P.LIMITS.items() for v in (*x, .5 * sum(x)))):
            with mock.patch.multiple(P, **ends) if ends else contextlib.nullcontext():
                text = order.text()
                self.assertLessEqual(max(map(len, (text + order.assembly()).splitlines())), 120, ends)
                picture = text[text.index("                 one finger"):text.index("   A. ")]
                self.assertLessEqual(max(map(len, "\n".join((*order.table(), order.gram_table(), picture)).splitlines())), order.WIDE, ends)
        self.assertEqual(order.WIDE, 80)
        lines = re.search(r"copy these (\d) lines:\n", text)
        block = text[lines.end():text.index("   It begins and ends")]
        self.assertEqual(len(block.splitlines()), int(lines[1]))
        with tempfile.TemporaryDirectory() as folder:
            Path(folder, "taskset").write_text('#!/bin/bash\necho "$PWD"; printf "%s\\n" "$@"\n')
            Path(folder, "taskset").chmod(0o755)
            done = subprocess.run(["bash", "-c", block], env=dict(PATH=f"{folder}:/usr/bin:/bin"), capture_output=True, text=True)
        self.assertEqual((done.stdout.split(), done.stderr), ([str(order.PROJECT), *"-c 18,22,26,30 nice -n 15".split(), order.CAD_PYTHON, *"-B -m hardware.hand.export --out".split(),
                                                              order.PRINTS, *"--bed 256 256 --corner 18 28 --front 15".split()], ""))

    def test_the_owners_block(self):
        """The numbers of the page stand together at the top of params.py, and a page that asks for one leaves the reader with one line of that name."""
        lines = (HERE / "params.py").read_text().splitlines()
        a, b = (next(i for i, x in enumerate(lines) if words in x) for words in ("= YOUR NUMBERS", "= END OF YOUR NUMBERS"))
        self.assertEqual([re.match(r"\w+", x)[0] for x in lines[a:b] if not x.startswith("#")], [n for names in order.TABLES for n in names])
        self.assertLess(b, 40)
        for alike, meant in (("TUBE_BORE", "BORE"), ("HORN_HOLE", "HORN"), ("THREAD25", "THREAD3")):
            (line,) = (x for x in lines if x.startswith(alike + " ="))
            self.assertIn(f"The page means {meant}, not this one", line)
            self.assertIn(f"Not {alike}", next(x for x in lines[a:b] if x.startswith(meant + " =")))
        self.assertIn("The block YOUR NUMBERS at its top has all 10", flat(order.text()))

    def test_changed_numbers(self):
        """First and last the export says which numbers differ from those of the files that lie there. A file that was not saved, or a line with a similar name,
        ends in capital letters and not in a plain "none"."""
        old = mjcf.manifest()
        self.assertEqual({k: json.loads(v) for k, v in old["numbers"].items()}, json.loads(json.dumps(P.SHARED)))
        def said(*coupons, **typed):
            new = copy.deepcopy(old)
            with mock.patch.multiple(P, **typed) if typed else contextlib.nullcontext():
                new["numbers"] = order.numbers()
            for n in coupons:
                new["coupons"][n]["stl_sha256"] = "another file"
            first, last = order.news(old["numbers"], new["numbers"]), order.closing(old, new)
            self.assertEqual(last[1:1 + len(first)], first)
            self.assertTrue(last[-1].startswith(order.AGAIN))
            return first, last
        other = {k: next(v for v in P.LIMITS[k] if v != getattr(P, k)) for k in P.LIMITS}
        for k, v in other.items():
            first, last = said("coupon_mesh", **{k: v})
            self.assertEqual(first, [f"Numbers changed: {k} {getattr(P, k):g} -> {v:g}"])
            self.assertEqual(last[-2:], [f"Now {order.TELL}", f"{order.AGAIN} coupon_mesh"])
        first, last = said(BORE=other["BORE"], SEAT=other["SEAT"])
        self.assertTrue("BORE" in first[0] and "SEAT" in first[0] and len(first) == 1, first)
        self.assertEqual(last[-1], f"{order.AGAIN} none, you have tried that size already")
        first, last = said()
        self.assertEqual((len(first), last[-1]), (1, f"{order.AGAIN} none, because no number was changed"))
        self.assertTrue(first[0].startswith("NO NUMBER OF THE PAGE WAS CHANGED. Is params.py saved"))
        self.assertNotIn(f"Now {order.TELL}", last)
        for k, v, words in (("TUBE_BORE", 6.3, "TUBE_BORE 4 -> 6.3"), ("HORN_HOLE", 7.1, "HORN_HOLE 23 -> 7.1"), ("THREAD25", 2.6, "THREAD25 2.1 -> 2.6"),
                            ("LIMITS", dict(P.LIMITS, BORE=(6., 6.4)), "LIMITS")):
            first, last = said(**{k: v})
            self.assertTrue(first[0].startswith("NO NUMBER") and f"NOT a number of the page: {words}." in first[1], first)
            with mock.patch.multiple(P, **{k: v}):
                wrong = order.strange(old["numbers"], order.numbers())
            self.assertEqual(len(wrong), 2)
            self.assertTrue(wrong[0].startswith(words.split()[0]) and wrong[1].endswith("Nothing was written."), wrong)
            self.assertEqual(order.strange(old["numbers"], order.numbers()), [])               # put back: the next export asks for nothing
        for k, v in other.items():
            with mock.patch.multiple(P, **{k: v}):
                self.assertEqual(order.strange(old["numbers"], order.numbers()), [], k)
        source = (HERE / "export.py").read_text()
        self.assertLess(source.index("raise SystemExit(\"\\n\".join(order.strange("), source.index("a.out.mkdir("))
        self.assertLess(source.index('print("\\n".join(order.news(old["numbers"], order.numbers()))'), source.index("data = manifest(a.out, bed"))
        self.assertIn('print("\\n" + "\\n".join(order.closing(old, data)))\n        if not trial:\n', source)
        text = order.text()
        self.assertIn("If it says NO NUMBER", flat(text))
        self.assertIn("your numbers must now stand in the brackets", flat(text))
        self.assertEqual(flat(text)[-len(order.TELL) - 95:].split("AFTER EVERY TYPED NUMBER ")[1], f"{order.TELL} Until then a later change to the project can lose them.")

    def test_closing_list(self):
        """The page names no coupon to print again: that list would be the one of the old numbers. It sends the owner to the last line of the export, which
        is made from the files. test_limits compares order.again() with the solids."""
        old = mjcf.manifest()
        self.assertEqual(order.changed(old, old), ([], []))
        for k, (a, b) in P.LIMITS.items():
            for v in (a, b, round(.5 * (a + b), 3), *P.TRY.get(k, ())):
                with mock.patch.object(P, k, v):
                    text = order.text()
                    part = text[text.index("3. NEW FILES"):text.index("4. ONE SLIM HAND")]
                    self.assertEqual(re.findall(r"coupon_\w+|\b(?:gear|rack|sleeve|cap)\d", part), [], (k, v))
                    self.assertIn(f'The last line begins with "{order.AGAIN}"', part)
                    new = copy.deepcopy(old)
                    for n in order.again(k):
                        new["coupons"][n]["stl_sha256"] = "another file"
                    new["hands"]["slim"]["parts"]["finger"]["stl_sha256"] = "another file"
                    self.assertEqual(order.changed(old, new), (sorted(order.again(k)), ["slim/finger"]), (k, v))
        for k, v, want in (("GEAR_PLAY", .35, {"coupon_gear3", "coupon_rack3", "coupon_pinion"}), ("CAP_CLEAR", .3, {"coupon_cap3"}), ("BORE", 6.5, {"coupon_sleeve4"})):
            with mock.patch.object(P, k, v):                    # the three that the page named wrongly until 23 December
                self.assertEqual(set(order.again(k)), want)

    def test_typing_slips(self):
        """A comma, an empty field or a second line ends in a sentence that names the line, in the page and in the export, and no file is written."""
        good = (HERE / "params.py").read_text()
        self.assertEqual((order.slips(good), set(order.TYPED)), ([], set(P.LIMITS)))
        line = {k: next(i for i, x in enumerate(good.splitlines(), 1) if x.startswith(f"{k} = ")) for k in order.TYPED}
        change = lambda k, v: re.sub(rf"(?m)^{k} = [\d.]+", f"{k} = {v}", good)
        for k in order.TYPED:
            for v in ("6.3", "1350", ".2", "0."):
                self.assertEqual(order.slips(change(k, v)), [], (k, v))
            for v in ("6,3", "1,350", "0,05", "1350 g", "1500 x 380 / 420", "1.350.", "- 1", "nan"):
                (found,) = order.slips(change(k, v))
                self.assertTrue(found.startswith(f"Line {line[k]}: {k} = {v} is not one number") and "without a comma" in found, found)
            (found,) = order.slips(change(k, ""))
            self.assertTrue(found.startswith(f"Line {line[k]}: {k} has no number"), found)
            for text, count in ((good + f"{k} = 6.3\n", 2), (good.replace(f"\n{k} = ", f"\n#{k} = "), 0)):
                (found,) = order.slips(text)
                self.assertIn(f"{count} lines begin with", found)
        self.assertIn("can't be read", order.slips(good + "HANDS = (\n")[0])
        self.assertIn("can't be read", order.slips(change("BORE", "09"))[0])
        self.assertEqual(len(order.slips(change("BORE", "6,3").replace("\nSEAT = 9.1", "\nSEAT = "))), 2)
        for name, a, b in (("TRY", "BORE=(6.1, 6.2, 6.3, 6.4)", "BORE=(6.3)"), ("TRY", "BORE=(6.1, 6.2, 6.3, 6.4)", "BORE=6.3"), ("TRY", "BORE=(6.1, 6.2, 6.3", "BORE=(6.1, 6,2, 6.3"),
                           ("TRY", "BORE=(6.1, 6.2, 6.3, 6.4), ", ""), ("TRY", "6.3, 6.4)", "6.3, 64)"), ("TRY", "TRY = dict(", "TRY = (0, "), ("LIMITS", "BORE=(6., 6.5)", "BORE=(6.3)"),
                           ("LIMITS", "BORE=(6., 6.5)", "BORE=(6., 6,5)"), ("LIMITS", "BORE=(6., 6.5)", "BORE=(6.5, 6.)"), ("LIMITS", "E_PETG=E_RANGE", "E_PETG=E_RANG"),
                           ("LIMITS", "HORN=(6.8, 7.2)", "HORN=(6.8 mm, 7.2)")):
            self.assertEqual(good.count(a), 1, a)
            (found,) = order.slips(good.replace(a, b))
            at = next(i for i, x in enumerate(good.splitlines(), 1) if x.startswith(f"{name} = "))
            self.assertRegex(found, "can't be read. Undo" if "mm" in b or b == "TRY = (0, " else f"Line {at}: {name} can't be used. Undo what was changed there")
        self.assertIn("TRY can't be used", order.slips(good.replace("\nTRY = ", "\n#TRY = "))[0])
        with tempfile.TemporaryDirectory() as folder:
            here = Path(folder) / "hardware/hand"
            shutil.copytree(HERE, here, ignore=shutil.ignore_patterns("__pycache__", "tests", "jobs", "*.csv"))
            (Path(folder) / "cadquery.py").write_text("")       # the export asks for the kernel before it looks at the numbers, and stops at them
            env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONDONTWRITEBYTECODE="1")
            for text, words in ((change("E_PETG", "1,350"), f"Line {line['E_PETG']}: E_PETG = 1,350 is not one number"), (change("E_PETG", ""), "E_PETG has no number"),
                                (good.replace("BORE=(6.1, 6.2, 6.3, 6.4)", "BORE=(6.3)"), "TRY can't be used"), (good.replace("BORE=(6., 6.5)", "BORE=(6.3)"), "LIMITS can't be used"),
                                (change("E_PETG", "420"), "E_PETG = 420 is outside the page's range")):
                (here / "params.py").write_text(text)
                for module in ("order", "export") if "outside" not in words else ("order",):         # past the numbers the export needs the real kernel
                    done = subprocess.run([sys.executable, "-m", f"hardware.hand.{module}", *(("--write", "out") if module == "order" else ("--out", "out"))],
                                          cwd=folder, env=env, capture_output=True, text=True)
                    self.assertEqual((done.returncode, done.stdout, (Path(folder) / "out").exists()), (1, "", False), done.stderr)
                    self.assertIn(words, done.stderr)
                    self.assertNotIn("Traceback", done.stderr)

    def test_coupons_follow_a_typed_number(self):
        """Whatever is typed is one of the sizes on the coupon plates, and the page says which. test_limits compares with the solids."""
        for k, sizes in P.TRY.items():
            self.assertEqual(P.tries(k), sizes)
            self.assertTrue(P.LIMITS[k][0] <= min(sizes) and max(sizes) <= P.LIMITS[k][1], k)
            for v in (*P.LIMITS[k], *sizes, round(.5 * sum(P.LIMITS[k]), 3)):
                with mock.patch.object(P, k, v):
                    now = P.tries(k)
                    self.assertIn(v, now)
                    self.assertEqual((len(now), list(now)), (len(sizes), sorted(set(now))), (k, v))
                    self.assertEqual(now[order.number(k) - 1], v)
                    self.assertIn(f"= {', '.join(f'{x:g}' for x in now)}.", flat(order.text()))
        made = set(mjcf.manifest()["coupons"])
        for k in P.LIMITS:
            self.assertTrue(order.again(k) and set(order.again(k)) <= made, k)
        with mock.patch.object(P, "GEAR_PLAY", .35):
            self.assertIn("rack 3 on the two", flat(order.text()))

    def test_first_finger(self):
        """The long rack goes in first. The other way round it runs into the finger that is in already."""
        for name, h in P.HANDS.items():
            first = mjcf.manifest()["hands"][name]["first_finger"]
            self.assertEqual({k for k, v in first[P.FIRST].items() if v}, set())
            self.assertEqual(set(first["l"]), {str(round(o)) for o in (*P.INSERT, 2 * P.MARK * P.PITCH)})
            self.assertGreater(first["r"]["88"], 1.)
            text, (a, b) = order.assembly(), P.rack_y(h, 1)
            self.assertIn(f"{b - a:.1f} mm {name}", text)
            a, b = P.rack_y(h, -1)
            self.assertIn(f"{b - a:.1f} mm {name}", text)

    def test_plates(self):
        """Every piece lies on the bed, off the corner and the front strip, and no two brims touch. Beside each plate is its picture."""
        data = mjcf.manifest()
        (w, d), (cx, cy), front = data["bed"]["size_mm"], data["bed"]["corner_mm"], data["bed"]["front_mm"]
        self.assertEqual((w, d), (256., 256.))
        seen = {}
        for plate, x in data["plates"].items():
            boxes = []
            for p in x["pieces"]:
                self.assertEqual(p["supports"], p["name"] in order.SUPPORTS)
                self.assertEqual(p["brim_mm"], order.BRIM if p["name"] in order.BRIMS else 0.)
                self.assertEqual(p["solid"], p["name"] in order.SOLID)
                (a, b), (c, e), m = p["x_mm"], p["y_mm"], p["brim_mm"]
                self.assertTrue(a - m >= 0. and b + m <= w and c - m >= front and e + m <= d, (plate, p))
                self.assertTrue(a - m >= cx or c - m >= cy, (plate, p))
                boxes.append((a - m, b + m, c - m, e + m))
                seen.setdefault(plate.split("_")[0], []).append(p["name"])
            for p, q in combinations(boxes, 2):
                self.assertGreaterEqual(max(q[0] - p[1], p[0] - q[1], q[2] - p[3], p[2] - q[3]), 2., plate)
        for hand, x in data["hands"].items():
            self.assertEqual(sorted(seen[hand]), sorted(n for n, p in x["parts"].items() for _ in range(p["count"])))
        self.assertEqual(sorted(seen["coupons"]), sorted(data["coupons"]))
        self.assertEqual([p["name"] for p in data["plates"]["coupons_petg_2"]["pieces"]], list(order.WRIST)[::-1])          # they need bought parts and another infill
        for name in ("slim_petg_1", "slim_petg_2", "slim_tpu_1", "coupons_petg_1", "coupons_petg_2", "coupons_tpu_1"):
            self.assertIn(name, order.text())
            self.assertIn(name, data["plates"])

    def test_axle_joint(self):
        """A calculation, not a measurement. The worst case holds half as much again as the largest metered load of a robot that never tips over in its run. It does NOT hold that of one
        that tips over, and it survives no fall. The M6 keeps the joint closed in the runs that delivered, not in every crash."""
        load, over, clean, holds, shut = joint.seat_load(), joint.seat_load("tips"), joint.seat_load("delivered"), joint.allowed(), joint.tension(.7)
        self.assertEqual((round(load, 1), round(over, 1), round(clean, 1)), (8.6, 32.8, 3.8))
        older = dict(wrist.TOP[0], at=53.2)
        with mock.patch.object(wrist, "TOP", (older,)):
            self.assertAlmostEqual(joint.seat_load("tips"), older["bend"] + 2.4e-3 * older["side"], 6)  # the seat moved back, away from the force
        early = [dict(older, bend=b, tips=tips, t=1.) for b, tips in ((9., 2.), (5., None))]
        with mock.patch.object(wrist, "TOP", early):                                                    # a load before the robot tips over is one of a run in which it does
            self.assertLess(joint.seat_load(), 9.)
        for metal in joint.YIELD:
            self.assertGreater(min(joint.allowed(metal).values()), joint.SAFETY * load, metal)
        self.assertLess(min(holds.values()), over)                                                      # not covered, and the page says so
        opens = joint.opens(shut)
        self.assertTrue(clean < opens < load < joint.stretches(shut) < holds["m6"])                     # it opens in a crash, but the screw isn't stretched
        self.assertEqual(joint.lifted(.99 * opens, shut), 0.)
        self.assertTrue(0. < joint.lifted(load, shut) < .5)
        self.assertAlmostEqual(joint.lifted(joint.stretches(shut), shut), .5, delta=.02)
        for k, v in joint.best().items():
            self.assertGreater(v, holds[k])
        self.assertGreater(joint.axle(300.), min(holds.values()))                                       # a mild steel shaft
        *others, drawn, nylon = joint.ideas()
        self.assertEqual(drawn[1], min(holds.values()))
        for name, bend, gap, _ in others:
            self.assertTrue(bend < joint.SAFETY * load and gap < clean, name)
        self.assertGreater(joint.nylon(joint.NYLON[1])[1], min(holds.values()))                         # a weak point that may be the strongest piece
        for hit in joint.HITS:
            self.assertGreater(joint.fall(hit)[1], min(holds.values()))
            self.assertAlmostEqual(joint.fall(hit, joint.survives(hit, 7.))[1], 7.)
        self.assertTrue(1.2 * load < joint.pull() < .8 * min(joint.allowed("6061-T6").values()))        # the coupon proves this load and isn't harmed by it
        self.assertLess(joint.pull(), over)                                                             # but not the load of a robot that tips over
        self.assertGreater(joint.foot(joint.WORST[1]), min(holds.values()))                             # and its foot is stronger than the palm
        self.assertGreaterEqual(P.FOOT["clamp"], P.PALM_Y + 4.)
        self.assertGreaterEqual(P.SERVO_REAR - P.METAL_FRONT, P.PLUG_ROOM)
        self.assertAlmostEqual(P.WEB / P.LAYER, round(P.WEB / P.LAYER), 6)
        floor, head = joint.pressure(0., 1000.)
        self.assertAlmostEqual(floor, 1000. / (np.pi * (6.**2 - 2.7**2)), 1)
        self.assertAlmostEqual(head, 1000. / (np.pi * (4.65**2 - 2.7**2)), 1)
        self.assertIsNone(joint.pressure(20., 1000., False))                                            # nothing pulls on the floor: with this tension the axle tips over
        data, page, steps = mjcf.manifest(), flat(order.text()), flat(order.assembly())
        for part in (*(data["coupons"][n] for n in order.WRIST), *(h["parts"]["palm"] for h in data["hands"].values())):
            self.assertTrue(part["solid"] and part["print_g"] == part["solid_g"])
        self.assertIn(f"{joint.LEVER:.0f} mm from the printed back. Pull slowly to {joint.PASS:g} KILOGRAMS", page)
        self.assertIn("Sparse infill density 100%, answer Yes as for TPU: palm, coupon_wrist and coupon_foot", page)
        self.assertIn(f"holds {int(min(holds.values()))} N m of bending. In the {wrist.RUNS} simulated runs that were metered, the largest load of a robot that never tipped over was {load:.1f}. "
                      f"Other runs can ask for more. A ROBOT THAT TIPS OVER IS NOT COVERED: there {over:.1f} was metered, and the palm can break", steps)
        self.assertIn(f"Above {opens:.1f} N m the axle lifts off the metal at one edge. By calculation that does no harm once, but it wears the joint if it comes again and again. "
                      f"The metered runs that did their task stayed below it, at {clean:.1f}", steps)
        self.assertIn(f"{joint.pull() / load:.1f} times the largest load of a robot that never tipped over in the {wrist.RUNS} simulated runs that were metered, {load:.1f}. "
                      f"A robot that tips over is not covered: there {over:.1f} was metered", page)
        for words in (page, steps, flat(joint.text())):                                                 # a list of runs is no limit
            self.assertNotRegex(words, r"asked for [\d.]+ at most|on its wheels")
        self.assertIn("hold the nut from the front with long-nose pliers", steps)
        bit = next(r for r in price.rows() if r["id"] == "countersink")                                 # no shop for so small a plate: by hand
        self.assertEqual(bit["group"], "test")
        self.assertLessEqual(2. * (3.2 + P.SINK), float(re.search(r"([\d.]+) mm", bit["component"])[1]))
        self.assertIn("First countersink the middle hole of the plate by hand", steps)

    def test_axle_joint_in_solid_elements(self):
        """The numbers of joint.PER_NM for both hands, about four minutes: held by the four M3 alone, and nothing that touches can pull. The coupon is the palm of the slim hand."""
        rows = [r for hand in P.HANDS for r in joint.solid(hand, size=5.)]
        self.assertEqual(len(rows), 18)
        for k, v in joint.PER_NM.items():
            most = max(r[k] for r in rows)
            self.assertTrue(.75 * v < most < v, (k, v, most))
        self.assertGreater(joint.GIVES, joint.PER_NM["tilt"])
        self.assertLess(max(r["metal"] for r in rows) * min(joint.allowed().values()), joint.YIELD["6061-T6"])      # the plate, everywhere
        wide = mock.patch.object(P, "WINDOW", (57., 79., 13., 67., .1))                                 # what a separate checker found, and worse: no strip at all between the windows
        with wide:                                                                                     # so the model would have shown it
            self.assertGreater(max(r["across"] for r in joint.solid(levers=(130.,), size=5.)), 1.1 * joint.PER_NM["across"])

    def test_coupon_of_the_wrist(self):
        """It is the palm of the slim hand, whatever is typed for CASE_CLEAR, and its foot sits where the frame does."""
        data, near = mjcf.manifest(), lambda a, b: self.assertAlmostEqual(a, b, delta=.005 * b)
        near(data["coupons"]["coupon_wrist"]["volume_mm3"], data["hands"]["slim"]["parts"]["palm"]["volume_mm3"])
        y, z = P.palm_screws(P.SLIM)
        self.assertTrue(P.FOOT["hole"][0] + 5. < y < P.FOOT["clamp"] - 5. and P.FOOT["hole"][1] + 5. < z < P.FOOT["wide"] - 5.)
        self.assertTrue(83. < P.PALM[3] + P.FOOT["under"] - 12. < P.NUT[0])                             # the same M3x12 fills its nut

    def test_working_loads(self):
        """Which loads came after a run had gone wrong, and a table that says so."""
        self.assertEqual([r["bend"] for r in wrist.TOP], sorted((r["bend"] for r in wrist.TOP), reverse=True))
        self.assertEqual([r["request"] for r in wrist.TOP if r["wrong"] is None or r["t"] < r["wrong"]], [121, 22, 13, 7])
        self.assertEqual([r["request"] for r in wrist.TOP if r["tips"] is not None], [88, 14, 58, 76, 121, 144, 119, 56, 47])
        self.assertEqual([r["request"] for r in wrist.TOP if r["tips"] is not None and r["t"] < r["tips"]], [14, 76])   # still counted as a run that tips over
        self.assertEqual(len({r["request"] for r in wrist.TOP}), len(wrist.TOP))
        self.assertEqual({r["controller"] for r in wrist.TOP}, {"known", "camera"})
        run = lambda accident, drop: dict(metrics=dict(observed=dict(accident_s=accident, drop=drop)))
        self.assertEqual([wrist.wrong(run(*x)) for x in ((None, None), (3., None), (3., dict(t=2.)), (None, dict(t=5.)))], [None, 3., 2., 5.])
        self.assertEqual([wrist.when(1., x).split(",")[0] for x in (None, 2., .5)], ["never went wrong", "BEFORE it went wrong", "after it went wrong"])

    def test_lists(self):
        """Three robots on the same request, one after the other, and the files hold what the code writes."""
        lists = reach.physics()
        rows = lists["hand_350"]
        self.assertEqual(len(rows), 3 * 350)
        for a, b, c in zip(*(rows[i::3] for i in range(3))):
            self.assertEqual([(r["body"], r.get("hand")) for r in (a, b, c)],
                             [("outboard155", None), ("outboard155_flat", "cad_pair"), ("outboard155_flat", "cad_broad")])
            self.assertEqual(len({(r["set"], r["index"]) for r in (a, b, c)}), 1)
        for name, want in lists.items():
            self.assertEqual([json.loads(x) for x in (HERE / "jobs" / f"{name}.jsonl").read_text().splitlines()], want)

    def test_robot_edit(self):
        """The hand fits the G7 robot, keeps the names the planner reads, and leaves the default model alone."""
        from fable import g7, hardware, world
        from robot import home_domain as domain, home_room, pad_shape, series
        case = dict(next(c for c in g7.requests({"cup"}, {"same"}, [0])), mode="M")
        c = world.settings(case, domain.conditions(case))
        plan = world.stub_plan()
        _, machine, _, before, _ = hardware.build(c, plan)
        self.assertEqual({machine.geom(k).name[2:] for k in pad_shape.aliases(machine)}, {"strip", "nose"})
        self.assertRaises(ValueError, mjcf.edit, ET.fromstring("<mujoco/>"), "slim")     # a lock that nobody would update
        known, mobile = set(hardware.VARIANTS), home_room.mobile
        with onrobot.installed():
            self.assertEqual(hardware.build(c, plan)[3], before)
            for name, width in (("hand_pair", 64.), ("hand_broad", 104.), ("hand_pair_rigid", 64.), ("hand_pair_free", 64.)):
                b, m = hardware.build(dict(c, variant=name), plan)[:2]
                self.assertEqual((b.jaw_series.spring, b.jaw_series.force), ("hand", mjcf.FORCE))
                self.assertGreaterEqual(float(m.tendon_stiffness[m.tendon("aprimary").id]), 2e3 * P.K_DRIVE)
                self.assertEqual(len(mjcf.Lock(m).toes), 4 * (name in ("hand_pair", "hand_broad")))
                self.assertAlmostEqual(2e3 * m.geom("alpad").size[2], width)
                self.assertAlmostEqual(2e3 * m.geom("apalm").size[1], 160.)
                self.assertEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, "algive") >= 0, name != "hand_pair_rigid")
                for tag in "ab":
                    hand = "slim" if tag == "a" and "pair" in name else "broad"
                    want = sum(b["g"] for b in mjcf.manifest()["hands"][hand]["bodies"].values())
                    names = [tag + s for s in ("wrist", "rotor", "lfinger", "rfinger")] + [n for n in (tag + "sled", tag + "ltip", tag + "rtip")
                             if mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, n) >= 0]
                    self.assertAlmostEqual(1e3 * sum(float(m.body(n).mass[0]) for n in names), want, delta=.1)
                self.assertEqual({m.geom(k).name[2:] for k in pad_shape.aliases(m)}, {"strip", "nose"})
        self.assertEqual((set(hardware.VARIANTS), home_room.mobile, series.EFFICIENCY), (known, mobile, P.EFFICIENCY))

    def test_sprung(self):
        """The present robot's hand with the printed toe: places from the CAD, mass and tip as before, heel fixed, toe locked by a squeeze."""
        from fable import g7, hardware, world
        from robot import home_domain as domain
        with mock.patch.dict(hardware.VARIANTS):
            self.assertEqual((sprung.install(), sprung.install()), ("sprung", "sprung"))
            self.assertEqual((sprung.STIFFNESS, sprung.TRAVEL), (1400., .003))
            case = dict(next(c for c in g7.requests({"cup"}, {"same"}, [0])), mode="M")
            c, plan = world.settings(case, domain.conditions(case)), world.stub_plan()
            a = hardware.build(c, plan)[1]
            with onrobot.installed():
                self.assertNotIn("hand_pair+sprung", hardware.VARIANTS)
                b = hardware.build(dict(c, variant="sprung"), plan)[1]
        cad = mjcf.manifest()["hands"]["broad"]["measured"]
        self.assertAlmostEqual(a.body_mass.sum(), b.body_mass.sum(), 9)
        self.assertEqual(len(mjcf.Lock(b).toes), 4)
        for f in ("al", "ar", "bl", "br"):
            face = lambda m, n, end: 1e3 * (m.geom(f + n).pos[0] + end * m.geom(f + n).size[0])
            self.assertAlmostEqual(face(b, "pad", 1), P.HEEL_END, 6)
            self.assertAlmostEqual(face(b, "strip", -1), P.CAP, 6)
            self.assertLess(abs(face(b, "strip", -1) - cad["strip"][0]), .05)
            self.assertAlmostEqual(face(b, "strip", 1), face(a, "strip", 1), 6)
            self.assertAlmostEqual(face(b, "nose", 1), P.TIP, 6)
            self.assertAlmostEqual(face(b, "pad", -1), face(a, "pad", -1), 6)
            self.assertEqual([b.body(b.geom(f + n).bodyid[0]).name for n in ("pad", "strip", "nose")], [f + "finger", f + "tip", f + "tip"])
            np.testing.assert_allclose(b.joint(f + "give").range, [-.003, .0004])
            self.assertAlmostEqual(1e3 * b.body(f + "tip").mass[0], mjcf.body("broad", f[1] + "tip")[0], 6)

    def test_friction_rule(self):
        """Factor 1 writes nothing. Another factor changes the toe contacts only."""
        self.assertEqual(mjcf.pairs(["alstrip"], ["wall0"], .63, 1.), [])
        node = ET.fromstring(mjcf.pairs(["alstrip"], ["wall0"], .63, 1.5)[0])
        self.assertAlmostEqual(float(node.get("friction").split()[0]), .945)
        for factor, want in ((1., .441), (1.5, .6615)):
            b = grip.Bench(dict(object="mug", hand="slim", spring="off", mu=.7, factor=factor), 0)
            for a, x in zip("xyz", .07 * b.start["a"][1][:, 0]):
                b.v.joint("a" + a).qpos[0] = x
            for s in "lr":
                b.v.joint("a" + s).qpos[0] = .5 * .077 - .0003
            mj.mj_forward(b.m, b.v)
            seen = {"toe": set(), "heel": set()}
            for i in range(b.v.ncon):
                names = {b.m.geom(int(g)).name for g in b.v.contact.geom[i]}
                kind = "toe" if names & {"alstrip", "arstrip"} else "heel" if names & {"alpad", "arpad"} else None
                if kind:
                    seen[kind].add(round(float(b.v.contact.friction[i, 0]), 6))
            self.assertEqual(seen, {"toe": {want}, "heel": {.441}})

    def test_spring(self):
        """Statics only: 1.4 N/mm, and stops at 3 mm."""
        j = free_hand("slim").joint("algive")
        self.assertAlmostEqual(float(j.stiffness[0]), 1400.)
        np.testing.assert_allclose(j.range, [-.003, .0004])

    def test_lock_follows_the_squeeze(self):
        """A squeeze sets the friction of the slide, a push on the end of the toe does not."""
        m = free_hand("slim", "lock")
        self.assertEqual(len(mjcf.Lock(m).toes), 2)
        self.assertEqual(mjcf.Lock(free_hand("slim")).toes, [])
        for box, squeezed in (('pos=".175 0 .0" size=".004 .01 .02"', True), ('pos=".1935 0 0" size=".01 .03 .02"', False)):
            b = Build(DESIGNS["outboard155"], grip.DT)
            mjcf.bench(b, "a", "slim", [0., 0., 0.], [1., 0., 0., 0.], .0199, "lock")
            b.bodies.append(f'<geom name="wall" type="box" {box}/>')
            m = mj.MjModel.from_xml_string(b.xml())
            v = mj.MjData(m)
            for name, q in b.start.items():
                v.joint(name).qpos[0] = q
            mj.mj_forward(m, v)
            lock = mjcf.Lock(m)
            lock(m, v)
            self.assertGreater(v.ncon, 0)
            for s in "lr":
                got = float(m.dof_frictionloss[m.joint("a" + s + "give").dofadr[0]])
                self.assertEqual(got > .01, squeezed, (box, got))
            if squeezed:
                self.assertAlmostEqual(got, P.lock_share() * lock.force[1], 9)

    def test_bench_holds_a_spoon(self):
        """One short physics run, about 3 s."""
        r = grip.one(dict(object="spoon", hand="slim", seeds=[0]))["runs"][0]
        self.assertTrue(r["delivered"], r["event_s"])
        self.assertEqual((r["source"], r["condition"]["mu_scale"]), ("sim", .7))
        self.assertLess(r["metrics"]["slides_at_N"], r["metrics"]["force_N"])

    def test_slides_where_friction_says(self):
        """The cuff creeps all the time and still reads its weight over friction. A light spoon reads high, by less than .3 N. About 10 s."""
        for item, low, high in (("cuff", .95, 1.05), ("mug", .9, 1.2)):
            m = grip.one(dict(object=item, hand="slim", seeds=[0]))["runs"][0]["metrics"]
            self.assertTrue(low <= m["slides_at_N"] / m["needs_N"] <= high, (item, m["slides_at_N"], m["needs_N"]))
            if item == "cuff":
                self.assertGreater(m["creep_mm_s"], .2)             # .3 mm of drift, the old measure, came after a second at any force
        r = grip.one(dict(object="cuff", hand="slim", seeds=[0], mu=.02))["runs"][0]
        self.assertEqual((r["delivered"], r["metrics"]["slides_at_N"]), (False, None))

    def test_bench_jobs(self):
        """Every object also without friction to speak of."""
        jobs = list(grip.jobs())
        self.assertEqual(len(jobs), 24)
        cases = [c for j in jobs for c in j["cases"]]
        self.assertEqual({(c["object"], c["hand"]) for c in cases if c.get("mu") == .02}, set(product(grip.OBJECTS, P.HANDS)))

    def test_closing_law(self):
        """Quick for 9 mm, slow until the fingers stop, then to the force asked for, up or down, in .2 s. That fits in the planner's 1.7 s as long as the fingers have 13 mm to go.
        In handoffs 10 and 145 of dev150 the second hand has 23 to 27 mm to go a side, in 40 and 100 the first hand 25 to 26. The programs reckoned with 15 mm/s all the way, so the first
        hand let go .4 and .7 s before the second one touched, or lifted before it held: the carton fell 40 to 60 mm, or stayed behind. Pads, friction and force had no part in it. Since
        round 5 of package 3 the program waits for Closing.times, see test_a_program_waits_for_the_hand."""
        for force in (5., 19.):
            law, gap, sent = mjcf.Closing(), .02, []
            for _ in range(340):                            # 1.7 s, the planner's time for a grip
                sent.append(law(gap, force))
                gap = max(.0065, gap - .005 * (.015 if sent[-1] == law.QUICK else .0058))
            self.assertEqual((sent[0], sent[139], sent[-1]), (law.QUICK, law.SLOW, force))
            self.assertLess(max(sent), 19.1)

    def test_the_hand_opens_as_wide_as_it_is_asked(self):
        """Both hands on the simulated robot, 2.5 s after they were asked to open from the start and again after a grip. Without the law they stand 3.1 mm short here, and
        the slim one stood 2.0 to 2.3 mm short in scored runs. The scorer takes a fingertip that feels with a hand 2 mm too narrow for an accident: 34 of 188 touches in p3i-score, 10 of
        the 19 runs that this hand lost there against the common one. About 11 s."""
        import bodies
        from unittest.mock import patch
        from fable import world
        from fable.program import Program
        from rig import api, g7
        from score import observe, sets
        room = sets.request("dev150", 0)["room"]
        short = {}
        with bodies.using("outboard155_flat", "cad_pair"):
            w = world.World(world.settings(dict(bodies.settings("outboard155_flat", "cad_pair"), task=room["item"], mode="M", seed=0), room))
            stow = np.stack([w.stow["a"], w.stow["b"]])
            prog = Program(w.c, w.arms, np.tile(w.b.d.velocity, (2, 1)), stow)
            prog.gap = .104
            for name in ("Grip", "Lift", "Place", "Release", "Withdraw", "Settle"):
                prog.add(name, 2., grip="a" * (name in ("Grip", "Lift", "Place")))
            prog.finish()
            for most in (mjcf.Opening.MOST, 0.):
                with patch.object(mjcf.Opening, "MOST", most):
                    r = g7.G7Robot(prog.c, prog, stepper=g7.STEPPERS["c"])
                    r.connect()
                    r.enable()
                    joints = [[r.m.joint(t + k).qposadr[0] for k in "lr"] for t in "ab"]
                    for n in range(1400):
                        t = round(.005 * n, 7)
                        jaw = {k: api.Grip(prog.gap, 12. if 2.5 <= t < 4. else None) for k in "ab"}
                        r.step(api.Command(t=t, q=dict(a=stow[0], b=stow[1]), jaw=jaw, base=(0., 0.), phase="Grip"))
                        if n in (499, 1399):
                            short.setdefault(most, []).append(1e3 * (prog.gap - r.v.qpos[joints].sum(1)))
        self.assertLess(np.abs(short[mjcf.Opening.MOST]).max(), .5, short)
        self.assertGreater(np.max(short[0.]), 1e3 * observe.REAL, short)

    def test_the_opening_law_adds_little_and_only_near_the_goal(self):
        law = mjcf.Opening()
        self.assertEqual(law(.05, [.02]), .05)              # on the way there nothing is added
        for _ in range(4000):
            asked = law(.05, [.0488, .0495])
        self.assertAlmostEqual(asked, .05 + law.MOST)       # it never runs away from a finger that can't move
        self.assertEqual(law(.03, []), .03 + law.MOST)      # both hands closed: nothing to learn
        for _ in range(4000):
            asked = law(.05, [.0505])
        self.assertEqual(asked, .05)

    def test_the_hand_is_as_quick_as_it_says(self):
        """Both hands on the simulated robot, closing on nothing from 97 mm: at every opening they are there before Closing.times says, and by less than 0.2 s. About 10 s."""
        import bodies
        from fable import kin, world
        from fable.program import Program
        from rig import api, g7
        from robot import home_domain as domain
        from score import sets
        room = sets.request("dev150", 0)["room"]
        with bodies.using("outboard155_flat", "cad_pair"):
            own = bodies.settings("outboard155_flat", "cad_pair")
            self.assertEqual(own["closing"], mjcf.Closing.times())
            w = world.World(world.settings(dict(own, task=room["item"], mode="M", seed=0), room))
            stow = np.stack([w.stow["a"], w.stow["b"]])
            prog = Program(w.c, w.arms, np.tile(w.b.d.velocity, (2, 1)), stow)
            prog.gap = .104
            for name, seconds in (("Grip", 5.), ("Lift", .5), ("Place", .5), ("Release", 1.), ("Withdraw", .5), ("Settle", .5)):
                prog.add(name, seconds, grip="a" * (name in ("Grip", "Lift", "Place")))
            prog.finish()
            for force in (5., 19.):
                r = g7.G7Robot(prog.c, prog, stepper=g7.STEPPERS["c"])
                r.connect()
                r.enable()
                joints = [[r.m.joint(t + k).qposadr[0] for k in "lr"] for t in "ab"]
                seen = []
                for n in range(960):
                    t = round(.005 * n, 7)
                    r.step(api.Command(t=t, q=dict(a=stow[0], b=stow[1]), jaw={k: api.Grip(prog.gap, force) for k in "ab"}, base=(0., 0.), phase="Grip"))
                    seen.append([t + .005, *(.5 * r.v.qpos[joints].sum(1))])
                seen = np.array(seen)
                gone = seen[0, 1:] - seen[:, 1:]
                for way in (.004, .009, .013, .020, .027, .033):
                    for k, hand in enumerate(("slim", "broad")):
                        there = float(seen[np.argmax(gone[:, k] >= way), 0])
                        said = prog.shut("Grip", 0., prog.gap - 2. * way) - own["closing"]["press_s"]
                        self.assertTrue(there <= said <= there + .2, (hand, force, way, there, said))

    def test_a_program_waits_for_the_hand(self):
        """With the data of this hand the grip of a program gets the time that the hand needs, and only where the usual time is too short. Without them nothing changes."""
        from fable.program import Program
        times = mjcf.Closing.times()
        arms = {}
        plain, own = (Program(dict(room={}, **more), arms, np.ones((2, 6)), np.zeros((2, 6))) for more in ({}, {"closing": times}))
        plain.gap = own.gap = .104
        self.assertEqual(plain.shut("Share", 2.3, .050), 2.3)
        self.assertEqual(plain.notes, {})
        self.assertEqual(own.shut("Grip", 1.7, .078), 1.7)      # 13 mm a side, as most grips
        self.assertEqual(own.notes, {})
        self.assertAlmostEqual(own.shut("Share", 2.41, .050), .1 + .6 + .018 / .0065 + .24)
        self.assertEqual(own.notes, {"closing_s": {"Share": [2.41, 3.71]}})

    def test_bench_feels_the_speed(self):
        """What the old program did to a spoon shows, and the slow approach is gentler. Nothing holds a mug without friction."""
        slow, fast = (grip.one(dict(object="spoon", hand="slim", seeds=[0], close=c, force=19.))["runs"][0]["metrics"] for c in ("slow", "fast"))
        self.assertLess(slow["hit_mm_s"], 7.)
        self.assertGreater(fast["hit_mm_s"], 12.)
        self.assertLess(slow["peak_close_N"], fast["peak_close_N"])
        self.assertFalse(grip.one(dict(object="mug", hand="slim", seeds=[0], mu=.02))["runs"][0]["delivered"])

    def test_notices(self):
        notice = (HERE / "NOTICE").read_text()
        for text in ("42b4e72ffc3777820dc9d307787ade6a4e7b5bab", "CERN-OHL-P-2.0", "Modified, 22 December 2026", "Copyright (c) 2025 Robonine"):
            self.assertIn(text, notice)
        self.assertIn("CERN Open Hardware Licence Version 2 - Permissive", (HERE / "LICENSE.CERN-OHL-P-2.0.txt").read_text())

    def test_printing_order(self):
        """The page names every coupon's number as params.py has it, and every object that needs supports or a brim exists."""
        text = order.text()
        for name in ("GEAR_PLAY", "SEAT", "CAP_CLEAR", "SLIDE", "THREAD3", "E_PETG", "BORE", "ROD_HOLE", "CASE_CLEAR", "HORN"):
            self.assertIn(name, text)
            self.assertIn(f"[{P.SHARED[name]:g}]", text)
        data = mjcf.manifest()
        made = {n for h in data["hands"].values() for n in h["parts"]} | set(data["coupons"])
        self.assertLessEqual(order.SUPPORTS | order.BRIMS | order.SOLID, made)
        self.assertEqual({n for h in data["hands"].values() for n, p in h["parts"].items() if p["supports"]}, {"frame"})
        self.assertEqual(data["print_settings"]["walls"], 4)
        for n, part in data["coupons"].items():
            self.assertTrue(part["try"], n)
        needs = {n for n, part in data["coupons"].items() if part["needs"] not in ("", "kitchen scales")}
        self.assertEqual(needs, {"coupon_frame", "coupon_pinion", "coupon_pocket", *order.WRIST, *(f"coupon_sleeve{i}" for i in (1, 2, 3, 4))})
        self.assertIn(f"{P.rod_length(P.SLIM):.0f} mm for the slim", order.assembly())
        self.assertEqual(data["coupon_fit"]["overlaps"], [])
        self.assertAlmostEqual(data["coupon_fit"]["rack_to_bearing"], P.BEARING_GAP, 2)

    def test_page_follows_the_numbers(self):
        """Paths on the page exist, and its numbers change with params.py."""
        text = order.text()
        self.assertEqual(order.PROJECT.name, "integration")         # the owner's checkout, whichever one wrote the page
        self.assertTrue((order.PROJECT / "hardware/hand/params.py").exists())
        self.assertIn(f"cd {order.PROJECT}\n", text)
        self.assertIn(f"--out {order.PRINTS} \\\n", text)
        self.assertTrue((ROOT / "hardware/hand/params.py").exists())
        for path in re.findall(r"/home/\S+", text):
            self.assertTrue(Path(path).is_absolute() and " " not in path)
        steps = flat(order.assembly())
        for w in ("M5x12", "M6x12", "fine saw", "ust mask", "FIRST the finger with the LONG rack", "ALL before", "address 40", "middle", "none on the plastic", "After a fall",
                  "SCS_ID = 1", "(11, 40, 128)", "(11, 40, 0)", "3 mm shaft", "/usr/bin/python3 change_id.py", "/usr/bin/python3 ping.py", "/usr/bin/python3 read.py",
                  "name 'sms_sts' is not"):
            self.assertIn(w, steps)
        self.assertRegex(steps, r"DEVICENAME stands in three files, change_id.py, ping.py and read.py, .* ALL THREE")
        self.assertRegex(steps[steps.index("15. "):], r"/usr/bin/python3, as in step 4.*with DEVICENAME and SCS_ID = 11 set")
        self.assertEqual([int(n) for n in re.findall(r"^ ?(\d+)\. ", order.assembly(), re.M)], list(range(1, 16)))
        at = lambda words: steps.index(words)
        self.assertLess(at("Slide each finger alone"), at("7. Gear."))
        self.assertLess(at("Numbers of the servos"), at("no plug can be reached later"))
        self.assertEqual(len(set(order.NUMBERS) - {1}), 6)
        for key in P.KEYS.values():
            self.assertIn(key, steps)
        with mock.patch.object(P, "BORE", 6.35), mock.patch.object(P, "KEYS", dict(P.KEYS, flat5="4 mm")), mock.patch.object(P, "MARK", 15):
            self.assertIn("[6.35]", order.text())
            self.assertIn("M5 countersunk 4 mm", flat(order.assembly()))
            self.assertIn("94 mm between the faces", flat(order.assembly()))
        with tempfile.TemporaryDirectory() as folder, mock.patch("sys.argv", ["order", "--write", folder]):
            order.main()
            self.assertIn(f"Print folder    {Path(folder).resolve()}", (Path(folder) / "PRINTING_ORDER.txt").read_text())

    def test_every_part_of_the_wrist_holds(self):
        """The parts from the axle to the forearm tube that have a row, at 1.5 times the largest load of a robot that never tips over and at all that the palm holds, each with 1.5 times the largest push.
        None is over its limit but those that yoke.GIVES names: the linings of the clutch, by the table that their friction comes from. What has no row at all stands in yoke.OPEN."""
        names = {r[0] for r in cell.margins() + yoke.margins()}
        for part in ("leaves", "bar", "M3 of the bar", "M5 of the bar", "M5 of the stack", "bracket", "tongue", "bearing plate", "spacers", "axle", "bearings 6801", "legs of the hub", "M6 of the pitch axis", "pitch wheels",
                     "bearings 609", "arms", "arms on cross plates", "cross plates", "spindle", "yaw bearings 6904", "yaw pulley", "yaw servo pulleys", "clutch", "bridge", "cage", "M5 of the cage", "pin of the cage", "pitch pinions", "pitch neck",
                     "cheeks", "case of a pitch servo", "case of a yaw servo", "roll wheel", "roll pinions", "roll horn set screws", "pitch horn set screws", "yaw belt", "stop of servo plate", "M5 of the servo plate"):
            self.assertIn(part, names)
        for case, most in (("largest", .9), ("x 1.5", .95), ("palm", 1.)):
            over = {r[:2]: r for r in cell.margins(case) + yoke.margins(case) if not 0. < r[2] < most * r[3]}
            self.assertEqual(set(over), set(yoke.GIVES), (case, over))
        self.assertEqual(yoke.GIVES, (("clutch", "pressure on the linings, by the table that their friction comes from"),))
        self.assertIn("OVER ITS LIMIT", yoke.__doc__)               # and it is said, not hidden
        self.assertIn("over the limit", yoke.OPEN["clutch"])
        breaks = next(r for r in yoke.margins("palm") if r[1] == "one strand, where it breaks")
        self.assertLess(breaks[2], .5 * breaks[3])
        for case in ("x 1.5", "palm"):                              # everything has the factor, the push too
            self.assertAlmostEqual(cell.cases()[case]["push"], joint.SAFETY * cell.PUSH)
        for words in ("clutch", "shafts of the servos", "gears of the servos", "cases of the servos", "belt", "teeth", "horns", "brake"):
            self.assertIn(words, yoke.OPEN)

    def test_clutch_of_the_yaw_joint(self):
        """A crash asks more of the yaw drive than its servos can give, and nothing behind the clutch gets it. Without the clutch the rows would fail again. By hand, from the numbers of the drawing."""
        r, small = 32 * 5. / (2. * np.pi), 26 * 5. / (2. * np.pi)
        stall = 2e3 * W.STALL_NM * r / small
        self.assertAlmostEqual(yoke.STALL, stall)
        self.assertGreater(1e3 * W.SLIP[0], 1.1 * stall)            # it never slips in work
        self.assertGreater(yoke.about_yaw("x 1.5"), 1e3 * W.SLIP[1])
        for case in ("x 1.5", "palm"):
            most = yoke.behind_clutch(case)
            self.assertAlmostEqual(most, 1e3 * W.SLIP[1] + .1 * 20.6 * (most / r + 120.), 6)              # linings, and the tape on which the belt presses the rim
            self.assertAlmostEqual(yoke.belt_pull(case), most / r + 120.)
        self.assertTrue(1.05 < 1e-3 * most / W.SLIP[1] < 1.15)
        mean, area, force, spring = yoke.clutch()
        self.assertAlmostEqual(area, np.pi * (20.6**2 - 15.4**2))   # the linings are wider than the hub, but only what lies on it counts
        self.assertGreater(force / area / yoke.PRESSED[0], 1.9)     # so far over the table that the friction comes from, and it has a woven lining that bears less: .83 is not the strictest number
        self.assertLess(yoke.ORGANIC, yoke.PRESSED[0])
        for text in (yoke.__doc__, yoke.OPEN["clutch"]):
            self.assertIn("organic", text)
            self.assertNotIn("strictest", text)
        self.assertLess(force / area * yoke.LINING[0] / yoke.LINING[1], yoke.PRESSED[1])
        self.assertAlmostEqual(yoke.wider(32), force / area, 1)
        self.assertLess(yoke.wider(), yoke.PRESSED[0])
        self.assertLess(2. * W.YAW_TURN * W.PULLEY["yaw"] / W.PULLEY["servo"], 360.)                       # why the yaw pulley alone can not have more teeth: the servo stays within one turn
        self.assertGreater(2. * W.YAW_TURN * 38. / W.PULLEY["servo"], 360.)
        self.assertAlmostEqual(2. * yoke.LINING[0] * force * mean, 1e3 * W.SLIP[1])            # two faces rub
        self.assertAlmostEqual(spring / 119., 1., 1)                # N at three quarters of its way, catalogue value of a 6 x 3.2 x .3 spring
        self.assertLess(yoke.WORK * 2e3 / small, 1e3 * yoke.ALL_DAY / small)
        with mock.patch.object(W, "SLIP", (8.2, 1e3)):              # a clutch that is stuck
            over = {(a, b) for a, b, v, limit, _ in yoke.margins("palm") if v > limit}
        self.assertTrue({("yaw belt", "one strand, what the catalogue allows"), ("case of a yaw servo", "three 2 mm screws hold its torque alone")} <= over, over)
        ways = yoke.ways()
        self.assertGreaterEqual(len(ways), 4)
        self.assertEqual([way for way, (rows, *_) in ways.items() if all(a < b for a, b, _ in rows.values())], [next(iter(ways))])           # only the one that is drawn holds
        said = " ".join(yoke.__doc__.split())
        for words in ("THE PROGRAM DOES NOT NOTICE", "WITHOUT POWER THE HAND FALLS", "over the limit and not just at it", "neither a turn against a stop before work nor a look at the load of the yaw servos exists"):
            self.assertIn(words, said)
        self.assertNotIn("knock on a hand", said)
        self.assertLess(yoke.idle(), .1 * W.SLIP[0])                # without the lock pin the belt comes along when somebody turns the hand back

    def test_stop_of_the_servo_plate(self):
        """What holds the plate of the yaw servos against the belt, by hand: no friction, and one of its two screws is enough. The nut touches with its round face."""
        rows = {r_[1]: r_ for r_ in yoke.stop("palm")}
        half, flat = W.SHEET8 / 2., W.JACK["slot"]
        z = (np.arange(4000) + .5) / 4000. * half
        area = 4. * np.mean(np.sqrt(3.45**2 - z**2) - flat) * half  # a round face of 6.9 mm on the edge of a sheet, a slot in the middle
        self.assertAlmostEqual(rows["the round face of one nut on the edge of its pocket"][2] / (yoke.belt_pull("palm") / area), 1., 3)
        self.assertGreater(joint.tension(1.3, yoke.ARMS, 5.) / yoke.face(2.75, W.SHEET4, yoke.NUT_FACE), 3. * joint.YIELD["6061-T6"])         # why a washer lies under the nuts of the arms
        self.assertAlmostEqual(yoke.dents(145.), 2292., delta=5.)
        f, L = W.SAG[0], np.hypot(W.PULLEY["x"], W.PULLEY["y"])
        self.assertAlmostEqual(f * L / (4. * yoke.TIGHT), W.SAG[1], delta=.3)       # N in the middle of a strand and mm that it gives way
        self.assertGreaterEqual(cell.cases()["x 1.5"]["bend"], joint.SAFETY * joint.seat_load() - 1e-9)
        self.assertGreater(cell.most(), 1.5 * cell.PUSH)            # no stop protects the bar, so it has to stand the largest push with something to spare
        self.assertLess(cell.slips("largest")[0], cell.slips("largest")[1])
        self.assertLess(cell.slips("palm")[2], .5)                  # degrees that the bar may turn on its pad
        for words in ("No stop protects it", "bench"):
            self.assertIn(words.lower(), cell.__doc__.lower())
        for case in cell.CASES:                                     # the yoke leans in the cage, the arms stay clear of it
            tilt, up, air = yoke.leans(case)
            self.assertLess(up, .25 * air)
            self.assertLess(*yoke.aside(case))

    def test_head_of_the_lower_m5_of_the_bar(self):
        """It lies in a counterbore and the seat of the sensor stays as it was: the same screw, torque and faces. A countersunk screw, by hand, would hold the bar less tight."""
        out = 5. - W.HEAD_SINK[1]
        self.assertTrue(0. < out < 2.)                              # mm in front of the bracket: that much may stand out of the simulated shapes
        self.assertAlmostEqual(cell.preload("bar_low"), .7 * 8. / (.2 * 5e-3))
        self.assertEqual(cell.pad(), (12.65, 13.5))
        for case in cell.CASES:
            rows = {r[1]: r for r in cell.margins(case) if r[0] in ("bracket", "bar")}
            tip = cell.strength(case)["pad_tip"]
            ring = 10400. / (2. * np.pi * 4.25) + tip / (np.pi * 4.25**2)                           # N on each mm of the rim of the head
            shear = next(v for k, v in rows.items() if k.startswith("sheared below the head"))
            self.assertAlmostEqual(shear[2] / (ring / 3.), 1., delta=.02)                           # the rows take the worst leaf that the shop may cut
            self.assertLess(shear[2], .9 * shear[3])
            self.assertLess(*next(v for k, v in rows.items() if k.startswith("bent there"))[2:4])
        flat = cell.flat_head() / cell.preload("bar_low")           # the same rubbing on a cone of 90 degrees presses 1.41 times as hard, a little farther out
        self.assertTrue(.75 < flat < .85, flat)
        turns, holds, _ = cell.slips("x 1.5")
        self.assertTrue(flat * holds < turns < holds)
        self.assertGreater(cell.slips("largest")[0], cell.flat_head(6.1) / cell.preload("bar_low") * holds)

    def test_bridge_and_lower_bearing(self):
        """The three M5 of the bridge by hand, with both strands where they run, and the glue round the lower yaw bearing."""
        R, r, far = 32 * 5. / (2. * np.pi), 26 * 5. / (2. * np.pi), np.hypot(248.4, 28.)
        turn = yoke.lets_go() / R
        lean = np.arcsin(28. / far) - np.arcsin((R - r) / far)
        at = np.array([(28., 21.), (28., -21.), (0., 0.)]) - [248.4, 0.]
        for pin, hold in ((False, 0.), (True, r)):
            f = np.array([(2. * 60. + turn) * np.cos(lean), -turn * np.sin(lean)])
            line = np.array([-248.4, 28.]) + hold * np.array([np.sin(lean), np.cos(lean)])
            arm = at - at.mean(0)
            strands = [(np.array([line[0], s * line[1]]) - at.mean(0), n * np.array([np.cos(lean), -s * np.sin(lean)])) for s, n in ((1., 60. + turn), (-1., 60.))]
            couple = sum(p[0] * q[1] - p[1] * q[0] for p, q in strands)
            each = f / 3. + couple * np.c_[-arm[:, 1], arm[:, 0]] / (arm**2).sum()
            self.assertAlmostEqual(np.hypot(*each.T).max(), yoke.on_bridge("palm", pin), 6)
        self.assertGreater(yoke.on_bridge("palm", True), 1.3 * yoke.on_bridge("palm"))
        self.assertGreater(yoke.on_bridge("palm"), 1.8 * yoke.belt_pull("palm") / 3.)               # what the row counted before
        rows = {r_[1]: r_ for r_ in yoke.margins("palm")}
        pinned = next(v for k, v in rows.items() if "lock pin in" in k)
        self.assertLess(pinned[2], .9 * pinned[3])
        glued = next(v for k, v in rows.items() if k.startswith("a push along the spindle"))
        self.assertAlmostEqual(glued[2], 1.5 * 343. / (np.pi * 37. * 4.826), 3)

    def test_pitch_drive_and_falling_hand(self):
        """The bearing of the neck takes the push of the teeth, not the shaft of the servo. Without power the hand falls: a free fall by hand, and friction that slows it."""
        push, row = yoke.neck("palm")
        self.assertAlmostEqual(push, yoke.SHARE * yoke.about_pitch("palm") / 22. / np.cos(np.radians(20.)), 6)
        self.assertAlmostEqual(W.PITCH_HORN - 34.875, .381 + 3.175 - 3.2)                               # the servo went out with its cheek, the bearing and the pinion stayed
        ball, teeth_ = 34.875 - 5., .5 * (18.525 + 24.35)           # |y| of the middle of the 3804 and of the teeth that touch: they stand beside it, so one row carries more than the push and the other pulls
        near, far = np.linalg.solve([[1., 1.], [ball - yoke.ROWS / 2., ball + yoke.ROWS / 2.]], [push, push * teeth_])
        self.assertAlmostEqual(near / row, 1., 1)
        self.assertTrue(far < 0. < push < near)
        free, slow, hand = yoke.falls(1., None), yoke.falls(1., "m1"), yoke.falls(0., "m1")
        self.assertAlmostEqual(free["joules"], free["start"], delta=.03 * free["start"])       # from forward to straight down the weight does its torque times one radian
        self.assertLess(slow["speed"], .3 * free["speed"])
        self.assertGreater(slow["s"], 3. * free["s"])
        self.assertGreater(hand["holds"], hand["start"])            # the friction of two servos, as others measured it, holds an empty hand
        self.assertIsNone(hand["s"])

    def test_bricks(self):
        """A straight bar that sticks out of a wall, against the formula, and with a CAD Python the yoke itself with coarser bricks than those of yoke.BRICKS."""
        solid = dict(part=np.ones((4, 4, 40), int), h=2., **{"from": np.zeros(3)})
        nodes, corners, solve, mises = bricks.frame(solid, 2., lambda n, c, p: np.repeat(n[:, 2:] < 1e-9, 3, 1))
        end, f = nodes[:, 2] > 79.9, np.zeros((len(nodes), 3))
        f[end, 0] = 100. / end.sum()
        u = solve(f.reshape(-1, 1))[:, 0]
        self.assertAlmostEqual(u.reshape(-1, 3)[end, 0].mean() / (100. * 80.**3 / (3. * 69e3 * 8.**4 / 12.)), 1., delta=.03)
        middle = abs(nodes[corners][:, :, 2].mean(1) - 41.) < .1
        self.assertAlmostEqual(mises(u)[middle].max() / (100. * 39. * 6. / 8.**3 * (3. + 1. / np.sqrt(3.)) / 4.), 1., delta=.05)
        for case in ("largest", "x 1.5", "palm"):                   # the loads of a case add up to the moment that yoke.margins takes at the lower bearing
            z, most = W.YAW_Z[0] + 4.5, 0.
            for name, w in bricks.loads(case).items():
                force = {(hole, s): np.array([w.get((hole, s, k), 0.) for k in "xyz"]) for hole in ("axle", "neck") for s in (1, -1)}
                m = sum(np.cross([0., s * sum(W.ARM) / 2., (0. if hole == "axle" else W.AXIS) - z], v) for (hole, s), v in force.items())
                m = m + sum(np.array([0., w.get(("neck", s, "my"), 0.), w.get(("neck", s, "mz"), 0.)]) for s in (1, -1))
                most = max(most, 1e-3 * np.hypot(*m[:2]))
            self.assertTrue(.95 < most / yoke.at_yaw(case)[0] < 1.2, (case, most, yoke.at_yaw(case)[0]))
        cad = os.environ.get("HAND_CAD_PYTHON")
        if cad:
            with tempfile.TemporaryDirectory() as folder:
                subprocess.run([cad, "-B", "-m", "hardware.hand.bricks", "--solids", folder], cwd=ROOT, env=dict(os.environ, PYTHONPATH="", PYTHONDONTWRITEBYTECODE="1"), check=True, capture_output=True)
                for case, found in bricks.run(folder, 4).items():
                    for a, (k, b) in zip(found, yoke.BRICKS[case].items()):
                        self.assertTrue(.65 < a / b < 1.35, (case, k, a, b))

    def test_cable_at_the_pitch_axis(self):
        """The loop through the whole travel: its ends stay where they are tied, its length too, and its smallest radius is the one that the texts name."""
        shapes = loop.shapes()
        self.assertEqual((max(shapes), min(shapes)), (20, -103))
        for deg, (points, r, _) in shapes.items():
            a, (x, _, z) = np.radians(deg), W.LOOP["at"]
            np.testing.assert_allclose(points[[0, -1]], [[0., W.CROSS[0][0]], [x * np.cos(a) - z * np.sin(a), x * np.sin(a) + z * np.cos(a)]], atol=1e-6)
            self.assertAlmostEqual(np.hypot(*np.diff(points, axis=0).T).sum(), W.LOOP["long"], 6)
        self.assertTrue(9.5 < min(r for _, r, _ in shapes.values()) < 10.5)
        self.assertGreater(shapes[-1][1], 15.)
        long = 40. * np.pi                                          # a half circle of radius 40 between two points 80 mm apart is the shape without any force
        bow, force = loop.rod((0., 0.), 0., (0., 80.), np.pi, long, np.linspace(0., np.pi, loop.PIECES + 1))
        np.testing.assert_allclose(np.diff(bow), np.pi / loop.PIECES, atol=2e-4)
        self.assertLess(np.hypot(*force), 1e-4)

    def test_teeth_are_those_that_are_cut(self):
        """teeth.py against Lewis' table for a sharp corner, and what the first drawing got wrong: less metal at the root is more stress, and the thinnest tooth that the shop may cut counts."""
        for n, lewis in ((20, 3.11), (34, 2.70), (44, 2.51)):       # 1 / form factor of full depth teeth of 20 degrees
            self.assertAlmostEqual(teeth.root(n, 0., 0., .02)[0] / lewis, 1., delta=.3, msg=n)
        for pair, (a, b) in W.TEETH.items():
            line = np.array(teeth.outline(b, W.PLAY, W.SHIFT[pair], W.CORNER[pair]))
            self.assertAlmostEqual(np.hypot(*line.T).max(), b / 2. + 1. + W.SHIFT[pair], 3)
            x, y = line.T
            self.assertGreater(.5 * abs(x @ np.roll(y, -1) - y @ np.roll(x, -1)), .9 * np.pi * (b / 2.)**2 * .9)
            self.assertGreater(yoke.tooth(pair, 1e4, 5.)["pinion"], .6 * 1e4 / (a / 2.) / 5. * teeth.root(b, W.PLAY, W.SHIFT[pair], W.CORNER[pair])[0])
        sharp, now = teeth.root(20, .15, 0., .02)[0], teeth.root(20, W.PLAY, W.SHIFT["pitch"], W.CORNER["pitch"])[0]
        self.assertLess(now, .75 * sharp)
        self.assertEqual(max(W.PLAYS), W.PLAY)
        self.assertGreater(.5 * (W.PLAY + min(W.PLAYS)), 0.)        # the fattest pinion still turns if the shop cuts exactly
        for a, b, c, d in yoke.play().values():
            self.assertTrue(d <= a < b <= c)

    def test_wrist_against_the_textbook(self):
        """The frame of cell.py against guided beams by hand, and the balance of forces on the foot."""
        t, wide, (low, high) = W.LEAF["t"], W.LEAF["wide"], W.LEAF["z"]
        L, apart = high - low, 2. * W.HALF + t
        self.assertAlmostEqual(cell.stiff(False) / (2. * cell.STEEL * wide * t**3 / L**3), 1., 2)
        moved, alone = cell.unit(False)
        push = np.r_[cell.stiff(False) * .1, np.zeros(5)]          # .1 mm along the axle
        self.assertAlmostEqual(max(cell.stress(r[1][:6] @ push, wide, t) for r in alone["front"]) / (3. * cell.STEEL * t * .1 / L**2), 1., 1)
        for lean, k in ((0., 2), (90., 1)):                         # 1 N m around y pulls and pushes the leaves along, around z across
            got = alone["front"][0][0][:3] @ cell.at_axis(bend=1., lean=lean)
            self.assertAlmostEqual(abs(got[k]) / (1000. / apart), 1., 1)
        parts = cell.unit()[1]
        total = parts["front"][-1][0][6:9] + parts["rear"][-1][0][6:9] + parts["bracket"][0][0][:3]
        np.testing.assert_allclose(total, np.eye(3, 6), atol=1e-6)
        self.assertAlmostEqual(cell.share() * cell.stiff(), cell.stiff() - cell.stiff(False), 0)
        k, _ = cell.bar((0., 0., 0.), (0., 0., 50.), 0., 4.)
        self.assertAlmostEqual(np.linalg.inv(k[6:, 6:])[0, 0] / (50.**3 / (3. * cell.STEEL * np.pi * 4.**4 / 64.)), 1., 1)
        self.assertAlmostEqual(cell.on_screws([(6.5, -1.), (-6.5, -1.)], np.array([[0.], [100.]]), np.array([1300.]))[0], 150.)            # 50 N each and 100 N from 1.3 N m

    def test_what_the_sensor_gets_wrong(self):
        """Less noise than the simulated sensor. Leaves that stand parallel let little of the bending through. The honest sensor of the simulation is no better than this one."""
        self.assertLess(max(cell.noise().values()), .21)            # force_noise of rig/g7.py
        self.assertLess(cell.leak()[0], .05)
        self.assertTrue(cell.leak()[0] < cell.crooked()[0] < .3)
        self.assertGreater(cell.share(), .9)
        self.assertLess(cell.ring(.6), np.sqrt(1e3 * cell.stiff() / .6) / 2. / np.pi)             # what hangs beside the hand swings too
        self.assertTrue(.15 < cell.hangs() < .3)

    def test_wrist_drawing(self):
        """From the solids: nothing touches, every part comes in, every screw can be reached and has its thread, and what has to move has room. Not part of what is printed for the hands."""
        self.assertEqual(W.problems(), [])
        w = mjcf.manifest()["wrist"]
        self.assertIn("NOT RELEASED", w["note"])
        self.assertEqual((w["overlaps"], w["blocked"]), ([], []))
        self.assertEqual((w["rubs"], w["lock_pin"]), ([], []))      # nothing touches what turns against it but teeth, linings, tape and belt, and the lock pin finds its hole
        self.assertTrue({"pinion / pitch_wheel", "lining / hub", "belt / rim_", "ball_ring / ball"} <= set(w["meant_to_rub_mm"]))
        g = w["gaps_mm"]
        self.assertGreater(g["foot to hub"], W.TRAVEL)
        self.assertGreater(W.TRAVEL, 1.2 * cell.moves("palm"))      # which has 1.5 times the push in it, and the bending at which the palm breaks
        self.assertGreater(min(g["cell to hub"], g["leaves to the M3 and the tube"]), W.TRAVEL)
        for flank in g["flanks of the teeth"].values():             # half of the play that was cut into the flanks
            self.assertAlmostEqual(flank, W.PLAY / 2. * np.cos(np.radians(20.)), 2)
        self.assertGreater(min(w["palm_mm"].values()), .5)
        self.assertGreater(w["swing"]["unit_to_yoke_hand_down_mm"], .5)
        self.assertEqual(set(w["swing"]["converter_to_yoke_mm"]), {"room_board", "room_data"})                      # the converter with its plug and its wires pass the pinions on the whole way of the pitch joint
        self.assertGreater(min(w["swing"]["converter_to_yoke_mm"].values()), .5)
        self.assertGreater(min(w["swing"]["hand_up_deg"].values()), 15.)                          # the simulated joint goes 58 degrees up: a limit of the drawing, said in yoke.py
        self.assertIn("58 degrees up", " ".join(yoke.__doc__.split()))
        self.assertGreater(w["swing"]["yaw_free_deg"], W.YAW_TURN)  # the first drawing ran into the block after 11 degrees and nobody had turned it
        self.assertGreater(w["swing"]["yoke_to_forearm_mm"], 1.)
        for name, deep in w["threads_mm"].items():                  # an M3 of the clutch pulls with 160 N, a tenth of what it bears
            self.assertGreaterEqual(deep, 1.2 * 4. if name[:4] in ("post", "hub0", "hub1", "hub2", "foot") else 3.5 if name.startswith("clutch") else 4., name)
        free = w["swing"]["loop"]                                   # the cable at the pitch axis touches nothing on its way
        self.assertGreater(min(free["unit"][0], free["yoke"][0]), 2.)
        self.assertGreater(w["threads_mm"]["cell_low"], 12.)        # it uses all of the bar
        x0, x1, _, _, z0, z1 = w["box_mm"]
        for name in ("room_board", "room_wire", "room_data"):       # the converter with its plug, and its cable as far as the mast, stand out of nothing
            a0, a1, b0, b1, c0, c1 = w["rooms_mm"][name]
            self.assertTrue(x0 <= a0 and a1 < -W.BRACKET[0] and max(-b0, b1) < W.GEAR_Y[0] + .5 and z0 <= c0 and c1 < 0., name)
        self.assertLessEqual(z1, 26.)                               # more above the pitch axis cost a delivery under a cabinet in the simulation
        self.assertLess(np.hypot(min(map(abs, (x0, x1))), max(-z0, z1)), W.SWING)
        self.assertTrue(250. < w["pitching"]["g"] < 400.)           # the simulated robot has 92 g there
        printed = {n for n, p in w["parts"].items() if p["made"] == "printed"}
        self.assertEqual(printed, {"spool", "tray", "pulley_ring", "yaw_shim"})
        for name in printed:
            self.assertLess(max(w["parts"][name]["box_mm"]), 200., name)
        self.assertFalse(printed & set(cad_names(mjcf.manifest())))
        self.assertFalse([n for n in mjcf.manifest()["plates"] if "wrist" in n and "coupon" not in n])
        long, loose, wide = yoke.coil()
        self.assertTrue(loose < W.COIL["r"][1] and wide < W.COIL["x"][1] - W.COIL["x"][0])
        self.assertAlmostEqual(wide, 3 * sum(W.COIL["wires"]))      # 2.5 turns lie three deep over a part of the way round

    def test_printing_files_are_those_of_the_page(self):
        """Page and coupons were read by somebody else at commit 6afd3a9. Work on the wrist must not move them. Whoever changes a coupon on purpose changes this number and needs a new reader."""
        data = mjcf.manifest()
        if any(data["numbers"][k] != v for k, v in dict(zip(order.TYPED, READ[1])).items()):
            self.skipTest("the owner has typed a number: the coupons follow it")
        rows = [f"{g}/{n} {p['stl_sha256']}" for g, parts in (("coupons", data["coupons"]), *((h, x["parts"]) for h, x in data["hands"].items())) for n, p in sorted(parts.items())]
        self.assertEqual(hashlib.sha256("\n".join(rows).encode()).hexdigest(), READ[0])

    def test_parts_list(self):
        rows = list(csv.DictReader((HERE / "parts.csv").read_text().splitlines()))
        for r in rows:
            self.assertIn(r["class"], ("listing", "search result", "estimate", "included"), r)
            if r["class"] in ("listing", "search result"):
                self.assertTrue(r["source"].startswith("https://") and r["checked"], r)
        a, b = price.total(), price.total(cell=True)
        self.assertAlmostEqual(b["goods"] - a["goods"], 2 * (7. + 5.95))
        self.assertEqual({r["group"] for r in rows} & set(price.CONCEPT), set(price.CONCEPT))
        self.assertAlmostEqual(b["goods"], sum(r["usd"] for r in price.rows() if r["group"] not in ("test", *price.CONCEPT)), 2)          # nothing of the concept is in a sum
        self.assertAlmostEqual(a["all"], a["goods"] * 1.08 + 2 * 20.63 * .419, 1)
        have = {r["id"]: r for r in rows}
        rods = sum(4 * P.rod_length(h) for h in P.HANDS.values())
        self.assertLess(rods, 1000. * float(have["tube"]["buy_pair"]))
        for hand in P.HANDS:
            parts = mjcf.manifest()["hands"][hand]["parts"].values()
            for material, name in (("petg", "PETG"), ("tpu", "TPU 95A")):
                need = sum(p["count"] * p["print_g"] for p in parts if p["material"] == material)
                have = sum(1000. * float(r[hand]) for r in rows if r["component"].startswith(name))
                self.assertLess(need, have, (hand, material))
        need = sum(p["count"] * p["g"] for p in mjcf.manifest()["wrist"]["parts"].values() if p["made"] == "printed")          # for one wrist, without supports
        row = next(r for r in rows if r["id"] == "petg_wrist")
        self.assertLess(1.05 * need, 1000. * float(row["broad"]))
        for group, where in (("sheets_unit", ("foot", "leaf", "hub")), ("sheets_yoke", ("palm", "yoke", "forearm"))):                 # every piece that is cut is paid for. The roll drive, "palm", stands with the other drives
            cut = sum(p["count"] for p in mjcf.manifest()["wrist"]["parts"].values() if ("sheet" in p["made"] or "spring" in p["made"]) and p["moves"] in where)
            self.assertEqual(cut, int(next(r for r in rows if r["id"] == group)["broad"]), group)
        self.assertGreaterEqual(float(row["buy_pair"]), float(row["broad"]) + float(row["slim"]))

    def cad(self, *options, program=("-m", "hardware.hand.export")):
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PYTHONPATH="")
        out = subprocess.run(["taskset", "-c", "18,22,26,30", "nice", "-n", "15", os.environ["HAND_CAD_PYTHON"], "-B", *program, *options], cwd=ROOT, env=env, capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
        return out.stdout

    @unittest.skipUnless(os.environ.get("HAND_CAD_PYTHON"), "set HAND_CAD_PYTHON to rebuild the solids")
    def test_rebuild(self):
        self.cad("--check")

    @unittest.skipUnless(os.environ.get("HAND_CAD_PYTHON"), "set HAND_CAD_PYTHON to rebuild the solids")
    def test_hidden_screws_are_caught(self):
        """The check behind "blocked" has to fail when the screws of the hub come from the front, where the head of the wrist stands, and when no spanner fits between the nuts of the bar."""
        said = self.cad(program=("-c", """
from unittest import mock
from hardware.hand import export, wristcad as C
real = C.fasteners
turned = lambda: [dict(f, seat=(C.W.TONGUE[0] + C.W.SHEET4, *f["seat"][1:]), way=C.BACK) if f["name"].startswith("hub") else f for f in real()]
for name, value in (("fasteners", turned), ("SPANNER", {**C.SPANNER, 3.: (13., 9.)})):
    C.build.cache_clear()
    with mock.patch.object(C, name, value):
        print(name, *sorted({row[1] for row in export.blocked()}))
"""))
        self.assertEqual(said.splitlines(), ["fasteners hub0 hub1 hub2", "SPANNER cell_top cell_nut cell_top tongue_nut"])

    @unittest.skipUnless(os.environ.get("HAND_CAD_PYTHON"), "set HAND_CAD_PYTHON to rebuild the solids")
    def test_parts_that_rub_are_caught(self):
        """The drawing of c1ca7f8: outer cheeks and a screw on the inner ring of the neck bearing, servo pulleys .025 mm over their plate, wide rings on the seals. And a belt that is too short, or that has to pass a bridge in its way."""
        said = self.cad(program=("-c", """
from unittest import mock
import cadquery as cq
from hardware.hand import export, wristcad as C, wristparams as W
def before(n, s):
    v = -1 if n.endswith("-1") else 1
    if n[:-2] == "cheek_out" or n.startswith("screw pitch_case"):
        return s.translate(cq.Vector(0, -v * W.AIR, 0))
    if n[:-2] == "shim":
        return s.fuse(s.translate(cq.Vector(0, v * W.AIR, 0)))
    return s.translate(cq.Vector(0, 0, -W.AIR)) if n.startswith("pulley_disc") else C.bush("z", 24., 20.2, W.CROSS[1][1], W.YAW_Z[0], 0., 0.) if n == "yaw_shim" else s
items = C.placed()
found = {tuple(sorted((a.split(",")[0], b.split(",")[0]))) for a, b, _ in export.rubs([(n, g, before(n, s)) for n, g, s in items if not n.startswith("cheek_shim")])[0]}
print("rubs", *sorted("/".join(p).replace(" ", "_") for p in found if p[0][-2:] != "-1" and p[1][-2:] != "-1"))
own = {n: s for n, _, s in items}
drive = {n: s for n, s in own.items() if n.startswith(("servo_plate", "yaw_servo", "pulley_", "bridge", "stand", "screw stand")) and n != "pulley_ring"}
stands = {n: own[n] for n in ("rim_flange", "rim_high", "hub", "cage_top", "tube30", "strip")} | drive
print("free", export.loop_on(stands, drive))
with mock.patch.object(W, "FORWARD", 4.):
    print("short", *sorted({row[0] for row in export.loop_on(stands, drive)}))
with mock.patch.dict(drive, bridge=C.box(-300., -215., -36., 36., *W.BRIDGE)):
    print("bridge", *sorted({row[1] for row in export.loop_on(stands, drive)}))
"""))
        self.assertEqual(said.splitlines(), ["rubs ball+1/shim+1 cheek_out+1/neck+1 neck+1/screw_pitch_case2+1 pulley_disc+1/screw_yaw_case2+1 pulley_disc+1/servo_plate yaw_ball_low/yaw_shim",
                                             "free []", "short the belt is too short", "bridge bridge"])

    @unittest.skipUnless(os.environ.get("HAND_CAD_PYTHON"), "set HAND_CAD_PYTHON to rebuild the solids")
    def test_page_of_the_wrist_says_what_is_left_to_do(self):
        """Every hole that the shop may refuse, every seat with its room, and the first order stand on the page; a yoke that turns is caught when the cage hangs lower."""
        with tempfile.TemporaryDirectory() as folder:
            self.cad("--out", folder, program=("-m", "hardware.hand.wristcad"))
            out = Path(folder) / "WRIST_NOT_RELEASED"
            page = (out / "READ_ME_WRIST_NOT_RELEASED.txt").read_text()
            for words in ("NOT part of the coupon plates", "ASK THE SHOP FIRST", "3.3, 4.2 mm", "2.5, 5.3 mm", "mm wide at the bottom", "FIRST ORDER", "BY HAND AFTERWARDS", "retaining compound", "ORDER OF THE TRIALS", "WITHOUT POWER THE HAND FALLS",
                          "WHEN THE CLUTCH HAS SLIPPED", "touch + 1.5", "or DIN 933", "ONE ROW DOES NOT HOLD", "PULL THE PIN OUT", "LOCK PIN IN", "both its edges inside", "counterbore cutter for M5", "another woven", "cheek_shim", "'pulley_shim' lies on the horn", "nothing in it looks for that"):
                self.assertIn(words, page)
            self.assertNotIn("every row holds", page)
            for name in ("pinion", "pinion_fatter", "pinion_fattest", "roll_pinion_fattest", "arm", "cage_top", "hub", "rim_web", "bridge"):
                self.assertIn(name, page)
                self.assertTrue((out / "sheets" / f"{name}.dxf").stat().st_size > 1000, name)
            for words in ("12.9", "10.9", "45H", "NEVER stainless", "5052-H32 .090", "It advises twice the thickness", "The smallest pieces", "set screws", "with the fingers until they touch", "core_a 1.23 of 4.83", "1.85 of 6.35"):
                self.assertIn(words, page)
            self.assertNotIn("6061-T6 .090", page)
            self.assertNotIn("nothing that has to be fitted by hand", " ".join((page + cell.__doc__).split()))
        said = self.cad(program=("-c", """
from unittest import mock
from hardware.hand import export, wristcad as C, wristparams as W
print("least", C.too_small(), sorted({C.sheet_name(n) for n in C.sheet_parts()} - set(W.SMALLEST)), min(web for _, web in C.webs().values()), sum(n for n, *_ in C.screw_list()) == len(C.fasteners()))
with mock.patch.object(W, "PAD", (6.3, -32., 6.3)):
    C.build.cache_clear()
    print("caught", sorted(C.too_small()))
C.build.cache_clear()
print("small", {n: v for n, (_, v) in C.small_holes().items() if n in ("arm+1", "pinion+1", "nutbar")})
with mock.patch.object(W, "CAGE", dict(W.CAGE, low=(96.2, 105.))), mock.patch.object(W, "YAW_TURN", 40.):
    C.build.cache_clear()
    print("turns", export.swings(C.placed())["yaw_free_deg"])
"""))
        least, caught, small, turns = said.splitlines()
        self.assertEqual(least, "least {} [] 1.23 True")             # every sheet piece is large enough for the shop, every sheet is one that it has, every screw has its class
        self.assertEqual(caught, "caught ['pad_a']")                # the pad as it was before 27 December
        self.assertEqual(small, "small {'nutbar': [4.2], 'arm+1': [2.5, 5.3], 'pinion+1': [3.2]}")
        self.assertLess(float(turns.split()[1]), 20.)

    @unittest.skipUnless(os.environ.get("HAND_CAD_PYTHON"), "set HAND_CAD_PYTHON to build every number the page allows")
    def test_limits(self):
        """No overlap at the ends of every range, one number at a time and in 13 mixtures where any two numbers meet in all four ways."""
        self.assertEqual(self.cad("--limits", "--bed", "256", "256", "--corner", "18", "28", "--front", "15").count("ok "), 2 * len(P.LIMITS) + 13)


if __name__ == "__main__":
    unittest.main()
