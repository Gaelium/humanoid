"""Test the position-only change and frozen development selection without running dynamics."""
from copy import deepcopy
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from cx import forward, studies


class Housing(unittest.TestCase):
    def test_single_fixed_change(self):
        xml = ('<world><geom name="beam" size="9 8 7"/>'
               '<geom name="ayawcase" pos="-.057 0 .084" size=".047 .05 .039"/>'
               '<geom name="byawcase" pos="-.057 0 .084" size=".047 .05 .039"/></world>')
        doc = ET.fromstring(xml)
        forward.relocate(doc)
        expected = ET.fromstring(xml.replace("-.057",".110"))
        self.assertEqual(ET.tostring(doc),ET.tostring(expected))
        with self.assertRaises(ValueError):
            forward.relocate(doc)
        with self.assertRaises(ValueError):
            forward.relocate(ET.fromstring(xml.replace(".039",".03")))

    def test_install_is_local_and_cleared_even_on_error(self):
        base = dict(flatmixed=("original","slim"))
        registry = dict(base)
        mod = SimpleNamespace(hardware=SimpleNamespace(VARIANTS=registry))
        with patch.dict("sys.modules",{"fable":mod}):
            with self.assertRaises(ArithmeticError):
                with forward.installed():
                    self.assertEqual(registry[forward.NAME],(*base["flatmixed"],forward.relocate))
                    raise ArithmeticError()
            self.assertEqual(registry,base)

    def test_panel_exact_and_interleaved(self):
        seeds = forward.selected()
        self.assertEqual(seeds[:6],[12420030,12420257,12420002,12420042,12420309,12420008])
        self.assertIn("cxcase02",studies.STUDIES)
        self.assertEqual(len(seeds),135)
        jobs, n = forward.schedule([dict(seed=s) for s in seeds+list(range(1365))],seeds)
        self.assertEqual((len(jobs),n,len({j.key for j in jobs})),(270,12,270))
        self.assertEqual("".join(j.variant for j in jobs[:8]),"CJJCCJJC")
        self.assertTrue(all(j.modes==("E",) for j in jobs))

    def test_panel_must_pass_numeric_and_clearance_gates(self):
        record = json.loads(forward.SOURCE.read_bytes())
        for flag in ("verified","advance"):
            with self.assertRaises(ValueError):
                forward.select(dict(record,**{flag:False}))
        for group in ("gain","witness"):
            broken = deepcopy(record)
            for row in broken["rows"]:
                if row["group"]==group and row["n"]:
                    row["gaps_mm"]["forward"] = 1.
            with self.assertRaises(ValueError):
                forward.select(broken)

    def test_credit_and_interference_kept_separate(self):
        row = dict(credited=True,executed=True,events=[],metrics=dict(interference=None),screen_mm=6.)
        a = forward.indicators(row)
        b = forward.indicators(dict(row,metrics=dict(interference=["jaw","wall"])))
        c = forward.indicators(dict(row,credited=False,executed=False,screen_mm=None))
        r = forward.paired_scores([dict(seed=1,C=c,J=a),dict(seed=2,C=a,J=b)])
        self.assertEqual((r["credit"]["gains"],r["credit"]["losses"]),(1,0))
        self.assertEqual((r["no_touch"]["gains"],r["no_touch"]["losses"]),(1,1))
        self.assertEqual(r["touched"]["gains"],1)
        with self.assertRaises(ValueError):
            forward.paired_scores([dict(seed=1,C=c,J=a),dict(seed=1,C=a,J=b)])
