"""Checks of the cost review: the bill in fable/design/bom.json against the tables of FABLE_COST.md.

Desk study only. These tests check arithmetic and bookkeeping, not that any price is right.
"""
import re
import unittest
from decimal import Decimal as D

from fable import cost


def money(cell):
    return [D(x.replace(",", "")) for x in re.findall(r"\$([0-9][0-9,]*\.[0-9]{2})", cell)]


def rows(block):
    return [[c.strip() for c in line.strip().strip("|").split("|")] for line in block.splitlines()[2:]]


class Bill(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bom = cost.load()
        cls.blocks = cost.blocks()
        cls.doc = cost.DOC.read_text()

    def test_every_line_has_a_source_class_and_ordered_prices(self):
        ids = [x["id"] for x in self.bom["lines"]]
        self.assertEqual(len(ids), len(set(ids)))
        for x in self.bom["lines"]:
            self.assertIn(x["source_class"], cost.CLASSES, x["id"])
            u = x["unit_usd"]
            self.assertTrue(0 < u["low"] <= u["expected"] <= u["high"], x["id"])
            self.assertTrue(x["note"].strip(), x["id"])
            self.assertEqual(set(x["qty"]), set(self.bom["configurations"]), x["id"])
            if x["source_class"] == "public_listing":
                self.assertTrue(x["url"].startswith("https://"), x["id"])
                self.assertRegex(x["checked"], r"^2026-12-1[23] ", x["id"])
        self.assertEqual(set(self.bom["source_classes"]), set(cost.CLASSES))

    def test_stored_totals_are_the_sums_of_the_lines(self):
        self.assertEqual(self.bom["totals"], cost.totals(self.bom))
        for name, r in self.bom["totals"].items():
            for level in cost.LEVELS:
                t = r[level]
                self.assertEqual(D(t["merchandise"]) + D(t["tax"]) + D(t["logistics"]), D(t["total"]), (name, level))
            self.assertLessEqual(D(r["low"]["total"]), D(r["expected"]["total"]))
            self.assertLessEqual(D(r["expected"]["total"]), D(r["high"]["total"]))
        # an independent sum for one configuration, without the helper
        goods = sum(D(str(x["qty"]["B"])) * D(str(x["unit_usd"]["expected"])) for x in self.bom["lines"]
                    if x["subsystem"] != "logistics")
        freight = sum(D(str(x["qty"]["B"])) * D(str(x["unit_usd"]["expected"])) for x in self.bom["lines"]
                      if x["subsystem"] == "logistics")
        self.assertEqual(cost.cents(goods) + cost.cents(goods * D("0.08")) + freight,
                         D(self.bom["totals"]["B"]["expected"]["total"]))

    def test_document_tables_are_generated_from_the_json(self):
        self.assertEqual(set(self.blocks), set(cost.TABLES))
        for name, make in cost.TABLES.items():
            self.assertEqual(self.blocks[name], make(self.bom), name)

    def test_option_totals_in_the_document_equal_the_json(self):
        names = list(self.bom["configurations"])
        table = {r[0]: r[1:] for r in rows(self.blocks["options"])}
        for level in cost.LEVELS:
            cells = table[f"**Total, {level}**"]
            self.assertEqual([money(c)[0] for c in cells], [D(self.bom["totals"][n][level]["total"]) for n in names])
        self.assertEqual([money(c)[0] for c in table["Merchandise, expected"]],
                         [D(self.bom["totals"][n]["expected"]["merchandise"]) for n in names])
        sums = rows(self.blocks["subsystems"])[-1]
        for n, cell in zip(names, sums[1:]):
            t = self.bom["totals"][n]["expected"]
            self.assertEqual(money(cell)[0], D(t["merchandise"]) + D(t["logistics"]))

    def test_line_tables_in_the_document_equal_the_json(self):
        lines = {x["id"]: x for x in self.bom["lines"]}
        seen = set()
        for r in rows(self.blocks["checkpoint"]):
            if r[0] not in lines:
                continue
            x = lines[r[0]]
            seen.add(r[0])
            self.assertEqual(money(r[4])[0], cost.cents(x["checkpoint"]["unit_usd"]))
            self.assertEqual(money(r[7]), [cost.cents(x["unit_usd"][k]) for k in cost.LEVELS])
            self.assertEqual(r[9], x["source_class"])
        for r in rows(self.blocks["added"]):
            x = lines[r[0]]
            seen.add(r[0])
            self.assertEqual([D(q) for q in r[3:6]], [D(str(x["qty"][n])) for n in "ABC"])
            self.assertEqual(money(r[6]), [cost.cents(x["unit_usd"][k]) for k in cost.LEVELS])
            self.assertEqual(r[7], x["source_class"])
        self.assertEqual(seen, set(lines))

    def test_checkpoint_figure_reproduces_from_the_inherited_scripts(self):
        from scripts import optical_cost
        from scripts.bom import read
        unit = D("89") / D("5.6")
        base = optical_cost.replace()["total"].quantize(D(".01")) + D("29.91")
        mount = (unit * D(".132") + D(".08") * 20 + 7) * D("1.08")
        script = (base + mount).quantize(D(".01"))
        self.assertEqual(script, D("2777.56"))
        self.assertEqual(cost.checkpoint(self.bom)["total"], script)
        self.assertEqual(D(self.bom["checkpoint"]["total_usd"]), script)
        self.assertIn("$2,777.56", self.blocks["checkpoint"])
        # stored checkpoint columns are the inherited ledgers, with the two pooled-import overrides of scripts/bom.py
        ledger = {r["component"]: r for name in ("parts.csv", "belt.csv", "holding.csv", "jaws.csv", "optical.csv") for r in read(name)}
        stored = [x for x in self.bom["lines"] if x.get("checkpoint") and x["checkpoint"]["group"] != "derived"]
        self.assertEqual(len(stored), 56)
        for x in stored:
            c = x["checkpoint"]
            row = ledger[c["component"]]
            self.assertEqual(c["qty"], int(row["quantity"]))
            self.assertEqual(x["qty"]["R"], c["qty"])
            want = "19.02" if "DM542T" in c["component"] else "14.09" if "23HE30-2804S" in c["component"] else row["unit_usd"]
            self.assertEqual(D(c["unit_usd"]), D(want), c["component"])

    def test_prose_quotes_the_computed_totals(self):
        t = self.bom["totals"]

        def whole(name, level="expected"):
            return f"{D(t[name][level]['total']).quantize(D(1)):,}"

        for name in "RABC":
            self.assertIn(f"USD {whole(name)}", self.doc, name)
        self.assertIn(f"low {whole('A', 'low')}, high {whole('A', 'high')}", self.doc)
        self.assertIn(f"low {whole('B', 'low')}, high {whole('B', 'high')}", self.doc)
        step = D(t["C"]["expected"]["total"]) - D(t["B"]["expected"]["total"])
        self.assertIn(f"USD {step.quantize(D(1)):,}", self.doc)
        arm = D(t["B"]["expected"]["total"]) - D(t["A"]["expected"]["total"])
        self.assertIn(f"USD {arm.quantize(D(1)):,}", self.doc)
        higher = sum(1 for x in self.bom["lines"] if x.get("checkpoint")
                     and D(str(x["unit_usd"]["expected"])) > D(x["checkpoint"]["unit_usd"]))
        self.assertIn(f"{higher} of its 58 lines", self.doc)

    def test_safety_and_completeness_lines_are_in_every_built_configuration(self):
        lines = {x["id"]: x for x in self.bom["lines"]}
        for i in ("c21", "c22", "n08", "n09", "n10", "n11", "n12", "n13", "n14", "n17", "n24"):
            for n in "ABC":
                self.assertGreater(lines[i]["qty"][n], 0, (i, n))
        for i in ("n01", "n02"):      # priced options, in no total
            self.assertEqual(set(lines[i]["qty"].values()), {0})


if __name__ == "__main__":
    unittest.main()
