"""Check the independent home generator on public development fixtures only."""
import json
from unittest import TestCase

from cxbench import homes
from robot import home_domain, home_holdout, home_layout


class PublicHomes(TestCase):
    def test_orthogonal_scene_fields(self):
        for task in homes.TASKS:
            for block in range(4):
                cases = [homes.case(task, block, cell) for cell in homes.CELLS]
                self.assertEqual(len(set(c["seed"] for c in cases)), 1)
                self.assertEqual(len(set(c["scene_sha256"] for c in cases)), 4)
                a, b, c, d = [z["scene"] for z in cases]
                keys = set(homes.article(task, homes.development(block), False))
                keys.update(homes.article(task, homes.development(block), True))
                for x, y in ((a, b), (c, d)):
                    self.assertEqual({k:x.get(k) for k in keys}, {k:y.get(k) for k in keys})
                    self.assertNotEqual(x["room_id"], y["room_id"])
                for x, y in ((a, c), (b, d)):
                    self.assertEqual({k:v for k,v in x.items() if k not in keys},
                                     {k:v for k,v in y.items() if k not in keys})
                    self.assertNotEqual(x["item_id"], y["item_id"])

    def test_support(self):
        for block in range(16):
            for task in homes.TASKS:
                for cell in homes.CELLS:
                    record = homes.case(task, block, cell)
                    d = record["scene"]
                    self.assertTrue(2**52 <= record["seed"] < 2**53)
                    self.assertEqual(json.loads(homes.canonical(record)), record)
                    margins = (homes.soft_margins(d) if task in home_layout.SOFT
                               else home_holdout.structural_margins(d))
                    self.assertGreater(min(margins), 0., (task, block, cell, margins))
                    self.assertGreater(min(d["dims"]), 0.)
                    self.assertEqual(d["clutter"], len(d["neighbors"]))
                    for side in d.get("observed_sides", []):
                        self.assertGreater(side["end"]-side["start"], 0.)
                    if d.get("observed_sides"):
                        shifted = home_domain.shift(d, .052)
                        self.assertEqual(d["observed_sides"], shifted["observed_sides"])
                        self.assertAlmostEqual(d["drive"]+d["x"], shifted["drive"]+shifted["x"])

    def test_no_other_corpus(self):
        for entry in ((0, "reserved"), (16, "both"), (-1, "item"), (True, "room")):
            with self.assertRaises(ValueError):
                homes.case("cup", *entry)
        with self.assertRaises(ValueError):
            homes.case("invalid", 1, "same")
        self.assertEqual(homes.case("mug", 3, "both"), homes.case("mug", 3, "both"))
        rack = [homes.case("rack", i, "room")["scene"] for i in range(4)]
        self.assertEqual(len({d["layout"] for d in rack}), 3)
        self.assertLess(rack[0]["z"], rack[1]["z"])
