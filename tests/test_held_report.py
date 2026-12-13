"""Check the frozen G7 scoring report against its public reproduction targets."""
import unittest

from scripts import held_report as h


class HeldReportTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.group=h.groups(h.INPUTS)
        cls.tables=h.results(cls.group)
        cls.records=[v for n in h.NAMES for v in cls.tables[n]]

    def test_frozen_sample_and_disjoint_denominators(self):
        self.assertEqual(len(self.records),3000)
        self.assertEqual(len(self.tables["unseen"]),160)
        for mode,counts in (("M",(0,0,73,462,93,0,872)),("E",(0,0,73,462,91,5,869))):
            row=h.find(self.tables["unseen"],mode)
            self.assertEqual(tuple(row["stage_"+k] for k in h.STAGES),counts)
            self.assertEqual((row["scheduled"],row["ran"],row["safe_start"],row["safe_at_four"]),
                             (1500,1427,965,878))
        rendered=h.report(self.group,self.tables)
        self.assertIn("869/965 | 784/878",rendered)
        self.assertIn("872/965 | 787/878",rendered)

    def test_transient_touch_and_collision_are_different(self):
        cells=list(h.access(self.records))
        self.assertEqual([c["credited"] for c in cells],[345,336,94,94])
        self.assertEqual([c["collisions"] for c in cells],[1,13,234,234])
        self.assertEqual(sum(c["missed"] for c in cells),22)
        self.assertEqual(sum(c["handoff"] for c in cells),19)
        self.assertEqual(sum(c["overhead"] for c in cells),261)
        contacts={r for c in cells for r in c["brief"]}
        self.assertEqual(contacts,{"homesone-0515-8b107f85","homesfour-0515-85ed171f"})
        for row in self.records:
            if row["run"] in contacts:
                self.assertEqual((row["task"],row["credited"],row["four"]),("cupboard",1,0))
                self.assertNotIn("collision",row["flags"].split())

    def test_selected_films_include_load_failure_and_reversal(self):
        shots=[h.detail(r) for r in h.selected(self.group)]
        self.assertEqual([r["task"] for r in shots],
                         ["cup","scrubber","spoon","cup","cup","mug","bowl","palmbrush","bin"])
        self.assertTrue(all(r["mode"]=="E" for r in shots))
        self.assertEqual((shots[6]["passed"],shots[6]["stage"]),(1,"load"))
        self.assertEqual(sum(r["credited"] for r in shots),5)
