"""Keep solver sensitivity, recorded repeats and whole-grasp credit separate."""
import unittest

from scripts import coupled_report as report


class CoupledPaperTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.batches=report.groups(report.INPUTS)
        cls.trials,cls.pairs=report.results(cls.batches)

    def test_primary_rows_exclude_recordings_and_superseded_singles(self):
        self.assertEqual(len(self.trials),18)
        self.assertEqual(len({row["run"] for row in self.trials}),18)
        self.assertEqual(len(self.pairs),8)
        native=[r for r in self.trials if r["solver"]=="flex"]
        self.assertEqual(len(native),4)
        self.assertTrue(all(r["run"].startswith("flexplane-") and not r["pass_record"] for r in native))
        single=[r for r in self.trials if r["solver"]=="coupled" and r["task"]!="pile"]
        self.assertEqual((len(single),sum(r["pass_record"] for r in single)),(10,9))
        self.assertTrue(all(r["cuda_interval_ms"]>0 for r in single))
        self.assertFalse(any(r["numerical"] for r in self.trials))

    def test_final_native_cases_and_uninterrupted_camera_repeats(self):
        from scripts import coupled_views
        groups=report.groups(report.names())
        rows,pairs=report.results(groups)
        self.assertEqual((len(rows),len(pairs)),(20,8))
        native=[r for r in rows if r["solver"]=="flex" and r["task"]=="pile"]
        self.assertEqual({r["tip"] for r in native},{"R2","R8"})
        for r in native:
            self.assertEqual((r["rigid_steps"],r["raised"],r["pass_record"],r["numerical"]),(71720,0,0,0))
            self.assertEqual(r["pair"],"arpad alpad")
            self.assertGreater(r["restored_steps"],0)
            self.assertGreater(r["wall_s"],r["prior_wall_s"])
        clips=coupled_views.inspect(stack=True)
        self.assertEqual(len(clips),6)
        self.assertEqual(sum(c["frames"] for c in clips),2506)
        self.assertEqual([c["tip"] for c in clips],["R2","R2","R8","R2","R2","R8"])
        self.assertTrue(set(c["source"] for c in clips)<={r["run"] for r in rows})

    def test_agreement_between_misses_is_not_acquisition(self):
        trials=[r for r in self.trials if r["task"]=="pile"]
        self.assertEqual(len(trials),4)
        for r in trials:
            self.assertEqual((r["pass_record"],r["raised"]),(0,0))
            self.assertLess(abs(r["hold_mm"]),.001)
            self.assertIn("acquire",r["flags"].split())
            self.assertLess(r["peak_contact_N"],.05)
            self.assertLess(r["lower_N"],.05)
        for pair in self.pairs:
            if pair["task"]=="pile":
                self.assertTrue(pair["within_pickup_bounds"])
                self.assertFalse(pair["both_forces_within_ten"])

    def test_changing_the_clock_and_changing_the_mesh(self):
        pairs={(p["task"],p["tip"],p["compare"]):p for p in self.pairs}
        for end in ("R8","R2"):
            row=pairs["sock",end,"exchange"]
            self.assertTrue(row["within_pickup_bounds"])
            self.assertTrue(row["both_forces_within_ten"])
        sock=pairs["sock","R2","mesh"]
        self.assertTrue(sock["within_pickup_bounds"])
        self.assertLess(sock["resultant_delta_pct"],-18)
        towel=pairs["towel","R2","mesh"]
        self.assertFalse(towel["same_decision"])
        self.assertFalse(towel["within_pickup_bounds"])
        self.assertGreater(towel["sampled_delta_pct"],14)
        self.assertAlmostEqual(towel["slip_delta_mm"],11.337446-12.302058,places=5)

    def test_no_force_denominator_or_invalid_contact(self):
        row=next(r for r in self.trials if r["task"]=="towel" and r["solver"]=="coupled")
        zero=report.compare(dict(row,peak_contact_N=0.),row)
        self.assertIsNone(zero["sampled_delta_pct"])
        self.assertFalse(zero["both_forces_within_ten"])
        fault=report.compare(dict(row,numerical=1),row)
        self.assertFalse(fault["within_pickup_bounds"])
        self.assertFalse(fault["both_forces_within_ten"])
        with self.assertRaises(AssertionError):
            report.compare(row,dict(row,room="other"))
