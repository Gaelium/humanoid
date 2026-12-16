"""Verify independent controls and preserve aborted thermal attempts."""
import csv
import json
import unittest

from cxcloth import pile_table as panel


class PublishedPile(unittest.TestCase):
    def test_radius8_original_feedback_and_guard(self):
        def source(key):
            return (panel.FOLDER/("cxcloth09_nodes8_"+key)).read_bytes()
        data = json.loads(source("grip.json"))
        audit = json.loads(source("audit.json"))
        event, = csv.DictReader(source("jobs.csv").decode().splitlines())
        self.assertEqual(audit["report_sha256"],panel.digest(source("grip.json")))
        self.assertEqual(audit["run"],data["run"])
        self.assertEqual(audit["run"],event["run"])
        self.assertEqual(data["archive"]["ticks"],audit["exchanges"])
        self.assertTrue(data["archive"]["exact"] and audit["verified_prefix"])
        self.assertEqual(data["grip"]["preimpact"]["dropouts"],[2117,4978])
        self.assertEqual((audit["exchanges"],audit["shell_steps"],audit["blocks"]),(9682,580920,49))
        self.assertEqual((audit["acquired"],audit["acquisition_samples"]),(0,24))
        self.assertEqual((int(event["worker_exit"]),int(event["new_saved_exchanges"])),(0,9682))
        self.assertLess(float(event["gpu_peak_C"]),85.)
        self.assertLess(float(event["cpu_peak_C"]),94.)
        self.assertGreater(float(event["min_free_MiB"]),1300.)

    def test_aim_follows_radius_only_for_the_registered_cells(self):
        for r in (2,8):
            for family in ("aim","both"):
                self.assertEqual(panel.design(family+str(r))[1], r+3.5)
            for family in ("nodes","stagger","deep"):
                self.assertEqual(panel.design(family+str(r))[1], 1.)
        for bad in ("dense8","coarse8","aligned8","nodes9","stagger",""):
            with self.assertRaises(ValueError):
                panel.design(bad)

    def test_same_scene_ablation(self):
        data = panel.table(["nodes2","stagger2","aim2","deep2","both2"])
        self.assertEqual((panel.FOLDER/"cxcloth09_r2.csv").read_text(),data)
        rows = list(csv.DictReader(data.splitlines()))
        self.assertEqual([int(r["acquisition_samples_24"]) for r in rows],[0,0,0,24,24])
        self.assertEqual([int(r["carry_paired_6120"]) for r in rows],[0,0,0,551,6120])
        self.assertEqual([r["outcome"] for r in rows],["fail"]*4+["pass"])

    def test_same_motion_across_pressure_rules(self):
        data = panel.table(["coarse2","both2","aligned2","dense2"])
        self.assertEqual((panel.FOLDER/"cxcloth14_sensitivity.csv").read_text(), data)
        rows = list(csv.DictReader(data.splitlines()))
        self.assertEqual([int(r["sites"]) for r in rows], [41883,48153,48153,55713])
        for row in rows:
            self.assertEqual((row["outcome"],row["contact"],float(row["maximum_lower_N"])), ("pass","",0.))
            self.assertEqual((row["carry_paired_6120"],row["hold_paired_1400"]), ("6120","1400"))
        ref = float(rows[1]["hold_mm"])
        self.assertGreater(abs(float(rows[0]["hold_mm"])-ref), 2.)
        for row in rows[2:]:
            self.assertLess(abs(float(row["hold_mm"])-ref), .02)

    def test_original_and_combined(self):
        data = list(csv.DictReader(panel.table(["nodes2","both2"]).splitlines()))
        self.assertEqual([r["outcome"] for r in data],["fail","pass"])
        self.assertEqual([int(r["carry_paired_6120"]) for r in data],[0,6120])
        self.assertEqual([int(r["hold_paired_1400"]) for r in data],[0,1400])
        self.assertEqual(int(data[1]["continuations"]),3)
        self.assertEqual(float(data[1]["cpu_peak_C"]),97.)
        with self.assertRaises(ValueError):
            panel.table(["both2","both2"])

    def test_reject_changed_clocks_and_provenance(self):
        def data(ext):
            return (panel.FOLDER/("cxcloth09_both2_"+ext)).read_bytes()
        args = ["both2","cxcloth09",data("grip.json"),data("full.json"),json.loads(data("audit.json")),
                list(csv.DictReader(data("full_jobs.csv").decode().splitlines()))]
        panel.check(*args)
        for i,change in ((2,args[2]+b" "),(3,args[3]+b" "),(4,dict(args[4],blocks=171)),
                         (5,args[5][1:]),(5,[dict(args[5][0],gpu_peak_C=85),*args[5][1:]])):
            with self.assertRaises(ValueError):
                panel.check(*args[:i],change,*args[i+1:])

    def test_deep8_acquisition_is_not_carry(self):
        path = panel.FOLDER
        text = panel.table(["nodes8","deep8"])
        self.assertEqual((path/"cxcloth09_r8_progress.csv").read_text(),text)
        original,new = csv.DictReader(text.splitlines())
        self.assertEqual([r["outcome"] for r in (original,new)],["fail","fail"])
        self.assertEqual([int(r["acquisition_samples_24"]) for r in (original,new)],[0,24])
        self.assertEqual([int(r["carry_paired_6120"]) for r in (original,new)],[0,862])
        self.assertEqual(int(new["hold_paired_1400"]),0)
        self.assertIn("collision",new["failures"])
        self.assertGreater(float(new["slip_mm"]),float(original["slip_mm"]))
        progress = json.loads((path.parents[1]/"cx/results/cxproduction_deep8.json").read_bytes())
        jobs = list(csv.DictReader((path/"cxcloth09_deep8_full_jobs.csv").read_text().splitlines()))
        self.assertEqual([r["telemetry_sha256"] for r in progress["runs"]],[r["telemetry_sha256"] for r in jobs])
        self.assertEqual([r["worker_exit"] for r in progress["runs"]],[-9,0])
        self.assertEqual([r["saved"] for r in progress["runs"]],[18800,5719])
        self.assertEqual(progress["total"],34201-9682)
        self.assertAlmostEqual(progress["elapsed_s"],sum(float(r["elapsed_s"]) for r in jobs))
        last = progress["runs"][-1]
        self.assertEqual((last["kind"],last["requested_rest"]),("recovery",7))
        self.assertFalse(last["fixed_review"]["eligible_for_review"])
        self.assertEqual(last["fixed_review"]["failed"],["no_unassigned_high","package"])
