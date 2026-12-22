"""Ensure coverage and the sign of failure and success changes agree."""
import unittest

from cx.comparison import CSV, REPORT, generate, rows


class TableTests(unittest.TestCase):
    def test_files(self):
        data, body = generate()
        self.assertEqual(CSV.read_text(), data)
        self.assertIn(body, REPORT.read_text())

    def test_identities_and_counts(self):
        panels = list(rows())
        keys = [(r['benchmark'], r['mode'], r['control'], r['candidate'], r['group'], r['metric']) for r in panels]
        self.assertEqual(len(set(keys)), len(panels))
        for r in panels:
            self.assertLessEqual(r["losses"]+r["gains"], r["n"])
            self.assertAlmostEqual((r["gains"]-r["losses"])*100/r["n"], r["gain_pp"], places=3)
        silent, = [r for r in panels if r["metric"] == "silent" and r["candidate"] == "Fable watch"]
        self.assertEqual((silent["gains"],silent["losses"]), (39,0))
        self.assertGreater(silent["gain_lo_pp"], 0)


    def test_camera_motion_and_false_holds(self):
        summary = [r for r in rows() if r["benchmark"]=="Motion veto"]
        self.assertEqual(len(summary),54)
        full = [r for r in summary if r["candidate"]=="both"]
        moving = [r for r in full if r["metric"]=="motion_detection"]
        self.assertEqual([sum(r[k] for r in moving) for k in ("gains","losses","n")],[145,0,750])
        static = [r for r in full if r["metric"]=="false_pause"]
        self.assertEqual([sum(r[k] for r in static) for k in ("gains","losses","n")],[0,4,560])
        self.assertTrue(all(r["gain_pp"]<=0 for r in static))

    def test_regression_controls(self):
        targeted = [r for r in rows() if r['benchmark']=='G7 targeted' and r['mode']=='E']
        self.assertEqual({r['n'] for r in targeted}, {8})
        index = {(r['control'],r['candidate']):(r['gains'],r['losses']) for r in targeted}
        self.assertEqual(index, {("A","B"):(3,1), ("A","C"):(3,3), ("A","D"):(3,0),
                                 ("B","D"):(1,0), ("C","D"):(3,0), ("historical","B"):(0,0)})

    def test_mug_and_plate(self):
        point, = [r for r in rows() if r["benchmark"]=="G8 targeted"
                  and r["control"]=="B S" and r["candidate"]=="Codex H"]
        self.assertEqual((point["n"],point["gains"],point["losses"]),(9,1,1))
        self.assertEqual(point["gain_pp"],0.)

    def test_placement_reports_selected_pairs_and_signs(self):
        panel = {r["metric"]:r for r in rows() if r["benchmark"]=="G7 placement"
                 and r["group"]=="diagnostic all"}
        self.assertEqual(set(panel), {"ran", "credit", "collision", "touched", "clearance", "no_touch"})
        for key, r in panel.items():
            self.assertEqual(r["n"], 6)
            self.assertEqual(r["better"], "lower" if key in ("collision", "touched") else "higher")
            self.assertEqual((r["gains"], r["losses"]), (0 if key=="ran" else 2, 0))

    def test_targeted_recovery(self):
        observed = [r for r in rows() if r["benchmark"] == "recovery targeted"]
        index = {(r["group"],r["metric"]):(r["gains"],r["losses"],r["n"]) for r in observed}
        self.assertEqual(len(index),24)
        self.assertEqual(index["selected disturbed","silent"], (5,0,16))
        self.assertEqual(index["selected disturbed","right"], (4,0,16))
        self.assertEqual(index["selected kept","strict"], (1,0,12))
        self.assertEqual(index["selected removed","right"], (0,0,4))
        self.assertEqual(index["selected undisturbed","placed"], (0,0,4))

    def test_optical_target_is_separate_from_task_credit(self):
        optical = [r for r in rows() if r["benchmark"] == "optics"]
        self.assertTrue(all(r["n"] == 48 and r["metric"] == "target" for r in optical))
        pairs = {(r["control"], r["candidate"]):(r["gains"], r["losses"]) for r in optical}
        self.assertEqual(pairs["B", "U"], (23, 0))
        self.assertEqual(pairs["U0", "U"], (21, 4))
        self.assertEqual(pairs["UT", "UV"], (4, 0))

    def test_public_room_routes(self):
        import csv
        from cx.comparison import ROOT
        data = [r for r in rows() if r["benchmark"]=="Public rooms" and r["group"]=="diagnostic all"]
        self.assertEqual(len(data),12)
        self.assertEqual({r["n"] for r in data},{4})
        self.assertEqual({r["candidate_count"] for r in data if r["candidate"] in "BD"},{4})
        with (ROOT/"cx/results/cxrooms02_diagnostic.csv").open() as f:
            routes = list(csv.DictReader(f))
        self.assertEqual(len(routes),20)
        actual = {tag:sum(int(d["credit"]) for d in routes if d["configuration"]==tag) for tag in "ABCDJ"}
        self.assertEqual(actual,dict(A=1,B=4,C=1,D=4,J=2))
        drawer = {r["configuration"]:r for r in routes if r["task"]=="drawer"}
        self.assertEqual([drawer[k]["arm"] for k in "CJ"],["b","a"])
        self.assertNotEqual(drawer["C"]["path_sha256"],drawer["J"]["path_sha256"])


class JoinedComparison(unittest.TestCase):
    def test_verified_panels_use_their_real_filenames_and_separate_denominators(self):
        data = list(rows())
        for batch,expected in (("cxjoin01",21),("cxjoin02",36)):
            subset = [r for r in data if r["evidence"]==batch+"_integrated"]
            self.assertEqual(len(subset),expected)
            self.assertEqual({r["n"] for r in subset},{4,8} if expected==21 else {4,9})
            strict = {r["group"]:(r["control_count"],r["candidate_count"]) for r in subset
                      if r["metric"]=="strict" and r["control"]=="frozen Fable" and
                      r["candidate"].startswith("Codex ") and r["group"]!="full components"}
            verified = {"full layouts":(4,8)} if expected==21 else {"full nominal":(9,9),"full side":(3,4)}
            self.assertEqual(strict,verified)

    def test_partial_table(self):
        selected = [r for r in rows() if r["benchmark"]=="G8 integrated" and r["group"]=="first table -90 only"]
        self.assertEqual(len(selected),2)
        for r in selected:
            self.assertEqual((r["n"],r["gains"],r["losses"]),(1,1,0))
            self.assertLess(r["gain_lo_pp"],0.)
