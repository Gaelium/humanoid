"""Panel identity, analytic geometry and supervisor registration checks."""
from dataclasses import asdict
from unittest import TestCase

from cx.garment_guard import NAMES,select
from cxcloth import transfer
from robot.laundry_room import Piece


class Garments(TestCase):
    def test_order_fresh_and_resume(self):
        self.assertEqual(tuple(transfer.CELLS),NAMES)
        self.assertEqual(select(["check"]),("cpu",["check"]))
        for name in NAMES:
            for stage in ("grip","full"):
                self.assertEqual(select([f"cloth-garment-{name}-{stage}-resume"]),
                                 ("gpu",[stage,name,"--resume"]))
                self.assertEqual(select([f"audit-{stage}",name]),("cpu",[f"audit-{stage}",name]))
            self.assertRaises(ValueError,select,[f"cloth-garment-{name}-full"])
        for bad in ([],["--light"],["check","--resume"],["audit-grip","other"],
                    ["cloth-garment-short1-grip","--qualified"]):
            self.assertRaises(ValueError,select,bad)

    def test_only_upper_pattern_changes(self):
        parts = [Piece(k,(.21,.08),.026,.0056,.004,(.25,.12),.4,.54) for k in ("towel","cloth","sock")]
        before = [asdict(p) for p in parts]
        for k,design in transfer.PATTERNS.items():
            lower,middle,top = transfer.replace_top(parts,design)
            self.assertIs(lower,parts[0])
            self.assertIs(middle,parts[1])
            self.assertEqual(top.thickness,.004)
            self.assertAlmostEqual(top.yaw,lower.yaw+design.yaw)
            self.assertAlmostEqual(top.center[0]-lower.center[0],design.x_mm*.001)
            self.assertAlmostEqual(top.center[1]-lower.center[1],design.y_mm*.001)
            self.assertNotEqual(top.mass,parts[-1].mass)
            self.assertEqual([asdict(p) for p in parts],before)
        self.assertRaises(ValueError,transfer.replace_top,parts[::-1],design)

    def test_missing_or_mismatched_paired_geometry_fails(self):
        common = {k:"x" for k in ("pattern","assets_sha256","mesh_sha256","sites_sha256",
                                   "initial_sha256","initial_mesh_sha256","room_sha256")}
        records = {n:dict(common,xyzt_sha256=n,top_sha256=n[:-1]) for n in NAMES}
        transfer.paired(records)
        records["long0"]["room_sha256"] = "different"
        self.assertRaises(ValueError,transfer.paired,records)
        self.assertRaises(ValueError,transfer.paired,{})

    def test_registered_controls_and_geometry(self):
        import json
        from cxcloth.access import HERE,digest
        report = json.loads((HERE/"results/cxcloth15_setup.json").read_bytes())
        for filename,expected in report["source"]["additions"].items():
            self.assertEqual(digest((HERE/filename).read_bytes()),expected)
        transfer.paired(report["records"])
        for k,v in report["records"].items():
            self.assertFalse(v["reference_faults"] or v["archived_geometry_matches"])
            self.assertEqual(v["sites"]-v["top_sites"],37454)
            self.assertGreater(v["terms"],0)
            self.assertLess(v["terms"],2**23)
            self.assertTrue(report["kernel"][k]["separated"])
            for r in report["kernel"][k]["checks"]:
                self.assertLess(r["balance_N"],1e-6)
                self.assertLess(r["force_error_N"],5e-6)
