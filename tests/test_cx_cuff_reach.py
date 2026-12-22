from unittest import TestCase

import numpy as np

from cx import cloth_review, cuff_reach as reach, garment_epoch, garment_stop, isolated_device


class InboardTest(TestCase):
    def test_only_aim_and_travel(self):
        names = ["Park","Extend","Descend","Touch","Grip","Lift","Hold","Lower cloth","Release","Withdraw"]
        original = np.zeros((len(names)+1,14))
        original[:,0] = np.arange(len(original))
        original[6:8,4] = .06825
        original[8:10,4] = .00625
        original[10,4] = .09225
        for yaw in (0.,np.pi/2.,-.9):
            out = reach.motion(original,names,yaw)
            expected = original.copy()
            expected[2:,2] += .004*np.cos(yaw)
            expected[2:,3] += .004*np.sin(yaw)
            expected[6:8,4] = .044
            np.testing.assert_allclose(out,expected,rtol=0.,atol=1.e-16)
        self.assertEqual(original[6,4],.06825)
        with self.assertRaises(ValueError):
            reach.motion(original,names,np.nan)

    def test_isolated_evidence(self):
        self.assertEqual(reach.ORDER,[("grip","reachlong"),("grip","reachshort"),
                                      ("full","reachlong"),("full","reachshort")])
        for stage,cell in reach.ORDER:
            self.assertEqual(garment_epoch.directory(cell),reach.BASE/cell)
            device = "cloth-garment-"+cell+"-"+stage+"-resume-"+"b"*32+".csv"
            self.assertEqual(garment_stop.folder(device).name,"physics-"+"b"*32)
            audit = "audit-"+"0"*32 if stage=="full" else None
            self.assertEqual(isolated_device.sources(audit,cell),isolated_device.sources(audit)+reach.FILES)
            self.assertEqual(cloth_review.files({"cell":cell}),cloth_review.SOURCES+reach.FILES)
            meta = dict(cell=cell,stage=stage,proof={"probe":"probe-"+"1"*32},ratio=7.,
                        files=dict.fromkeys(isolated_device.sources(audit,cell)))
            if audit:
                meta["pacing"] = dict(audit=audit)
            meta["command"] = isolated_device.command(meta["proof"]["probe"],stage,cell,audit)
            self.assertEqual(isolated_device.registration(meta),audit)
            with self.assertRaises(RuntimeError):
                isolated_device.registration(dict(meta,stage="grip" if audit else "full"))
        with self.assertRaises(RuntimeError):
            garment_epoch.directory("../reachshort")
        with self.assertRaises(RuntimeError):
            garment_stop.folder("cloth-garment-reachlong0-full-resume-"+"b"*32+".csv")

    def test_control_identifiers_are_preserved(self):
        from cxcloth import coupled_setup as setup, coupled_frames as frames, coupled_study as worker, transfer
        before = dict(setup.CELLS)
        with reach.configured():
            self.assertEqual(setup.CELLS["reachshort"].aim_mm,9.5)
            self.assertEqual(setup.CELLS["both2"].aim_mm,5.5)
            self.assertIs(worker.build,reach.build)
            self.assertIs(frames.build,reach.build)
            self.assertEqual(transfer.BATCH,"cxcloth15")
            self.assertEqual(transfer.BASE,reach.BASE)
        self.assertEqual(setup.CELLS,before)
        self.assertEqual(transfer.BASE.name,"cxcloth15")

    def test_sealed_last_complete_block_required_after_package_stop(self):
        from tests.test_cx_garment_epoch import fixture
        headers,rows = fixture()
        for row in rows:
            row.update(cell="reachlong")
            row["schedule"].update(registration="cxthermal22",mode="isolated",native=None)
        rows[0]["schedule"].update(stop="package cutoff",saved=1482,stopped_sha256="b"*64)
        rows[1]["restored"] = 1482
        self.assertEqual(garment_epoch.merge(rows,headers,"reachlong","grip"),rows)
        rows[1]["restored"] = 1282
        with self.assertRaises(RuntimeError):
            garment_epoch.merge(rows,headers,"reachlong","grip")
        rows[1]["restored"] = 1482
        rows[0]["schedule"]["stop"] = "other"
        with self.assertRaises(RuntimeError):
            garment_epoch.merge(rows,headers,"reachlong","grip")
