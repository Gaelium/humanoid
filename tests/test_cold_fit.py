"""Adversarial meshes and the independently auditable F39f record."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np

from hardware.cad import audit,stl_check
from scripts import hand_cost
from scripts.bom import H,usd,D


def tetra(scale=1.):
    pts=scale*np.vstack((np.zeros((1,3)),np.eye(3)))
    idx=np.array([[1,2,3],[0,2,1],[0,1,3],[0,3,2]])
    return pts[idx if scale>0. else idx[:,::-1]]


class STL(TestCase):
    def setUp(self):
        d=TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.file=Path(d.name)/"tetra.stl"

    def write(self,t):
        a,b,c=t.transpose(1,0,2)
        n=np.cross(b-a,c-a)
        data=np.zeros(len(t),dtype=stl_check.FACET)
        data["normal"]=n/np.linalg.norm(n,axis=1,keepdims=True)
        data["vertices"]=t
        self.file.write_bytes(bytes(80)+len(t).to_bytes(4,"little")+data.tobytes())

    def test_translated_orientation_and_units(self):
        self.write(1000.+tetra(3.))
        box=np.array([[1000.]*3,[1003.]*3])
        r=stl_check.validate(self.file,4.5,box)
        self.assertEqual((r["vertices"],r["euler"],r["facets"]),(4,2,4))
        with self.assertRaisesRegex(ValueError,"volume"):
            stl_check.validate(self.file,4500.,box)
        with self.assertRaisesRegex(ValueError,"bounds"):
            stl_check.validate(self.file,4.5,box*.001)
        self.write(tetra()[:,::-1,:])
        with self.assertRaisesRegex(ValueError,"positive volume"):
            stl_check.inspect(self.file)

    def test_nonmanifold_vertex_and_edge(self):
        t=tetra()
        self.write(np.vstack((t,tetra(-1.))))
        with self.assertRaisesRegex(ValueError,"fan"):
            stl_check.inspect(self.file)
        self.write(np.vstack((t,t[:1])))
        with self.assertRaisesRegex(ValueError,"edge"):
            stl_check.inspect(self.file)

    def test_normal_and_truncation(self):
        self.write(tetra())
        original=self.file.read_bytes()
        self.file.write_bytes(original[:84]+bytes(12)+original[96:])
        with self.assertRaisesRegex(ValueError,"normals"):
            stl_check.inspect(self.file)
        self.file.write_bytes(original[:-1])
        with self.assertRaisesRegex(ValueError,"length"):
            stl_check.inspect(self.file)

    def test_record_and_known_mass(self):
        d=audit.check()
        a,b,c=map(audit.totals,d["poses"])
        self.assertEqual(b,c)
        self.assertAlmostEqual(a["fixed"],236.13348)
        self.assertAlmostEqual(a["wrist"],110.)
        self.assertAlmostEqual(sum(a.values()),538.38573)
        self.assertAlmostEqual(sum(b.values()),558.75149)
        self.assertEqual(sum(m["facets"] for m in d["stl"].values()),64662)

    def test_both_hand_budgets(self):
        self.assertEqual((H/"hand-cost.md").read_text(),hand_cost.report())
        old,cases=hand_cost.totals()
        self.assertEqual(usd(old["total"]),"$2,491.30")
        for supplier,extra,parts in (("Distributor",25,320.36),("Economy",5.90,215.35)):
            v=cases[supplier]
            self.assertEqual(v["hand_pair"],D(str(parts)))
            self.assertEqual(v["total"],old["total"]+(D(str(parts))-34)*D("1.08")+D(str(extra)))
            self.assertGreater(v["excess"],D(50))
            self.assertEqual(v["safety"],old["safety"])
            self.assertEqual(v["fixtures"],D(59))
