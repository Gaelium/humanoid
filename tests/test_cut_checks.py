from collections import Counter
from unittest import TestCase

import numpy as np

from scripts import cut_checks
from robot import garment,garment_path,quadrature


class CutChecks(TestCase):
    def test_repeats(self):
        nominal=cut_checks.slow()
        refinements=list(cut_checks.refine())
        self.assertEqual(Counter(name for name,_,_ in refinements),
                         dict(time=4,mesh=4,pressure=4,diagonal=4,soft=2,stiff=2))
        fields=dict(time={"dt"},mesh={"pitch","dt"},diagonal={"diagonal"},pressure={"order"},
                    soft={"seam_k"},stiff={"seam_k"})
        times=np.arange(0,9.38,.005)
        for name,i,c in refinements:
            source=nominal[i]
            self.assertEqual(set(source),set(c))
            self.assertEqual({k for k,v in c.items() if source[k]!=v},fields[name])
            np.testing.assert_array_equal(garment_path.request(c,times),garment_path.request(source,times))
            if not c["sewn"]:
                self.assertNotIn(name,("soft","stiff"))
        self.assertEqual(cut_checks.FILM,(0,8,9,10,11,15))

    def test_mesh_transfer(self):
        for name,i,c in cut_checks.refine():
            if name!="mesh" or not c["sewn"]:
                continue
            a=garment.build(cut_checks.slow()[i])
            b=garment.build(c)
            self.assertEqual(b.pattern.n,len(quadrature.samples(a.pattern.panel,2)[0]))
            self.assertAlmostEqual(a.sheet.area,b.sheet.area)
            self.assertEqual(a.pattern.assembly(True),b.pattern.assembly(True))
            self.assertEqual(len(b.x),7486 if c["item"]=="tee" else 8506)
            self.assertTrue(garment_path.check(c)["feasible"])
            self.assertEqual(c["dt"],1/96000)
