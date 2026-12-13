import unittest
from math import pi
import numpy as np
from robot.pad_shape import solid
from scripts.pad_mass import sections,check,PETG,SILICONE,TOTAL_G
from scripts.nose_area import SHAPES


class MassBudget(unittest.TestCase):
    def test_analytic_volume_and_moment(self):
        for length,width in SHAPES:
            s=sections(length*1.e3,width*1.e3)
            verts,faces=solid("round",width,True,length)
            x,y,z=verts[faces].transpose(1,0,2)*1.e3
            volume=np.einsum("ij,ij->i",x,np.cross(y,z))/6.
            heel=104*16*(58.-length*1.e3)
            self.assertAlmostEqual(s["heel"],heel*.001)
            self.assertAlmostEqual(s["tip"],volume.sum()*.001,delta=.014)
            shift=np.sum(volume*(x+y+z)[:,0]/4.)-heel*length*500
            self.assertAlmostEqual(s["first"],shift*.001,delta=.39)
            v=check(length*1.e3,width*1.e3)
            self.assertAlmostEqual(v["polymer_g"]+v["silicone_g"]+v["fasteners_g"],TOTAL_G)
            self.assertAlmostEqual(v["solid_fraction"]*PETG*v["core_space_cc"],v["polymer_g"])
            self.assertTrue(0.<v["solid_fraction"]<1.)

    def test_full_without_seam(self):
        v=sections(14.,104.)
        self.assertAlmostEqual(v["total"],(16*50+32*pi)*.104)
        self.assertAlmostEqual(v["flat"],5200.)
        self.assertAlmostEqual(v["wrap"],(100.+8*pi)*104)
        s=check(14.,104.)
        self.assertAlmostEqual(s["silicone_g"],.104*(100.+7.5*pi)*SILICONE)
        self.assertAlmostEqual(sections(8.5,104.)["first"],v["first"])

    def test_limits(self):
        for args in ((14.,80.,8.),(7.,64.),(14.,64.,1.,66.),(14.,64.,1.,4.,21.)):
            self.assertRaises(ValueError,check,*args)

    def test_same_end_in_every_chore(self):
        from scripts.common_nose import cohorts
        from scripts.early_transfer import cohorts as prior
        from scripts.park_request import repeat
        new=cohorts()
        groups={**prior(("early",.024)),"parkall":list(repeat(24))}
        self.assertEqual(list(map(len,new.values())),[48,16,16,96])
        for name,original in groups.items():
            filtered=[c for c in original if c["shoe"]=="stepped" and (name!="earlyrack" or c["mode"]!="M")]
            for c in filtered:
                self.assertIn(dict(c,strip_span=.064),[d for g in new.values() for d in g])
