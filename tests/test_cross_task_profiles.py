import unittest
from robot.ledger import canonical
from scripts import wide_cloth,switch_auto,switch_corners,switch_ref
from scripts.fold_step import reference


class CommonProfile(unittest.TestCase):
    def test_unassisted_matches(self):
        cases=list(wide_cloth.pickup())
        self.assertEqual(len(cases),17)
        self.assertEqual([i for i,c in wide_cloth.matched()],[0,1,3,4,6,10,12,13,15])
        for i,c in wide_cloth.matched():
            self.assertEqual(c,dict(reference("earlycloth",i),strip_span=.064))
        self.assertEqual(len({canonical(c) for c in cases}),17)
        for a,b in zip(cases[9::2],cases[10::2],strict=True):
            self.assertEqual(a["friction_model"],"hard")
            self.assertEqual(b,dict(a,friction_model="slide"))
            self.assertEqual(b["series"]["cartridge"],"center")
        self.assertEqual({(a["layers"],a["mesh"][0]) for a in cases[9::2]},
                         {(1,25),(1,49),(2,25),(2,49)})

    def test_bimanual_references(self):
        z=list(wide_cloth.driven())
        self.assertEqual(len(z),14)
        for (name,i,c),a,b in zip(wide_cloth.two(),z[::2],z[1::2],strict=True):
            self.assertEqual(c,reference(name,i))
            self.assertEqual(b,dict(a,friction_model="slide"))
            self.assertEqual(b["strip_span"],.064)
            self.assertEqual(b["gripper"],"stepped")
            self.assertEqual(b["jaw_tags"],"ab")
            self.assertEqual(b["jaw_wire"],"three")
            self.assertTrue(wide_cloth.check(b)["feasible"])

    def test_mark_in_synthetic_mode_only(self):
        a=list(switch_auto.cases())
        e=list(switch_corners.cases())
        m=list(switch_ref.cases())
        self.assertEqual([len(x) for x in (a,e,m)],[64,64,16])
        for source in (a,e,m):
            self.assertEqual(len({canonical(c) for c in source}),len(source))
            mates=list(switch_auto.marks([dict(initial=c) for c in source]))
            self.assertEqual(len(mates)*2,len(source))
            for old,new in mates:
                x,y=old["initial"],new["initial"]
                self.assertEqual(y,dict(x,marked_diameter=y["marked_diameter"]))
        for x,y in zip(e,a,strict=True):
            self.assertEqual((x["mode"],y["mode"]),("E","A"))
            self.assertEqual({k for k,v in y.items() if v!=x[k]},
                             {"mode","matched_case","origin_case","wrist_case"})
        self.assertEqual(sum(switch_ref.marginal(c) for c in e),8)
