from itertools import product
from unittest import TestCase

from robot.ledger import canonical
from scripts import guard_house as gh,house_report as h,rear_switch as rear,switch_wide


class House(TestCase):
    def test_clock(self):
        a=dict(id="a",mode="M",panel="Sink",seed=3,index=1,level="guard",khz=4,
               motor="B",wrist_us=1,slot_us=2,events="",band=True,stricter=True,
               **{k:1. for k in h.MEASURES})
        b=dict(a,id="b",khz=8,slip_mm=2.)
        self.assertTrue(h.clock(a,b)["paired"])
        self.assertFalse(h.clock(a,dict(b,slip_mm=2.00001))["paired"])
        self.assertFalse(h.clock(a,dict(b,band=False))["paired"])
        with self.assertRaises(AssertionError):
            h.clock(a,dict(b,mode="A"))

    def test_slots(self):
        old=gh.controls()
        for n,k in gh.INPUTS.items():
            z=old[k]
            self.assertEqual(len(list(gh.tests(z))),gh.SIZES[list(gh.INPUTS).index(n)])
            filled=z+gh.complete(z)
            self.assertEqual(len(filled),len({canonical(c) for c in filled}))
            self.assertFalse(gh.complete(filled))
            self.assertEqual({gh.key(c) for c in z},{gh.key(c) for c in filled})

    def test_negative_starts(self):
        old={canonical(c) for c in switch_wide.cases()}
        cases=list(rear.cases())
        self.assertEqual(len(cases),56)
        self.assertFalse(old.intersection(map(canonical,cases)))
        self.assertTrue(all(rear.rear(c) for c in cases))
        full=[c for c in switch_wide.cases() if rear.rear(c)]
        self.assertEqual(len(full),4)
        expanded=cases+[dict(c,build_mass=k) if k else c for c in full for k in (None,*gh.BUILD)]
        z={(c["mode"],c["marked_diameter"],c["dt"],c.get("build_mass")) for c in expanded}
        self.assertEqual(z,set(product("MEA",(.0356,.0364),(.00025,.000125,.0000625),(None,*gh.BUILD))))
