from types import SimpleNamespace
from unittest import TestCase

import numpy as np

from cx import grasp_clearance as clearance


class EarlyExclusionTest(TestCase):
    @staticmethod
    def scene():
        sims = SimpleNamespace(qpos=np.ones(3),warning=SimpleNamespace(number=np.zeros(2)))
        a,b = np.array([0,0,0,2,3]),np.array([1,2,3,3,4])
        w = SimpleNamespace(box_a=a,box_b=b,box_i=a,box_j=b,boxes=np.arange(5),
            robot=[True,True,True,False,False],builtin={(2,0):.002,(0,3):0.,(2,3):0.},
            names=["alpad","arpad","ahand","arwall","article"],tied=False,margin=.012,
            v=sims,grasp_pair=None,own_pair=None)
        def contacts():
            return [(int(u),int(v),.001) for u,v in zip(w.box_a,w.box_b,strict=True)]
        w.contacts = contacts
        return w

    def test_never_exclude_room_or_nonrobot(self):
        w = self.scene()
        check = clearance.Clearance(w,True)
        self.assertEqual(check.excluded,{(0,1),(0,2)})
        answer = check.call(lambda w:w.contacts(),w,(),{})
        self.assertEqual(answer,[(0,3,.001),(2,3,.001),(3,4,.001)])
        self.assertEqual(len(w.contacts()),5)
        self.assertEqual(check.record()["calls"],1)
        self.assertEqual(check.triples,3)
        other = clearance.Clearance(w,False)
        self.assertEqual(answer,other.call(lambda w:w.contacts(),w,(),{}))
        self.assertEqual(check.record(),other.record())

    def test_exception_restores_all_arrays(self):
        w = self.scene()
        check = clearance.Clearance(w,True)
        def fail(scene):
            raise ValueError("stop")
        with self.assertRaises(ValueError):
            check.call(fail,w,(),{})
        for a,b in zip(check.original,(w.box_a,w.box_b,w.box_i,w.box_j),strict=True):
            self.assertIs(a,b)

    def test_mismatched_contact_refused(self):
        w = self.scene()
        old = w.contacts
        check = clearance.Clearance(w,True)
        w.contacts = lambda: old() if len(w.box_a) == 5 else old()[:-1]
        with self.assertRaises(RuntimeError):
            check.call(lambda w:True,w,(),{})
        self.assertEqual(len(w.contacts()),5)
