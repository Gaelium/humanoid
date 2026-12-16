"""Pure geometric controls, portable without access to the other Git history."""
from collections import namedtuple
from types import SimpleNamespace
import unittest
import numpy as np

from cx.motion import StaticChecks, insert, moves, packed, reachable, stations

Context = namedtuple("Context", "base held", defaults=(0., "a"))
Context.moved = Context._replace


class IK:
    @staticmethod
    def inverse(arm, pose, base, branch):
        q = pose.copy()
        q[:,0] -= base[0]
        q[:,1] *= branch
        return q, 1.-np.abs(q[:,0])

    @staticmethod
    def hand_axes(p):
        return np.array([[0.,0.,-1.], [0.,1.,0.], [1.,0.,0.]])

    @staticmethod
    def wrap(d):
        return (d+np.pi)%(2*np.pi)-np.pi


class Planner:
    def __init__(self):
        self.need, self.calls, self.actual = .008, 0, 0
        self.w = SimpleNamespace(tied=False, margin=.012, arms={"a":SimpleNamespace(tag="a")})

    def clearance(self, ctx, q, with_housing=True):
        self.calls += 1
        self.actual += 1
        return .01, ("test", "body"), ctx.held == "a" or not with_housing


class Accelerated(unittest.TestCase):
    def setUp(self):
        self.p = Planner()
        self.skill = SimpleNamespace(w=self.p.w, p=self.p)
        self.ops = StaticChecks(self.skill, IK, SimpleNamespace(AXES_NOTE="ik", WEIGHT=np.ones(6)))
        self.q = np.zeros(6)

    def test_independent_lifts_only(self):
        self.skill.w.tied = True
        with self.assertRaises(ValueError):
            StaticChecks(self.skill, IK, None)

    def test_exact_keys(self):
        a, b = self.q, self.q.copy()
        b[0] = np.nextafter(0., 1.)
        self.assertNotEqual(packed(a), packed(b))
        p = self.p
        p.clearance(Context(), a)
        p.clearance(Context(), b)
        p.clearance(Context(), a)
        self.assertFalse(p.clearance(Context(held="b"), a)[2])
        self.assertTrue(p.clearance(Context(held="b"), a, False)[2])
        self.assertEqual((p.calls,p.actual), (5,4))

    def test_segment_budget_and_contact_rules(self):
        args = ("a", self.q, self.q, 1, self.q)
        p = self.p
        self.assertTrue(p.line(Context(), *args)[0])
        self.assertEqual((p.calls,p.actual), (3,1))
        self.assertTrue(p.line(Context(), *args)[0])
        self.assertEqual((p.calls,p.actual), (6,1))
        self.assertFalse(p.line(Context(), *args, need=.011)[0])
        self.assertEqual((p.calls,p.actual), (7,1))
        self.assertFalse(p.line(Context(held="b"), *args)[0])
        self.assertEqual((p.calls,p.actual), (8,2))
        self.assertEqual(self.ops.stats["checks_reused_in_lines"],3)

    def test_interpolation(self):
        end = self.q.copy()
        end[:2] = .018, .002
        end[3] = 2*np.pi-.003
        bases, q, margin = stations(IK, None, self.q, end, .002, .006, -1, .006)
        self.assertEqual(len(q), max(2, int(np.ceil(np.linalg.norm(end[:3])/.006)))+1)
        self.assertAlmostEqual(q[-1,3],-.003)
        self.assertAlmostEqual(q[-1,0],.012)
        self.assertAlmostEqual(q[-1,1],-.002)
        self.assertAlmostEqual(margin,.988)
        self.assertAlmostEqual(bases[0],.002)

    def test_reach_and_discontinuity(self):
        for idx, dist, reason in ((0,1.1,"reach"),(3,.9,"branch")):
            target = self.q.copy()
            target[idx] += dist
            out = self.p.line(Context(),"a", self.q, target, 1, self.q, step=.02)
            self.assertFalse(out[0])
            self.assertEqual(out[2][0],reason)
        self.assertEqual(self.p.actual,0)

    def test_offsets_and_bounded_memory(self):
        a = self.p.w.arms["a"]
        opts = moves(IK, self.q, .066)
        self.assertEqual(len(opts),12)
        self.assertEqual(len(self.skill.offsets(a,self.q,(0.,0.,0.),1,.066)),len(opts))
        self.assertEqual(len(self.skill.standoffs(a,self.q,(0.,0.,0.),1)),15)
        self.assertEqual(reachable(IK,a,self.q,(0.,0.,0.),1,[]),[])
        c = {}
        for i in range(14):
            insert(c,i,i,3)
            self.assertLessEqual(len(c),3)
