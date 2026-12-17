from math import cos,pi,sin
from types import SimpleNamespace
import sys
from unittest.mock import patch
import unittest
from cx import utensil,spoon_trial


class Ranking(unittest.TestCase):
    def setUp(self):
        self.turns = (.5,-.5,1.,-1.,pi/2,-pi/2)
        self.room = dict(item="spoon",yaw=0.,dims=[.18,.022,.004,.04],neighbors=[(.10,.0,.0)])

    def test_geometry(self):
        self.assertAlmostEqual(utensil.rectangle(.2,.3,.17,.26),.05)
        self.assertEqual(utensil.rectangle(.1,-.2,.17,.26),0.)
        a = utensil.clearance(self.room,(0.,0.),0.,.024,-.03)
        self.assertLess(a,0.)
        self.assertGreater(utensil.clearance(self.room,(0.,0.),pi/2,.024,-.03),.005)

    def test_rigid_rotations(self):
        a = utensil.choose(self.room,[(0.,0.)],.024,self.turns,.008)
        self.assertGreater(a["preferred_m"],a["initial_m"])
        t = .77
        other = dict(self.room,yaw=t,neighbors=[(.1*cos(t),.1*sin(t),0.)])
        b = utensil.choose(other,[(0.,0.)],.024,self.turns,.008)
        self.assertAlmostEqual(abs(a["turn"]),abs(b["turn"]))
        self.assertAlmostEqual(a["preferred_m"],b["preferred_m"])
        zero = utensil.choose(dict(other,neighbors=[]),[(0.,0.)],.024,self.turns,.008)
        self.assertEqual(zero["turn"],0.)

    def test_offset_reversibility(self):
        point = object()
        skill = SimpleNamespace(room=self.room,program=lambda best:best)
        skills = SimpleNamespace(goal_pose=lambda room:(point,0.),TURNS=self.turns)
        with patch.dict(sys.modules,{"fable":SimpleNamespace(skills=skills)}):
            for angle in (.0,1.,-.73):
                with utensil.order(skill,angle):
                    p,t = skills.goal_pose(self.room)
                    self.assertIs(p,point)
                    self.assertEqual(t,angle)
                    tried = [skill.program((1.,dict(turn=x)))[1]["turn"] for x in (0.,*skills.TURNS)]
                    self.assertAlmostEqual(tried[0],angle)
                    self.assertTrue(all(any(abs(x-y)<1.e-12 for x in tried) for y in (0.,*self.turns)))
                self.assertEqual(skills.TURNS,self.turns)
                self.assertEqual(skills.goal_pose(None),(point,0.))

    def test_registered_boundaries(self):
        self.assertEqual(spoon_trial.job("spoont1t"),(1,"t"))
        for key in ("spoont2d","spoont0j","spoonb"):
            with self.assertRaises(RuntimeError):
                spoon_trial.job(key)
        with self.assertRaises(RuntimeError):
            utensil.choose(dict(self.room,item="mug"),[(0.,0.)],.024,self.turns,.008)
