from types import SimpleNamespace
import unittest
from unittest.mock import patch
from cx import goal_gate as gate


class Skill:
    def __init__(self,room):
        self.room = room
        self.w = SimpleNamespace(m=object(),v=object())

    def plan(self):
        return "motion"


class Gate(unittest.TestCase):
    def test_selectivity_and_restore(self):
        mod = SimpleNamespace(skill_for=Skill)
        for item,n,blocked,stop in (("bowl",1,True,True),("plate",1,False,False),
                                   ("mug",0,True,False),("spoon",1,True,False)):
            with patch.object(gate.destination,"geometry",return_value=dict(blocked=blocked)) as check:
                with gate.known_world(mod) as observations:
                    skill = mod.skill_for(dict(item=item,clutter=n))
                    self.assertEqual(skill.plan(),None if stop else "motion")
                    self.assertEqual(check.call_count,int(n and item!="spoon"))
                    self.assertEqual(len(observations),1)
                self.assertIs(mod.skill_for,Skill)

    def test_unknown_shape_cannot_stop(self):
        mod = SimpleNamespace(skill_for=Skill)
        with patch.object(gate.destination,"geometry",side_effect=RuntimeError):
            with gate.known_world(mod) as data:
                self.assertEqual(mod.skill_for(dict(item="mug",clutter=2)).plan(),"motion")
                self.assertIsNone(data[0]["evidence"])

    def test_reference(self):
        self.assertEqual(sum(d["blocked"] for d in gate.controls()),3)
        self.assertIsNone(gate.check(None))
