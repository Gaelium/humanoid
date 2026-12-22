from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from cx import grasp_dispatch as dispatch


class DispatchTest(TestCase):
    def test_blocked_first_stop_does_not_apply_at_later_search(self):
        trace = {}
        skill = SimpleNamespace(log={"stop":1})
        with patch.object(dispatch.order,"prioritize") as ranked:
            self.assertEqual(dispatch.select(skill,[0,1],{},{},trace),[0,1])
            self.assertEqual(trace,dict(applied=False,skipped=1))
            skill.log["stop"] = 0
            self.assertEqual(dispatch.select(skill,[0,1],{},{},trace),[0,1])
            ranked.assert_not_called()

    def test_reorder_verified_first_search_once(self):
        trace = {}
        skill = SimpleNamespace(log={"stop":0})
        item,screen = {"labels":"good"},{"order":[1,0]}
        with patch.object(dispatch.order,"labels",return_value="good"):
            self.assertEqual(dispatch.select(skill,[0,1],item,screen,trace),[1,0])
            self.assertEqual(trace,dict(applied=True,skipped=0))
            self.assertEqual(dispatch.select(skill,[0,1],item,screen,trace),[0,1])
            with self.assertRaises(RuntimeError):
                dispatch.select(skill,[0,1],{"labels":"other"},screen,{})

    def test_elapsed_uses_only_paired_pacing(self):
        got = dispatch.costs([dict(name="old",same_pace=False),
                             dict(name="new",same_pace=True,original={"wall_s":4.},warm_s=2.,cold_s=5.)])
        self.assertEqual(got["matched"],["new"])
        self.assertEqual(got["improvement_warm"],.5)
        self.assertEqual(got["improvement_cold"],-.25)
