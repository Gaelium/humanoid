from unittest import TestCase
from unittest.mock import patch

from cx import grasp_defer as defer


class DeferTest(TestCase):
    screen = dict(counts=[1,1,1,2],order=[4,2,1,0,3])

    def test_earlier_difficult_grasps_still_come_first(self):
        self.assertEqual(defer.permutation(self.screen,5),[0,1,2,4,3])
        for n in (0,5):
            for reverse in (False,True):
                screen = dict(counts=[n,0,0,5-n],order=sorted(range(5),reverse=reverse))
                self.assertEqual(defer.permutation(screen,5),list(range(5)))
        for bad in [dict(order=[2,2,1,0,3]),dict(order=[4,2,1,False,3]),
                    dict(counts=[0,-1,2,4]),dict(counts=[2,1,1,2])]:
            with self.assertRaises(RuntimeError):
                defer.permutation(dict(self.screen,**bad),5)

    def test_lazy_fallback_and_only_once(self):
        trace = {}
        with patch.object(defer.order,"labels",return_value="base") as label:
            it = defer.choices("abcde",0,dict(labels="base"),self.screen,trace)
            self.assertEqual(next(it),"a")
            label.assert_not_called()
            self.assertEqual(list(it),list("bced"))
            self.assertTrue(trace["applied"])
            self.assertEqual(trace["deferred"],1)
            self.assertEqual(list(defer.choices("abcde",0,{},{},trace)),list("abcde"))
            self.assertEqual(list(defer.choices("abcde",1,{},{},{})),list("abcde"))
            label.assert_called_once()

    def test_mismatched_declaration_fails_closed(self):
        with patch.object(defer.order,"labels",return_value="altered"):
            with self.assertRaises(RuntimeError):
                list(defer.choices("abcde",0,dict(labels="base"),self.screen,{}))

    def test_no_gain_can_override_an_earlier_change(self):
        rows = [dict(name=name,exact=True,same_pace=True,original={"wall_s":10.},warm_s=6.,cold_s=9.,
                     dispatch={"applied":True}) for name in [f"join{i}i" for i in range(8)]+["novel"]]
        self.assertTrue(defer.permitted(rows)["eligible_for_review"])
        for index,key in [(0,"exact"),(6,"same_pace"),(8,"exact")]:
            rows[index][key] = False
            self.assertFalse(defer.permitted(rows)["eligible_for_review"])
            rows[index][key] = True
        rows[6]["warm_s"] = rows[7]["warm_s"] = 9.1
        rows[6]["cold_s"] = rows[7]["cold_s"] = 10.
        self.assertFalse(defer.permitted(rows)["eligible_for_review"])
