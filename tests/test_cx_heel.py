"""Check the narrower hand cannot inherit an original transfer's credit."""
import unittest
from cx import heel


class NarrowHand(unittest.TestCase):
    def test_registration(self):
        self.assertEqual(tuple(heel.resolve(f"heel{i}") for i in (0,6,7)),(0,6,7))
        for request in ("heel", "heel1", "heel00", "heel8", "heel6x", "join6i"):
            with self.subTest(request=request), self.assertRaises(RuntimeError):
                heel.resolve(request)

    def setUp(self):
        self.prior = dict(guard={"hashes":{"result.json":"origin"}},
                          plans=[dict(command="before")],values=dict(path="old",image="frame"))
        self.values = dict(path="new",image="frame",ran=True,strict=True,contact=False,events=[])
        self.plan = [dict(command="after")]
        self.hand = dict(notes=dict(arm="a",grasp="side"))

    def test_original_is_separate(self):
        result = heel.comparison(self.prior,self.plan,self.values,self.hand)
        self.assertTrue(result["path_changed"] and result["success_on_A"])
        self.assertFalse(result["same_command_hash"] or result["image_changed"])
        self.assertEqual(result["original"],"origin")
        same = heel.comparison(self.prior,self.prior["plans"],self.values,self.hand)
        self.assertTrue(same["same_command_hash"])

    def test_no_heel_credit_for_arm_switch_or_missing_grasp(self):
        for raw in (dict(notes=dict(arm="b")), dict(notes=None), {}):
            with self.subTest(raw=raw):
                self.assertFalse(heel.comparison(self.prior,self.plan,self.values,raw)["success_on_A"])

    def test_each_failed_gate_blocks_credit(self):
        for change in (dict(ran=False), dict(strict=False), dict(contact=True), dict(events=["tip"])):
            r = heel.comparison(self.prior,self.plan,dict(self.values,**change),self.hand)
            self.assertFalse(r["success_on_A"],change)
        r = heel.comparison(self.prior,[],dict(self.values,path=None,ran=False),{})
        self.assertFalse(r["same_command_hash"] or r["success_on_A"])
