"""The known bar edge cannot clear a missing or failed modified-hand control."""
from copy import deepcopy
from unittest import TestCase
from unittest.mock import patch

from cx import heel, heel_witness as witness, isolated_join as runner, join


def signed():
    return [dict(name=f"heel{i}", index=i, batch=heel.BATCH, case=list(join.CASES[i]),
                 human_interventions=0, guard=dict(schedule="isolated-1:7"),
                 change=dict(delta_g=-42.0828), contrast=dict(success_on_A=True, arm="a"),
                 values=dict(ran=True, strict=True, events=[], contact=False)) for i in heel.ORDER]


class BarWitness(TestCase):
    def test_only_after_complete_wrist_panel(self):
        panel = [n for _,n,m in runner.groups() if m != "cx.spoon_trial"]
        with self.assertRaises(RuntimeError):
            runner.pending(witness.NAME, panel[:-1])
        self.assertEqual(runner.pending(witness.NAME, panel), [("heelbar","cx.heel_witness")])
        self.assertIn("heel_witness.py",runner.source_names("heelbar"))
        self.assertNotIn("heel_witness.py",runner.source_names("heel7"))
        self.assertEqual(runner.pending("spoon0",panel)[0][0],"spoont0d")
        self.assertEqual(runner.requested("heelbar1"),[])

    def test_missing_or_swapped_predecessors(self):
        controls = signed()
        self.assertTrue(witness.eligible(controls))
        for cases in (controls[1:], controls[::-1], controls+[controls[0]]):
            with self.assertRaises(RuntimeError):
                witness.eligible(cases)
        for change in (dict(human_interventions=1),dict(change=dict(delta_g=0)),
                       dict(guard=dict(schedule="prior")),dict(case=["bar",-78.75])):
            with self.assertRaises(RuntimeError):
                witness.eligible([dict(controls[0],**change),*controls[1:]])

    def test_any_veto_is_binding(self):
        controls = signed()
        for i in range(len(controls)):
            for group,fields in (("values",dict(strict=False,contact=True,ran=False,events=["collision"])),
                                 ("contrast",dict(arm="b",success_on_A=False))):
                for key,value in fields.items():
                    broken = deepcopy(controls)
                    broken[i][group][key] = value
                    self.assertFalse(witness.eligible(broken))

    def test_substituted_readback_or_order_receipt(self):
        with patch.object(witness,"read",return_value=b"{}"):
            with self.assertRaises(RuntimeError):
                witness.predecessors()
            with self.assertRaises(RuntimeError):
                witness.historical_order({})
            with self.assertRaises(RuntimeError):
                witness.baseline()

    def test_command_or_grasp_can_change_without_replaying_the_old_plan(self):
        prior = dict(guard=dict(hashes={"result.json":"prior"}),
                     plans=[dict(command="prior")],values=dict(path="old",image="old"))
        raw = dict(notes=dict(arm="a",grasp="new"))
        obs = dict(path="new", image="new", ran=True, strict=True, contact=False, events=[])
        delta = witness.contrast(prior,dict(grasp="old"),obs,raw,[dict(command="next")])
        self.assertTrue(delta["success_on_A"] and delta["path_changed"] and delta["image_changed"])
        self.assertFalse(delta["same_command_hash"] or delta["unchanged_grasp"])
        with self.assertRaises(RuntimeError):
            witness.check_plan([dict(machine="old",brief=dict(variant=heel.VARIANT))],dict(machine="new"))
