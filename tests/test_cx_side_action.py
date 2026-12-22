import unittest
from unittest.mock import patch
from contextlib import contextmanager

from cx import side_action as action, combine


XML = """<mujoco><worldbody><body name="base">
<geom name="depth_unit" size="0.04"/>
<body name="left"><geom name="lefttire" size=".07" friction="0.68 .002 .0001"/></body>
<body name="right"><geom name="righttire" size=".07" friction="0.68 .002 .0001"/></body>
</body></worldbody></mujoco>"""


class Surface(unittest.TestCase):
    def setUp(self):
        self.row = dict(estimate=.68,environment=.7308981,plan=combine.robot(XML),
                        actual=dict(machine=combine.robot(XML.replace("0.68","0.7308981"))))

    def test_two_raw_digests(self):
        proof = action.prove(XML,self.row)
        self.assertNotEqual(proof["planning_machine"],proof["machine_at_room_traction"])
        self.assertEqual(proof["machine_at_room_traction"],self.row["actual"]["machine"])
        self.assertEqual(combine.robot(XML),proof["planning_machine"])

    def test_unchanged_everywhere_else(self):
        for xml in (XML.replace("0.68","0.67",1),XML.replace(".002 ",".003 ",1),
                    XML.replace(".07",".071"), XML.replace("0.04","0.05")):
            with self.assertRaises(RuntimeError):
                action.prove(xml,self.row)
            with self.assertRaises(RuntimeError):
                action.prove(xml,dict(self.row,plan=combine.robot(xml)))
        with self.assertRaises(RuntimeError):
            action.prove(XML,dict(self.row,environment=.62))

    def test_scope(self):
        for name in ("joinwatch9s","joinwatch10r","joinwatch11i","joinwatch12s",
                     "crosswatch9x","crosswatch10y"):
            self.assertEqual(action.spec(name)["estimate"],.68)
        for name in ("joinwatch0s","joinwatch9k","crossview1x","joinwatch12m"):
            with self.assertRaises(RuntimeError):
                action.spec(name)

    def test_original_log_and_command_intact(self):
        history = []
        @contextmanager
        def listener(machine, *, fast):
            self.assertEqual(machine, self.row["plan"])
            yield history
        with patch.object(combine,"plans",listener), action.installed(self.row):
            with combine.plans(self.row["actual"]["machine"],fast=True) as panel:
                history.append(dict(machine=combine.robot(XML),command="same"))
        self.assertEqual(history,[dict(machine=self.row["plan"],command="same")])
        self.assertEqual(panel[0]["machine"],self.row["actual"]["machine"])
        self.assertEqual(panel[0]["condition"]["planning_machine"],self.row["plan"])
        self.assertEqual(panel[0]["command"],"same")
        self.assertIs(combine.robot, action.raw_robot)

    def test_guard_and_readback(self):
        from cx import isolated_join
        for name in ("joinwatch9k","joinwatch8s","crosswatch1x","join7i","spoont0d"):
            self.assertIsNone(isolated_join.condition(name))
        cases = [n for _,n,_ in isolated_join.groups() if isolated_join.condition(n)]
        self.assertEqual(len(cases),20)
        for name in cases:
            self.assertEqual(isolated_join.condition(name)["observer"],"cx.side_action")
            r = action.spec(name)
            plan = dict(machine=r["actual"]["machine"],condition=dict(planning_machine=r["plan"],
                        machine_at_room_traction=r["actual"]["machine"],assumed=.68,room=r["environment"],
                        checked_both_directions=True))
            data = dict(traction_reference=action.DIGEST, source=dict(subset=action.reference()["subset"]),
                        binding=dict(r["actual"],source_room=r["actual"]["scene"]),
                        values=dict(image=r["frame"]), plans=[plan])
            action.verify(name,data)
            plan["condition"]["planning_machine"] = plan["machine"]
            with self.assertRaises(RuntimeError):
                action.verify(name,data)
