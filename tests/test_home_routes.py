import unittest
import numpy as np

from robot import home_motion as motion,home_room as room,home_transfer,home_domain as domain
from robot.run import expand
from scripts.route_trials import scenes


def case(task,cell):
    return dict(scenes()["common"],task=task,mode="M",seed=610420,cell=cell,routes=True)


class RoomCheck(unittest.TestCase):
    def test_matched(self):
        g=expand(scenes())
        self.assertEqual(len(g),120)
        for a,b in zip(g[:60],g[60:],strict=True):
            self.assertEqual(dict(a,routes=True),b)
            self.assertEqual(domain.conditions(a),domain.conditions(b))

    def test_park(self):
        c=case("drawer","same")
        z,p,i=home_transfer.commands(c)
        self.assertEqual(i["stops"][0]["screen"]["pair"],["aupper","front"])
        self.assertAlmostEqual(i["stops"][i["selected"]]["mm"],-70.)
        self.assertTrue(p.check["feasible"])
        # The candidate model must retain furniture, mass and world location.
        a,b,_=home_transfer.commands(dict(c,routes=False))
        for key in ("front","wall","x"):
            self.assertAlmostEqual(a["room"][key]+a["room"]["drive"],z["room"][key]+z["room"]["drive"])
        for d,plan in ((z,p),(a,b)):
            _,m,v,_,_=room.build(d,plan)
            self.assertEqual(m.geom("front").margin,0.)
            self.assertAlmostEqual(v.body("article").xpos[0],d["room"]["x"]+d["room"]["drive"])

    def test_arm(self):
        c=case("cupboard","room")
        z,p,i=home_transfer.commands(c)
        self.assertEqual(p.primary,"b")
        self.assertEqual(i["stops"][0]["screen"]["pair"][1],"side_return")
        self.assertIsNone(i["stops"][i["selected"]]["screen"]["pair"])
        self.assertEqual(p.grips[p.names.index("Grip")],"b")
        np.testing.assert_allclose(p.path.values[:,1:7],np.tile(motion.stowed()[0],(len(p.path.t),1)))
        g=p.path.t[p.names.index("Grip")]
        aim=p.at(g)[1][1]
        expected=motion.contact(z["room"])[0]
        expected[0]+=z["room"]["drive"]
        np.testing.assert_allclose(aim,expected)

    def test_no_target_change(self):
        c=case("block","room")
        z,p,i=home_transfer.commands(c)
        self.assertEqual(i["stops"][0]["screen"]["pair"][1],"neighbor1")
        self.assertTrue(z["fit"])
        d=domain.conditions(c)
        self.assertEqual(z["room"],d)
        self.assertNotIn("fit",d)
        goal,_=motion.destination(d)
        a=motion.targets(p.scene)[3][1]
        object_xy=a[:2]-motion.rotate(a[3],motion.contact(p.scene)[-1])
        self.assertAlmostEqual(np.linalg.norm(object_xy-goal[:2]),.017)
        self.assertEqual(p.names.count("Release"),1)
