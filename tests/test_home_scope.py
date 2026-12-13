import math
import unittest

import numpy as np

from robot import home_scope as g,home_domain as d,home_layout as l
from robot import home_motion as motion,home_room
from robot.machine import inverse
from robot.run import expand
from scripts import home_scope_trials as trials


class HomeScopeTest(unittest.TestCase):
    def test_floor_upper_bound_and_tall_reach(self):
        b,m,v,xml,_=home_room.build(l.trial("block"))
        x=m.geom("blnose").pos[0]+m.geom("blnose").size[0]
        y=m.joint("bl").range[1]+m.joint("bcenter").range[1]+2*m.geom("blpad").size[1]
        z=m.geom("blpad").size[2]
        radius=math.hypot(x,y,z)
        self.assertAlmostEqual(g.floor_bound()["radius_mm"],1000*radius)
        self.assertGreater(g.floor_bound()["nominal_mm"],23.)
        self.assertEqual(g.assess(l.nominal("sock"))["geometry"]["clear"]["flags"],["low"])
        self.assertEqual(g.assess(l.nominal("sink"))["geometry"]["suspended"]["flags"],["high"])
        for k in l.FULL:
            self.assertTrue(g.assess(l.nominal(k))["geometry"]["clear"]["fixed"])

    def test_world_and_item_invariance(self):
        for k in d.TASKS:
            for seed in range(481,489):
                same,item,room,both=[d.generate(k,seed,t) for t in d.CELLS]
                for field in ("x","y","z","front","wall","drive","neighbors","aisle","skirt"):
                    self.assertEqual(same[field],item[field])
                    self.assertEqual(room[field],both[field])
                for field in ("dims","mu","yaw","shape"):
                    self.assertEqual(same[field],room[field])
                    self.assertEqual(item[field],both[field])
                for u in (same,item,room,both):
                    self.assertGreaterEqual(min(d.support(u),default=0.),0.)
                    for x in d.offsets(u):
                        v=d.shift(u,x)
                        for field in ("x","front","wall"):
                            self.assertAlmostEqual(v[field]+v["drive"],u[field]+u["drive"])
                        self.assertGreater(v["drive"],0.)

    def test_joint_limits_match_scalar_inverse(self):
        for k in d.TASKS:
            for seed in (232,263):
                u=d.generate(k,seed,"both")
                limits=motion.limits(l.machine())
                for offset in d.offsets(u):
                    room=d.shift(u,offset)
                    sides,poses,width=g.goals(room)
                    valid=width<=.100
                    for side,pose in zip(sides,poses):
                        q,r=inverse(g.TWIN,side,pose)
                        valid &= r>=0. and np.all(q>=limits[:,0]) and np.all(q<=limits[:,1])
                    result=g.assess(room)["geometry"]["twin"]
                    self.assertEqual(result["fixed"],valid,k)

    def test_counts_and_comparators(self):
        z=expand(trials.settings())
        self.assertEqual(len(z),7200)
        self.assertEqual(len({(a["task"],a["cell"],a["seed"]) for a in z}),len(z))
        for k in d.TASKS:
            for t in d.CELLS:
                row={}
                g.solve(dict(mode="M",design="packed155",task=k,cell=t,seed=4321),row)
                fields=row["metrics"]["geometry"]
                for r in fields.values():
                    self.assertEqual(r["any_stop"],not r["flags"])
                    if r["fixed"]:
                        self.assertEqual(r["shift_mm"],0.)
                self.assertEqual(row["outcome"]=="pass",fields["clear"]["any_stop"])
