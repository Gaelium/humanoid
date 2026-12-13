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

    def test_identical_robot_state_before_deployment(self):
        from robot import home_transfer
        template=None
        for k in l.FULL:
            z,p,record=home_transfer.commands(dict(mode="M",task=k,cell="nominal",seed=71203,repark=True))
            self.assertTrue(record["executed"])
            self.assertEqual(len(record["stops"]),1)
            _,m,v,_,_=home_room.build(z,p)
            self.assertEqual(v.ncon,3)
            q=v.qpos[:30].copy()
            if template is None:
                template=q
            np.testing.assert_array_equal(template,q)
            for tag in "ab":
                for jaw in "lr":
                    self.assertAlmostEqual(v.joint(tag+jaw).qpos[0],.046)

    def test_infeasible_reference_retained(self):
        from robot import home_transfer
        r={}
        home_transfer.solve(dict(mode="M",cell="both",task="sink",seed=334,repark=True),r)
        self.assertEqual(r["outcome"],"fail")
        self.assertIn("axis_lift",r["events"])
        self.assertEqual(len(r["metrics"]["stops"]),3)
        self.assertFalse(r["metrics"]["executed"])

    def test_outboard_mass_map_and_swing(self):
        from robot import home_transfer
        masses=[]
        for design in ("packed155","outboard155"):
            c=dict(mode="M",seed=71203,cell="nominal",task="shelf",swing=True,design=design,repark=True)
            z,p,log=home_transfer.commands(c)
            b,m,v,_,_=home_room.build(z,p)
            masses.append(m.body_subtreemass[m.body("base").id])
            self.assertTrue(log["executed"])
            self.assertEqual(v.ncon,3)
            self.assertAlmostEqual(m.geom("leftmast").pos[1],b.d.shoulder)
            self.assertAlmostEqual(m.joint("alift").range[0],b.d.zmin)
            if design=="outboard155":
                self.assertAlmostEqual(m.geom("cross_tie").size[1],.263)
            t=p.path.t[p.names.index("Unfold")+1]
            self.assertAlmostEqual(p.at(t)[1][0,0],.274+z["room"]["drive"])
        self.assertAlmostEqual(masses[1]-masses[0],.94)
