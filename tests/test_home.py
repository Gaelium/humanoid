import unittest

import numpy as np

from robot import home,home_layout as layout,home_motion as motion,home_room
from robot.machine import inverse,DESIGNS
from scripts import home_trials


class HouseholdTest(unittest.TestCase):
    def test_consistent_robot_and_feasible_programs(self):
        signature=None
        for c in home_trials.pilot():
            b,m,v,xml,p=home_room.build(c)
            self.assertTrue(p.check["feasible"],(c["task"],p.check))
            self.assertEqual(v.ncon,3)
            self.assertTrue(all(m.geom("floor").id in g for g in v.contact.geom))
            robot=(m.nu,tuple(np.round(m.body_mass[1:m.body("article").id],8)),b.d)
            if signature is None:
                signature=robot
            self.assertEqual(signature,robot)
            self.assertGreater(np.linalg.norm(v.site("atcp").xpos-v.body("article").xpos),.06)
            self.assertEqual(p.at(p.path.t[p.names.index("Grip")])[-1],
                             "ab" if c["task"]=="bin" else "a")
            self.assertEqual(p.at(p.duration)[-1],"")
            poses=np.array([p.at(t)[1] for t in p.path.t])
            poses[:,:,0]-=p.path.values[:,0,None]
            q,r=motion.project(poses,b.d)
            for i,pair in enumerate(poses):
                for j,g in enumerate(pair):
                    joints,reserve=inverse(b.d,(1,-1)[j],g)
                    np.testing.assert_allclose(q[i,j],joints,atol=1e-7)
                    self.assertAlmostEqual(r[i,j],reserve)

    def test_rolling_withdrawal_supplies_missing_yaw(self):
        c=layout.trial("cupboard")
        p=motion.make(c)
        fixed=p.at(p.duration)[1][None,...]
        fixed[:,:,0]-=c["room"]["drive"]
        q,_=motion.project(fixed,DESIGNS[c["design"]])
        lo,hi=motion.limits(c)[3]
        self.assertLess(min(q[0,0,3]-lo,hi-q[0,0,3]),-.08)
        self.assertGreater(p.check["axis_margin"][3],.14)

    def test_no_state_substitution(self):
        c=layout.trial("cup","A")
        with self.assertRaises(ValueError):
            home.solve(c,{})
        for k in layout.SOFT:
            with self.assertRaises(ValueError):
                motion.make(layout.trial(k))

    def test_disjoint_draws_and_wrapping(self):
        a=layout.draw("mug",1,2,True,True)
        b=layout.draw("mug",1,3,True,True)
        self.assertEqual(a["x"],b["x"])
        self.assertNotEqual(a["dims"],b["dims"])
        self.assertAlmostEqual(home.angle(2*np.pi-.1),np.degrees(.1))

    def test_revisit_keeps_objects_and_hardware(self):
        for c in home_trials.revisit():
            old=layout.trial(c["task"])
            self.assertEqual(old["room"],c["room"])
            self.assertEqual(old["series"],c["series"])
            p=motion.make(c)
            self.assertTrue(p.check["feasible"])
            if c["maneuver"]=="opposed":
                self.assertEqual(len(motion.targets(p.scene)),8)
                self.assertEqual(p.at(p.path.t[p.names.index("Transfer")])[-1],"ab")
                self.assertAlmostEqual(p.gap,.051)

    def test_arc_holds_span_at_the_turn(self):
        lengths=[]
        for method in ("opposed","arc"):
            p=motion.make(dict(layout.trial("plate"),maneuver=method))
            i=p.names.index("Transfer")
            lengths.append([np.linalg.norm(np.diff(p.at(t)[1][:,:2],axis=0))
                            for t in np.linspace(*p.path.t[i:i+2],51)])
        self.assertGreater(np.ptp(lengths[0]),.010)
        self.assertLess(np.ptp(lengths[1]),1e-10)
        for c in home_trials.clock_cases():
            if c["dt"]==.000125 and c["task"]!="palmbrush":
                continue
            _,m,v,xml,p=home_room.build(c)
            self.assertTrue(p.check["feasible"])
            self.assertEqual(v.ncon,3)
            if c["task"]=="palmbrush":
                self.assertAlmostEqual(m.body_subtreemass[m.body("article").id],.118)
                self.assertEqual(m.body_rootid[m.body("tuft5").id],m.body("article").id)

    def test_continuous_kitchen(self):
        from robot import home_sequence as kitchen
        for c in home_trials.sequence()[:2]:
            b,m,v,xml,actions=kitchen.build(c)
            self.assertEqual(v.ncon,3)
            self.assertEqual(m.nq,45)  # one body with a slide and two free articles
            self.assertEqual([a.item for a in actions],["drawer","block","cup"])
            self.assertAlmostEqual(actions[1].plan.scene["x"]+.156+c["room"]["drive"],
                                   v.body("small_article").xpos[0])
            for a in actions:
                self.assertTrue(a.plan.check["feasible"])
            for a,b in zip(actions,actions[1:]):
                self.assertEqual(a.end,b.start)
                np.testing.assert_array_equal(a.plan.path.values[-1],b.plan.path.values[0])
            self.assertGreater(actions[-1].end,50.)
        c=home_trials.selected("handoff")
        p=motion.make(c)
        self.assertTrue(p.check["feasible"])
        self.assertIn("Clear donor",p.names)

    def test_installed_clearance_in_drawer(self):
        import mujoco as mj
        from robot import home_sequence as kitchen
        for raised,margin in ((.013,-.0084),(.028,.0066)):
            c=dict(kitchen.scenario(),tray_raise=raised)
            b,m,v,xml,actions=kitchen.build(c)
            p=actions[1].plan
            t=p.path.t[p.names.index("Grip")]
            phase,poses,x,_,_=p.at(t)
            # Independent geometric diagnostic. Dynamic trials never write these states.
            v.qpos[0]=x
            v.joint("opening").qpos[0]=.15357
            v.joint("small_object").qpos[0]-=.15357
            for i,(side,tag) in enumerate(b.arms):
                q,_=inverse(b.d,side,poses[i],x)
                for name,value in zip(b.names[i*6:i*6+6],q,strict=True):
                    v.joint(name).qpos[0]=value
            mj.mj_forward(m,v)
            def extent(name,sign):
                g=v.geom(name)
                return g.xpos[2]+sign*(np.abs(g.xmat[6:])@m.geom(name).size)
            gap=extent("bguide",-1)-extent("side_rail-1",1)
            self.assertAlmostEqual(gap,margin,places=6)
            if margin>0:
                self.assertEqual(v.ncon,3)
