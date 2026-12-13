import unittest
import numpy as np
import mujoco as mj
from robot import floor_reach as reach
from robot.run import expand
from scripts.floor_trials import access


class Descent(unittest.TestCase):
    def test_bound(self):
        cases=expand(access())
        self.assertEqual(len(cases),28)
        for case in (cases[0],cases[14]):
            z,p,info=reach.commands(case)
            self.assertEqual(info["executed"],case["design"]=="outboard155")
            if not info["executed"]:
                self.assertEqual(reach.faults(p),["axis_lift"])
                self.assertAlmostEqual(info["program"]["axis_margin"][0],-.042)
            else:
                self.assertAlmostEqual(info["program"]["axis_margin"][0],.018)
                b=reach.home_room.mobile(z,p)
                m,v,_=b.create()
                a=reach.Audit(m,v)
                self.assertEqual(len(a.pairs),35)
                self.assertEqual(len(a.noses),6)
                np.testing.assert_allclose(a.tcp,reach.motion.stowed()[0,:3],atol=1e-8)
                for j in a.noses:
                    measured=mj.mj_geomDistance(m,v,m.geom("floor").id,j,2.,None)
                    self.assertAlmostEqual(reach.lowest(m,v,j),measured,places=6)

    def test_furniture_and_target_survive_repark(self):
        d=reach.domain.generate("sock",610420,"both")
        for u in reach.domain.offsets(d):
            old=reach.points(d)
            e=reach.domain.shift(d,u)
            g=reach.points(e)
            self.assertAlmostEqual(g[0]+e["drive"],old[0]+d["drive"])
            self.assertAlmostEqual(e["wall"]+e["drive"],d["wall"]+d["drive"])
            self.assertAlmostEqual(g[2]-.029,d["dims"][2])
            np.testing.assert_allclose(g[1:],old[1:])

    def test_counter_envelope(self):
        from scripts.floor_trials import lower
        for case in expand(lower())[::7]:
            z,p,_=reach.commands(case)
            b=reach.home_room.mobile(z,p)
            m,v,_=b.create()
            a=reach.Audit(m,v)
            length=1.44 if case["low_return"] else 1.63
            self.assertAlmostEqual(a.slide[0]+v.joint("alift").qpos[0],length)
            low,high=a.return_limit
            self.assertEqual(len(a.same_frame),2)
            for q in np.linspace(.17,1.30,8):
                v.joint("alift").qpos[0]=q
                v.joint("aweight").qpos[0]=length-q
                mj.mj_forward(m,v)
                for i,j in a.same_frame:
                    np.testing.assert_allclose(v.geom_xmat[i],v.geom_xmat[j],atol=1.e-12)
                    limit=.015 if m.geom(j).name=="box" else .013
                    distance=reach.aligned_gap(m,v,i,j)
                    self.assertGreaterEqual(distance+1.e-9,limit)
                    if q==.17:
                        self.assertAlmostEqual(distance,limit)
                if case["low_return"]:
                    self.assertLessEqual(a.slide[0]+.0099,high)
                    self.assertGreaterEqual(a.slide[0]-.0099,low)
                    self.assertGreater(reach.lowest(m,v,m.geom("aballast").id),.049)
                elif q==.17:
                    self.assertGreater(a.slide[0],high)

    def test_guard_width_and_selection(self):
        from scripts.floor_trials import wheel
        cases=expand(wheel())
        d=reach.DESIGNS["outboard155"]
        w=reach.Envelope(d)
        for sign in (1,-1):
            # Segment passes over tire center and is parallel to X.
            gap=w.gap([.16,sign*.215,.188],np.array([1.,0.,0.]),sign)
            self.assertAlmostEqual(gap,-.00825)
        z,p,info=reach.commands(cases[8])
        self.assertTrue(info["executed"])
        self.assertEqual(z["primary"],"b")
        self.assertGreater(info["stops"][-1]["predicted_mm"],.007*1000.)
        b=reach.home_room.mobile(z,p)
        m,v,_=b.create()
        i=p.names.index("Hover")
        target=p.path.values[i,1:].reshape(1,2,6)
        q,_=reach.motion.project(target,d)
        v.qpos[m.jnt_qposadr[[m.joint(k).id for k in b.names]]]=q.ravel()
        mj.mj_forward(m,v)
        self.assertAlmostEqual(w.actual(v,"b")*1000,info["stops"][-1]["predicted_mm"],places=5)
