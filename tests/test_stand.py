import json
import unittest

import numpy as np
import mujoco as mj

from robot.ledger import ROOT
from robot.run import expand
from robot.stand import build


class StandTest(unittest.TestCase):
    def test_switch_grasp_and_reset(self):
        for c in expand(json.loads((ROOT/"scenes/stand.json").read_text())):
            b,m,v,xml,s=build(c)
            self.assertEqual(m.joint("floating").type[0],mj.mjtJoint.mjJNT_FREE)
            self.assertEqual(mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,"stand")>=0,c["rail"])
            for i,(_,tag) in enumerate(b.arms):
                delta=v.site(tag+"tcp").xpos-v.site(f"hold{i}").xpos
                self.assertAlmostEqual(np.linalg.norm(delta),.09,places=6)
            if s.trigger:
                self.assertNotIn(m.joint("trigger").id,m.actuator_trnid[:,0])
                self.assertEqual(m.joint("trigger").type[0],mj.mjtJoint.mjJNT_SLIDE)
                self.assertAlmostEqual(v.joint("trigger").qpos[0],0.)

    def test_continuous_station_transitions(self):
        for name in ["stand","moppark"]:
            for c in expand(json.loads((ROOT/"scenes"/(name+".json")).read_text())):
                b,m,v,xml,s=build(c)
                for idx,(_,tag) in enumerate(b.arms):
                    np.testing.assert_allclose(s.command(0)[0][idx][:3],v.site(tag+"tcp").xpos,atol=1e-7)
                for t in [s.start,s.enter,s.enter+.6*s.tempo,s.exit,s.restore,s.release]:
                    np.testing.assert_allclose(s.command(t-1e-6)[0],s.command(t+1e-6)[0],atol=1e-6)
                np.testing.assert_allclose(s.command(s.duration)[0],s.command(0)[0],atol=1e-7)

    def test_surveyed_rail(self):
        g=expand(json.loads((ROOT/"scenes/lean.json").read_text()))
        c=next(c for c in g if c["rail"])
        _,m,v,_,s=build(c)
        self.assertEqual(m.geom("stand").bodyid[0],0)
        self.assertEqual(s.angle,.02)
        pos=v.geom("stand").xpos.copy()
        v.joint("floating").qpos[0]-=.02
        mj.mj_forward(m,v)
        np.testing.assert_array_equal(pos,v.geom("stand").xpos)

    def test_heel_gap(self):
        c=expand(json.loads((ROOT/"scenes/heel.json").read_text()))[0]
        b,m,v,_,s=build(c)
        self.assertEqual(m.geom("heel").bodyid[0],0)
        gap=mj.mj_geomDistance(m,v,m.geom("heel").id,m.geom("shell").id,.1,None)
        self.assertAlmostEqual(gap,c["heel_gap"],places=7)

    def test_projected_separation(self):
        from robot.stand import box_axes
        c=expand(json.loads((ROOT/"scenes/stepout.json").read_text()))[0]
        b,m,v,_,s=build(c)
        a,d=(m.geom(n).id for n in ("shell","heel"))
        self.assertAlmostEqual(box_axes(v.geom(a),v.geom(d),m.geom_size[a],m.geom_size[d]),.002,places=7)
        s.offset=c["park_shift"]
        for t in [s.start,s.enter,s.exit,s.restore,s.upright]:
            np.testing.assert_allclose(s.command(t-1.e-7)[0],s.command(t+1.e-7)[0],atol=1e-6)


class ProbeReadiness(unittest.TestCase):
    def test_contact_and_motion(self):
        from robot.stand import probe_ready,aperture_change
        self.assertTrue(probe_ready([.035]*19+[.0354],[True]*18+[False]*2))
        self.assertFalse(probe_ready([.035]*19+[.0355],[True]*20))
        self.assertFalse(probe_ready([.035]*20,[True]*17+[False]*3))
        self.assertFalse(probe_ready([],[]))
        self.assertEqual(aperture_change([.0394]*20,[.0354]*20),4.)
        self.assertEqual(aperture_change([.0354,.0353],[.0343]*2),1.05)


class StationRetry(unittest.TestCase):
    def test_retry_permission(self):
        from robot.stand import can_resample,probe_ready
        x=[.031]*20
        certain=[True]*20
        partial=[True]*17+[False]*3
        self.assertFalse(probe_ready(x,partial))
        self.assertTrue(can_resample(x,partial))
        self.assertFalse(can_resample(x,certain))
        self.assertFalse(can_resample(x,partial[:-1]))
        self.assertFalse(can_resample(x,[False]*20))
        self.assertFalse(can_resample([.032]+x[1:],partial))
        self.assertFalse(can_resample(x[:-1],partial[:-1]))

    def test_delayed_command(self):
        from robot.stand import resample
        c=expand(json.loads((ROOT/"scenes/touchretry.json").read_text()))[0]
        *_,s=build(c)
        s.offset=c["park_shift"]
        r=resample(s)
        self.assertAlmostEqual(r.duration,s.duration+.2)
        np.testing.assert_allclose(s.command(s.sample_end)[0],r.command(s.sample_end)[0])
        for t in (s.sample_end,s.enter,s.exit,s.restore,s.release,s.duration):
            np.testing.assert_allclose(s.command(t)[0],r.command(t+.2)[0],atol=1e-9)

    def test_rounded_boundary(self):
        from robot.stand import in_window
        for dt in (.001,.0005):
            ticks=range(0,round(5/dt),round(.005/dt))
            for end in (2.32+2.3,4.82):
                selected=[i for i in ticks if in_window(i,end,dt)]
                self.assertEqual(len(selected),20)
                self.assertAlmostEqual(selected[0]*dt,end-.1)
                self.assertAlmostEqual(selected[-1]*dt,end-.005)
