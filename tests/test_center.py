"""The extra passive joint must carry both pads together and leave the other hand alone."""
import unittest
import mujoco as mj
import numpy as np

from robot.stand import build
from scripts.center_trials import floating,guide


class Float(unittest.TestCase):
    def test_guides(self):
        c=dict(guide()["cases"][0],probe_force=1.25,slide_friction=.28,variation=False)
        _,old,start,*_=build(c)
        b,m,v,*_=build(dict(c,center_guides=floating(260)))
        self.assertAlmostEqual(m.body_mass.sum(),old.body_mass.sum())
        self.assertEqual(m.nq,old.nq+1)
        self.assertEqual(m.nu,old.nu)
        self.assertEqual(m.neq,old.neq)
        before=[v.geom(k).xpos.copy() for k in ("blpad","brpad","bguide","bpalm","alpad")]
        v.joint("bcenter").qpos[0]=.002
        mj.mj_forward(m,v)
        for i,k in enumerate(("blpad","brpad","bguide","bpalm","alpad")):
            d=v.geom(k).xpos-before[i]
            self.assertAlmostEqual(np.linalg.norm(d),.002 if i<3 else 0.)
        self.assertLess(m.geom("bpalm").pos[0]+m.geom("bpalm").size[0],
                        m.geom("blstem").pos[0]-m.geom("blstem").size[0])
        with self.assertRaisesRegex(ValueError,"guide"):
            build(dict(c,center_guides=floating(-1)))

    def test_stop_and_matched_inputs(self):
        from robot.center_stats import Recorder
        from scripts.same_hand import match
        from types import SimpleNamespace
        from robot.run import expand
        rows=expand(match())
        self.assertEqual(len(rows),180)
        for i in range(60):
            a,b,c=rows[i::60]
            self.assertEqual(a,dict(c,center_guides=floating(680.)))
            self.assertEqual(b,dict(c,center_guides=floating(260.)))
        b,m,v,*_=build(rows[0])
        checks={}
        mon=SimpleNamespace(v=v,m=m,b=b,events={})
        rec=Recorder(mon,checks)
        j=v.joint("bcenter")
        j.qpos[0]=.0036
        j.qvel[0]=.1
        mj.mj_forward(m,v)
        rec.observe(.3)
        rec.probe()
        g=checks["guides"]["b"]
        self.assertAlmostEqual(g["minimum_mm"],0.)
        self.assertAlmostEqual(g["maximum_mm"],3.6)
        self.assertEqual(mon.events,{"guide_limit":.3})
        self.assertGreater(g["stop_N"],0.)
        self.assertAlmostEqual(g["impulse_Ns"],g["stop_N"]*b.dt)
        self.assertEqual(g["probe"],[g["peak_mm"]])

    def test_symmetric_secondary_springs(self):
        from scripts.buffer_trials import pilot
        from robot.run import expand
        cases=expand(pilot())
        self.assertEqual(len(cases),36)
        for c in cases[::9]:
            g=c["center_guides"]["b"]
            b,m,v,*_=build(c)
            dof=m.joint("bcenter").dofadr[0]
            for x in (-.003,-.0021,-.001,0.,.001,.0021,.003):
                v.joint("bcenter").qpos[0]=x
                mj.mj_forward(m,v)
                extra=max(0.,abs(x)-g["dead"])
                self.assertAlmostEqual(v.qfrc_passive[dof],-680*x-np.sign(x)*g["helper"]*extra)
        with self.assertRaises(ValueError):
            build(dict(c,center_guides={"b":dict(g,dead=.0031)}))
