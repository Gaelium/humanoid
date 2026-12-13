from unittest import TestCase
import numpy as np
import mujoco as mj

from robot import seat_flex as s,seat_data
from robot.ledger import ROOT
from hardware.fea import seat_source
from scripts import shoe_response as exact,shoe_trials


class LoadSupport(TestCase):
    def test_compiled(self):
        self.assertEqual((ROOT/"robot/seat_data.py").read_text(),seat_source.source())
        np.testing.assert_allclose(s.mass(0),s.mass(1),atol=1.e-9)
        for C in seat_data.FLEX.values():
            for i in (0,1):
                for z in (.05,.20):
                    xml,ref=s.scene(i,C,z,16000)
                    m=mj.MjModel.from_xml_string(xml)
                    self.assertEqual((m.njnt,m.ntendon,m.nu),(3,3,0))
                    self.assertLess(max(s.inspect(m,mj.MjData(m),ref)),1.e-4)
        with self.assertRaises(ValueError):
            s.modes(0,np.diag([1.,1.,-1.]),.1)
        with self.assertRaises(ValueError):
            s.location(3)

    def test_point_directions(self):
        C=np.array(seat_data.FLEX["holes"])
        d=s.point(155.,0.)
        self.assertAlmostEqual(float(36.*d@C@d),.80955,places=5)
        p=s.point(176.,25.)
        self.assertAlmostEqual(float(36.*p@C@p),2.30809,places=5)
        # Mirrored pitch, yaw and translation generate the expected virtual work.
        displacement=np.array([.001,.002,.003])
        np.testing.assert_allclose(p@(displacement*s.SCALE),.001+.046*.002-.025*.003)

    def test_oscillator(self):
        self.assertEqual(len(list(shoe_trials.cases())),96)
        t=np.array([0.,.01999999,.020,.02000001,.03999999,.040,.04000001,.2])
        w=2*np.pi*640.
        r=exact.oscillator(t,w,.20)
        self.assertAlmostEqual(r[0],0.)
        self.assertAlmostEqual(r[-1],0.)
        self.assertLess(abs(r[1]-r[3]),1.e-5)
        self.assertLess(abs(r[4]-r[6]),1.e-5)
        ts=np.arange(0.,.09,.000001)
        response=exact.oscillator(ts,w,.05)
        force=np.where(ts<.02,.5-.5*np.cos(np.pi*ts/.02),np.where(ts<.04,1.,0.))
        # Independent equation residual except either side of sudden removal.
        solved=response[1:-1].copy()
        solved+=.05*(response[2:]-response[:-2])/(w*1.e-6)+np.diff(response,2)/(w*1.e-6)**2
        keep=np.abs(ts[1:-1]-.04)>3.e-6
        self.assertLess(np.max(abs(solved[keep]-force[1:-1][keep])),.00001)

    def test_after_release(self):
        from scripts.ring_decay import extended
        self.assertEqual(len(extended()),96)
        a=s.envelope()
        self.assertEqual(a.shape,(8,3))
        np.testing.assert_allclose(a[-1],[1.,54./25.,32./25.])
        t=np.arange(41,241)*.001
        u=np.zeros((len(t),3))
        u[47,2]=.008
        obs=s.settle(t,u,s.point(130.,0.))
        self.assertAlmostEqual(obs["general"]["settled_ms"],1.)
        self.assertAlmostEqual(obs["shoe"]["short_mm"],.008*52./25.)
        self.assertAlmostEqual(obs["shoe"]["settled_ms"],49.)
        u[-6,0]=.011
        self.assertIsNone(s.settle(t,u,s.point(130.,0.))["general"]["settled_ms"])
        with self.assertRaises(ValueError):
            s.solve(dict(extended()[0],decay=-1),{})
