import json
import unittest

import numpy as np

from robot import instruments, stand
from robot.ledger import ROOT
from robot.run import expand


def scene(mode="M"):
    c=expand(json.loads((ROOT/"scenes/stationdev.json").read_text()))[0]
    return dict(c,mode=mode)


class SensorsTest(unittest.TestCase):
    def test_matched_plant(self):
        samples=[]
        for mode in ("M","E","A"):
            c=scene(mode)
            b,m,v,xml,s=stand.build(c)
            loop=instruments.loop(b,m,v,c,s.base)
            self.assertEqual(isinstance(loop,instruments.Instrumented),mode!="M")
            samples.append((xml,loop.play))
        for x,play in samples[1:]:
            self.assertEqual(x,samples[0][0])
            np.testing.assert_array_equal(play,samples[0][1])
        self.assertNotEqual(samples[0][0],stand.build(dict(scene(),seed=44))[3])

    def test_balance_and_odom(self):
        c=dict(scene("E"),variation=False)
        b,m,v,_,s=stand.build(c)
        loop=instruments.loop(b,m,v,c,s.base)
        exact=v.qfrc_bias[loop.dof].copy()
        exact[::6]-=b.d.counter_kg*9.81
        np.testing.assert_allclose(instruments.gravity(b.d,v.qpos[loop.q]),exact,atol=1e-6)
        np.testing.assert_allclose(loop.sensor.odometry(),[s.base,0])
        v.qpos[0]+=.1
        v.qfrc_bias[:]=np.nan
        loop.drive(*s.command(0)[:3],close=0.)
        self.assertTrue(np.all(np.isfinite(v.ctrl)))
        np.testing.assert_allclose(loop.sensor.odometry(),[s.base,0])

    def test_blind_and_displaced(self):
        for c in (dict(scene("A"),blind=2),dict(scene("A"),park_shift=[.12,.18,.15])):
            row={}
            stand.solve(c,row)
            self.assertEqual(row["events"],["unregistered"])
            self.assertEqual(row["metrics"]["travel_s"],0.)
            self.assertEqual(row["retries"],1)

    def test_delayed_shaft_release(self):
        c=expand(json.loads((ROOT/"scenes/centerhead.json").read_text()))[0]
        b,m,v,xml,s=stand.build(c)
        s.offset=c["park_shift"]
        for t in [s.start,s.enter,s.exit,s.restore,s.release,s.release+.58]:
            np.testing.assert_allclose(s.command(t-1e-7)[0],s.command(t+1e-7)[0],atol=1e-6)

    def test_total_dropout(self):
        row={}
        stand.solve(dict(scene("E"),packet_loss=1.),row)
        self.assertEqual(row["events"],["timeout"])
        self.assertLessEqual(row["metrics"]["travel_s"],.060)

    def test_local_gap_commands(self):
        cmd=instruments.Jaws(.032,1500.,12.,(None,None,-36,-36))
        np.testing.assert_allclose(cmd.feedback(np.array([.012,.042,.015,.015])),[12.,-12.,-36.,-36.])
        c=dict(scene("E"),delay_ticks=5,packet_loss=0.)
        b,m,v,_,s=stand.build(c)
        loop=instruments.loop(b,m,v,c,s.base)
        for opening,target in ((.02,12.),(.048,-12.)):
            v.qpos[loop.gap_q]=opening
            loop.drive(*s.command(0)[:3],close=cmd)
            np.testing.assert_allclose(loop.v.ctrl[loop.fingers],[target,target,-36.,-36.])
