import unittest
from types import SimpleNamespace
import numpy as np

from robot.sensor_link import Delay,HandFrame,Link
from robot.home_percept import ContactCheck


class GripDelay(unittest.TestCase):
    def test_immutable_packet(self):
        a=np.array([.01,.02,.03,.04])
        s=SimpleNamespace(contacts=lambda tag:{"a":1,"b":2}[tag],gap=lambda:a)
        h=HandFrame.read(s)
        a[:]=0.
        self.assertEqual(h.gap(),(.01,.02,.03,.04))
        self.assertEqual((h.contacts(),h.contacts("b")),(3,2))

    def test_causal_echo(self):
        for lag in (0,5,20,100):
            x=Link(lag)
            for i in range(24):
                s=SimpleNamespace(contacts=lambda tag:i%3,gap=lambda:(i,1,2,3))
                w=x.normals(i*.005,[(0.,0.,i),(0.,0.,-i)])
                a=x.grip(i*.005,s)
                j=i-lag//5
                if j<0:
                    self.assertIsNone(a)
                    self.assertIsNone(w)
                else:
                    self.assertEqual(w,(j,-j))
                    self.assertEqual(a.gap()[0],j)
                    self.assertEqual(a.contacts(),2*(j%3))
            self.assertEqual(x.report(),dict(feedback_ms=lag,hand_frames=24,wrist_frames=24))

    def test_clock(self):
        with self.assertRaises(ValueError):
            Delay(7)
        chan=Delay(20)
        chan.transfer(0.,"A")
        with self.assertRaises(ValueError):
            chan.transfer(.010,"B")

    def test_last_contact_loss_can_escape(self):
        plan=SimpleNamespace(names=["Grip","Lift","Release"],path=SimpleNamespace(t=[0.,.25,.5,1.]),
                             grips=["a","a",""],duration=1.)
        for ms in (0,20):
            check=ContactCheck(plan)
            link=Delay(ms)
            for i in range(200):
                t=i*.005
                health=0 if 46<=i<50 or i>=100 else 2
                packet=link.transfer(t,HandFrame((health,0),(.02,.02,.04,.04)))
                if packet:
                    check.sample(t,"Grip" if i<50 else "Lift","a",packet)
            report=check.report()
            self.assertEqual(report["flag_grip"],ms==0)
            self.assertTrue(report["clear"])
