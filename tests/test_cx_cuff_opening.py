from types import SimpleNamespace
import unittest
import numpy as np

from cx.cuff_opening import Approach, opening, schedule
from robot.instruments import Jaws


def sample(t):
    if t < 4.98:
        phase = "Set height"
    elif t < 7.89:
        phase = "Extend"
    elif t < 10.20:
        phase = "Touch"
    elif t < 14.51:
        phase = "Grip"
    else:
        phase = "Release"
    return phase, None, None, None, "a" if phase == "Grip" else ""


class Preshape(unittest.TestCase):
    def setUp(self):
        self.base = SimpleNamespace(gap=.036,effort=2.3,duration=17.93,at=sample)

    def test_order_and_band(self):
        self.assertAlmostEqual(opening(6.435,"Extend",""), .026)
        self.assertEqual(opening(10.1,"Touch",""),.016)
        self.assertEqual(opening(10.2,"Grip","a"),.036)
        self.assertEqual(opening(14.52,"Release",""),.036)
        for call in ((5.5,"Touch","a"),(6.,"Release",""),(8.,"Extend",""),(-.001,"Stand by","")):
            with self.assertRaises(RuntimeError):
                opening(*call)

    def test_actual_feedback_and_delayed_packet(self):
        p = Approach(self.base)
        p.at(9.9)
        gap = np.full(4,.018)
        packet = Jaws(.5*p.gap)
        self.assertFalse(p.gap.flags.writeable)
        close = p.at(10.22)
        act = Jaws(.5*p.gap,force=(-2.3,-2.3,None,None))
        np.testing.assert_allclose(act.feedback(gap),[-2.3,-2.3,0.,0.])
        self.assertEqual(close,sample(10.22))
        p.at(15.)
        np.testing.assert_allclose(packet.feedback(gap),[-12.,-12.,0.,0.])
        np.testing.assert_allclose(Jaws(.5*p.gap).feedback(gap),np.zeros(4))
        self.assertEqual(self.base.gap,.036)

    def test_all_samples(self):
        a = SimpleNamespace(z={"grasp":"a"}, b=SimpleNamespace(arms=[(1,"a"),(-1,"b")],
                            d=SimpleNamespace(rate=200)),p=self.base)
        x = schedule(a)
        self.assertEqual(x["frames"],3586)
        self.assertAlmostEqual(x["slide_rate_m_s"],.015/2.91,places=6)
        a.b.arms.reverse()
        with self.assertRaises(RuntimeError):
            schedule(a)
