from unittest import TestCase

from cx.garment_live import Steady


class SteadyTrial(TestCase):
    def setUp(self):
        self.policy = Steady()
        self.t = 0.

    def point(self,p=50,w=52,g=53,m=7313,rest=False):
        self.t += .054
        return self.policy.sample(self.t,p,w,rest,g,m)

    def window(self,**values):
        r = None
        while r is None:
            r = self.point(**values)
        return r

    def test_never_promote_past_qualified_ceiling(self):
        for _ in range(6):
            self.assertEqual(self.window()["after"],2.)

    def test_one_warm_window_and_five_cool(self):
        self.assertEqual(self.window(p=56)["after"],3.)
        for _ in range(4):
            self.assertEqual(self.window()["after"],3.)
        self.assertEqual(self.window()["after"],2.)
        for _ in range(100):
            self.point(p=64)
        self.assertEqual(self.window()["after"],3.)

    def test_original_alarm_and_repeated_penalty(self):
        self.point(p=83)
        self.assertEqual(self.policy.ratio,7.)
        self.assertTrue(self.window()["hot"])
        for _ in range(5):
            self.window()
        self.assertEqual(self.policy.ratio,5.)
        self.point(g=70)
        self.assertEqual(self.window()["blocked"],30)
        self.assertEqual(self.policy.ratio,7.)

    def test_high_priority_never_cancelled(self):
        for _ in range(4):
            self.assertEqual(self.window(p=64)["after"],7. if self.policy.count>=3 else (3. if self.policy.count==1 else 5.))
        with self.assertRaises(RuntimeError):
            self.point(p=85)

    def test_resets_before_fifth_if_tail_too_warm(self):
        self.window(p=56)
        for _ in range(4):
            self.window()
        for _ in range(100):
            self.point(p=65)
        self.assertEqual(self.window()["after"],5.)
        self.assertEqual(self.policy.cool,0)
