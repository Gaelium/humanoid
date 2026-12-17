from unittest import TestCase

from cx.garment_active import Isolated


class RecoveryTime(TestCase):
    def setUp(self):
        self.policy = Isolated()
        self.t = 0.

    def point(self,p=50,w=49,g=50,m=7000,rest=False,dt=.055):
        self.t += dt
        return self.policy.sample(self.t,p,w,rest,g,m)

    def finish(self,**kwargs):
        row = None
        while row is None:
            row = self.point(**kwargs)
        return row

    def pulse(self,**kwargs):
        self.point()
        self.point(p=83)
        self.assertEqual(self.policy.ratio,7.)
        self.point(**kwargs)
        self.assertTrue(self.finish()["hot"])

    def test_only_isolated_single_cool_neighbors(self):
        self.pulse()
        for expected in (7.,5.,3.,2.,1.,1.):
            self.assertEqual(self.finish()["after"],expected)
        self.pulse()
        for _ in range(6):
            self.assertEqual(self.finish()["after"],7.)

    def test_two_samples_or_missing_cool_adjacency(self):
        for case in (dict(p=83),dict(w=66),dict(p=71),dict(g=61),dict(dt=.16),dict(m=3000)):
            with self.subTest(case=case):
                self.setUp()
                self.pulse(**case)
                for _ in range(4):
                    self.assertEqual(self.finish()["after"],7.)
                self.assertEqual(self.finish()["after"],5.)

    def test_hot_start_and_device_warning_do_not_qualify(self):
        for kwargs in (dict(p=84),dict(g=70),dict(m=2650),dict(w=72)):
            with self.subTest(point=kwargs):
                self.setUp()
                self.point(**kwargs)
                self.finish()
                self.assertFalse(self.policy.fast)
                self.assertEqual(self.finish()["after"],7.)
                self.assertEqual(self.finish()["after"],7.)

    def test_cancel_if_no_work_or_bad_monitor_or_sustained_warmth(self):
        for case in (dict(rest=True),dict(dt=.075),dict(w=69),dict(g=68),dict(m=3000),dict(p=58)):
            with self.subTest(case=case):
                self.setUp()
                self.pulse()
                self.finish()
                self.assertEqual(self.finish(**case)["after"],7.)
                self.assertFalse(self.policy.fast)
                for _ in range(4):
                    self.assertEqual(self.finish()["after"],7.)

    def test_all_stops_retained_even_after_isolated_high(self):
        for case in (dict(p=85),dict(g=74),dict(m=2303),dict(w=76),dict(dt=1.1)):
            self.setUp()
            self.point()
            self.point(p=83)
            with self.assertRaises(RuntimeError):
                self.point(**case)

    def test_second_fall_after_one_step_has_unchanged_block(self):
        self.pulse()
        self.finish()
        self.assertEqual(self.finish()["after"],5.)
        self.point(p=84)
        self.assertEqual(self.finish()["blocked"],30)
        self.assertFalse(self.policy.fast)
