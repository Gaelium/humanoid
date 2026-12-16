from unittest import TestCase

from cx.garment_rule import Recovery


class WallRecovery(TestCase):
    def setUp(self):
        self.model = Recovery()
        self.time = 0.

    def one(self,package=50,worker=48,paused=False,gpu=48,free=7000,dt=.055):
        self.time += dt
        return self.model.sample(self.time,package,worker,paused,gpu,free)

    def minute(self,**kwargs):
        r = None
        while r is None:
            r = self.one(**kwargs)
        return r

    def test_recover_one_step_per_five_minutes(self):
        self.one(package=83)
        self.assertEqual(self.model.ratio,7.)
        self.assertTrue(self.minute()["hot"])
        for value in (5.,3.,2.,1.):
            before = self.model.ratio
            for _ in range(4):
                self.assertEqual(self.minute()["after"],before)
            self.assertEqual(self.minute()["after"],value)
        for _ in range(6):
            self.assertEqual(self.minute()["after"],1.)

    def test_no_idle_or_sparse_recovery(self):
        self.assertTrue(self.minute(dt=.15)["hot"])
        for _ in range(5):
            self.assertEqual(self.minute(paused=True)["cool"],0)
        self.assertEqual(self.model.ratio,7.)

    def test_floor_and_repeated_falls(self):
        self.one(free=2500)
        self.minute()
        for _ in range(5):
            self.minute()
        self.assertEqual(self.model.ratio,5.)
        self.one(worker=72)
        self.assertEqual(self.minute()["blocked"],30)
        for _ in range(34):
            self.assertEqual(self.minute()["after"],7.)
        self.assertEqual(self.minute()["after"],5.)

    def test_thermal_slowdown_is_asymmetric(self):
        self.assertEqual(self.minute(package=66)["after"],1.)
        self.assertEqual(self.minute(package=66)["after"],2.)
        self.assertEqual(self.minute(package=71)["after"],7.)
        self.assertEqual(self.minute(gpu=70)["after"],7.)
        self.assertEqual(self.minute()["cool"],1)
        self.one(worker=70)
        self.assertEqual(self.minute()["cool"],0)

    def test_invalid_sample_or_extra_stop_is_fatal(self):
        for p in (dict(gpu=74),dict(package=85),dict(free=2303),dict(worker=76),
                  dict(gpu=float("nan")),dict(package=0),dict(free=float("inf"))):
            with self.assertRaises(RuntimeError):
                self.one(**p)
        self.one()
        with self.assertRaises(RuntimeError):
            self.one(dt=1.01)
