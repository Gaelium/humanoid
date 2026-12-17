from unittest import TestCase

from cx.device_restore import Rule,opportunity


class Rest(TestCase):
    def setUp(self):
        self.r = Rule()

    def tick(self,warning=0,**extras):
        fields = dict(package=83 if warning else 80,n=1140,worker=55,gpu=49,free=7290,p95=61,
                      median=54,run_s=8,hot=bool(warning),minute=self.r.minute+1)
        return self.r.close(dict(fields,**extras),warning)

    def run_minutes(self,n):
        return [self.tick()["after"] for i in range(n)]

    def test_progress(self):
        self.assertEqual(self.tick(1)["after"],7.)
        self.assertEqual(self.run_minutes(8),[7.,5.,5.,3.,3.,3.,2.,2.])
        self.tick(1)
        self.assertEqual(self.run_minutes(9),[7.,5.,5.,3.,3.,3.,3.,3.,3.])
        self.tick(1)
        self.assertEqual(self.run_minutes(6),[7.,5.,5.,5.,5.,5.])

    def test_sustained(self):
        for warning,extras in ((1,dict(package=84)),(2,{}),(1,dict(worker=72,package=81)),
                               (1,dict(free=2600)),(0,dict(n=999,hot=True))):
            self.r = Rule()
            self.assertEqual(self.tick(warning,**extras)["blocked"],30)
            self.assertEqual(self.run_minutes(30),[7.]*30)
            self.assertEqual(self.run_minutes(3),[7.,5.,5.])

    def test_streak(self):
        self.tick(1)
        self.tick()
        self.tick(run_s=2.99)
        self.assertEqual(self.run_minutes(7),[7.,5.,5.,3.,3.,3.,2.])
        self.assertEqual(self.tick(median=56)["after"],3.)
        self.assertEqual(self.tick(p95=64)["after"],5.)

    def test_no_cutoff_overrides(self):
        for kwargs in (dict(package=85),dict(gpu=74),dict(worker=76),dict(free=2222)):
            with self.assertRaises(RuntimeError):
                self.tick(1,**kwargs)
        self.assertEqual(opportunity([7,7,7,7]),.125)
