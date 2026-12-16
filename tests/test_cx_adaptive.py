"""Stateless checks using synthetic minute bins. No solver, sensor polls or device calls."""
from unittest import TestCase

from cx import adaptive as a, adaptive_replay as replay, cool


def minute(**changes):
    return dict(dict(samples=1150,median_C=51.,p95_C=61.,peak_C=78.,worker_C=61.,
                     other=.7,suspended_highs=0,possible_work_highs=0,
                     GPU_C=0,min_free=0,allocation=0,activity=0),**changes)


def heat(peak=85.):
    return minute(peak_C=peak,possible_work_highs=1)


def policy(shadow=False):
    return a.Recovery(a.REPORT.read_bytes(),replay=shadow)


class Recovery(TestCase):
    def test_cold_start_dwell_and_qualified_ceiling(self):
        state = policy()
        self.assertEqual(state.ratio,7)
        incoming = [state.close(minute(),4.)["before"] for _ in range(40)]
        self.assertEqual(incoming,[7]*5+[5]*5+[3]*5+[2]*25)
        with self.assertRaises(ValueError):
            a.Recovery(a.REPORT.read_bytes()+b" ")
        with self.assertRaises(ValueError):
            state.close(minute())

    def test_quiet_or_marginal_minutes_cannot_buy_a_promotion(self):
        for change in (dict(median_C=55.01),dict(samples=999),dict(p95_C=65.001),dict(peak_C=82.1),
                       dict(worker_C=69.),dict(other=1.25001)):
            state = policy()
            for i in range(4):
                state.close(minute(),3.)
            self.assertEqual(state.close(minute(**change),4.)["streak"],0)
            self.assertEqual(state.close(minute(),2.99)["streak"],0)
            self.assertEqual(state.ratio,7)
        with self.assertRaises(ValueError):
            policy(True).close(minute(),4.)

    def test_instant_fall_latches_even_if_the_worker_is_cool(self):
        for temp,worker,stats in ((85.,48.,heat()),(71.,76.,minute(worker_C=76.)),
                                  (87.,48.,minute(peak_C=87.,suspended_highs=3))):
            state = policy(True)
            state.immediate(temp,worker)
            self.assertEqual((state.ratio,state.opening),(7,2))
            state.immediate(temp,worker)
            self.assertEqual(state.close(stats)["after"],7)
            for _ in range(4):
                state.close(minute())
            self.assertEqual(state.ratio,7)
            self.assertEqual(state.close(minute())["after"],5)
        state = policy(True)
        self.assertEqual(state.close(minute(p95_C=70.))["after"],2)
        self.assertEqual(state.close(minute(p95_C=70.01))["after"],7)

    def test_repeated_falls_have_a_longer_hold(self):
        state = policy(True)
        state.close(heat())
        for _ in range(5):
            state.close(minute())
        self.assertEqual(state.ratio,5)
        self.assertEqual(state.close(heat())["wait"],30)
        for _ in range(34):
            self.assertEqual(state.close(minute())["after"],7)
        self.assertEqual(state.close(minute())["after"],5)

    def test_no_return_from_severe_temperature_or_error(self):
        state = policy(True)
        state.close(heat(90.))
        for _ in range(75):
            self.assertEqual(state.close(minute())["after"],7)
        self.assertTrue(state.veto)
        for x in (94.,96.,0.,float("nan")):
            with self.assertRaises(RuntimeError):
                state.immediate(x,52.)
            with self.assertRaises(RuntimeError):
                state.immediate(52.,x)
        state = policy(True)
        state.immediate(85.,48.)
        with self.assertRaises(ValueError):
            state.close(minute())

    def test_native_only_and_fail_closed(self):
        for bad in (dict(other=float("nan")),dict(activity=5),dict(GPU_C=61.),dict(min_free=5000),
                    dict(allocation=1),dict(samples=1),dict(p95_C=91.),dict(peak_C=85.),
                    dict(suspended_highs=1),dict(possible_work_highs=-1)):
            with self.assertRaises(ValueError):
                policy().close(minute(**bad))

    def test_guard_debt_and_quiet_survive_a_rate_change(self):
        meter = policy()
        for _ in range(4):
            meter.close(minute(),4.)
        pace = cool.Pace(light=True)
        self.assertTrue(pace.hold(.05,False))
        pace.ratio = meter.close(minute(),4.)["after"]
        self.assertEqual(pace.ratio,5)
        self.assertTrue(pace.hold(.3,True))
        self.assertAlmostEqual(pace.remaining,.05)
        self.assertTrue(pace.hold(.05,True,85.))
        for _ in range(59):
            self.assertTrue(pace.hold(1.,True))
        self.assertTrue(pace.hold(.9,True))
        self.assertTrue(pace.hold(.1,True,maintenance=True))
        self.assertEqual(pace.quiet,60.)
        self.assertEqual(cool.Control(0.).update(.05,94.),"abort")

    def test_causal_count_and_censoring(self):
        state = policy(True)
        data = []
        for m in range(1,451):
            x = heat() if m in (46,212,221,444) else minute()
            data.append(dict(**state.close(x),recorded=2 if m<46 else 7,
                             peak_C=x["peak_C"],p95_C=x["p95_C"],worker_C=x["worker_C"]))
        stats = replay.assess(data,211)
        self.assertEqual(stats["minutes"],240)
        # Minutes 213–217, 222–256 and 445–449 enter at the lowest duty.
        self.assertEqual(stats["entry_rates"]["7"],5+35+5)
        self.assertEqual(stats["high_within_5"],[217])
        self.assertEqual(stats["censored"],[449])
        self.assertTrue(replay.candidate(stats))
        for change in (dict(permanent_veto=True),dict(opportunities=119),
                       dict(high_within_5=[221,256,301]),dict(longest_at_2_without_high=19)):
            self.assertFalse(replay.candidate(dict(stats,**change)))
        with self.assertRaises(ValueError):
            replay.assess(data[:-2]+data[-1:],211)
        with self.assertRaises(ValueError):
            replay.candidate(replay.assess(data[:-1],211))

    def test_reject_a_truncated_or_substituted_source(self):
        with self.assertRaises(ValueError):
            replay.decode(b"Pacing cpu 2 qualified\nProduction minute 2 {}\n",178)
        with self.assertRaises(ValueError):
            replay.decode(b"Pacing cpu 2 qualified\n"+b"Production minute 2 {}\n"*178,178)
