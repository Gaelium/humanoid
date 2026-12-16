"""Time and sensor inputs are artificial. No signals are sent."""
from io import StringIO
import signal
import unittest
from unittest.mock import Mock, patch, call

from cx import cool


class LowerLoad(unittest.TestCase):
    def test_quiet_period_and_optional_lower_rate(self):
        p = cool.Pace(light=True)
        self.assertTrue(p.hold(.05,False))
        self.assertTrue(p.hold(.34,True))
        self.assertFalse(p.hold(.01,True))
        self.assertTrue(p.hold(.05,False,85))
        for _ in range(59):
            self.assertTrue(p.hold(1.,True,55))
        self.assertTrue(p.hold(1.,True,52,maintenance=True))
        for _ in range(59):
            self.assertTrue(p.hold(1.,True,55))
        self.assertFalse(p.hold(1.,True,55))

    def test_service_cpu_delta_and_counter_reset(self):
        m = cool.Maintenance()
        m.path = Mock()
        m.path.read_text.side_effect = [
            "usage_usec 1000", "usage_usec 5999", "usage_usec 10999",
            "usage_usec 4", FileNotFoundError(), "usage_usec 8000"]
        with patch.object(cool.Maintenance,"running",return_value=[]), patch("sys.stderr",new=StringIO()):
            self.assertEqual([m.busy(t) for t in (1.,1.1,1.25,1.50,2.,3.,4.)],
                             [False,False,False,True,False,False,False])
        self.assertEqual(m.hits,1)

    def test_stricter_optional_work_rest_and_nonbanking(self):
        p = cool.Pace()
        self.assertTrue(p.hold(.05,False))
        self.assertTrue(p.hold(.149,True))
        self.assertFalse(p.hold(.001,True))
        self.assertFalse(p.hold(.4,True))
        self.assertTrue(p.hold(.08,False))
        self.assertTrue(p.hold(.20,True))
        self.assertFalse(p.hold(.04,True))
        for dt in (-.1,1.001,float("nan")):
            with self.assertRaises(RuntimeError):
                p.hold(dt,False)

    def test_pacing_cannot_resume_a_hot_cpu(self):
        proc = Mock()
        proc.poll.side_effect = [None]*6+[0,0]
        proc.returncode = 0
        stream = StringIO()
        with patch.object(cool.Maintenance,"busy",return_value=False), \
                patch.object(cool.thermal, "read", side_effect=[60,76,70,70,73,65]), \
                patch.object(cool.thermal, "notify") as notify, \
                patch.object(cool.time, "monotonic", side_effect=[0,.05,.1,.2,.25,.56,.61,.62]), \
                patch("sys.stderr", new=StringIO()):
            cool.supervise(proc, [], stream, paced=True)
        self.assertEqual(notify.call_args_list,[call(proc,signal.SIGSTOP),call(proc,signal.SIGCONT)])
        self.assertIn(",0.61,65,run,0.56,76",stream.getvalue())

    def test_warm_and_cold(self):
        c = cool.Control(0.)
        self.assertEqual(c.update(.02, 68), "run")
        self.assertEqual(c.update(.03, 72), "rest")
        self.assertEqual(c.update(.09, 72), "run")
        self.assertEqual(c.update(.17, 73), "run")
        self.assertEqual(c.update(.25, 73), "rest")
        self.assertAlmostEqual(c.total, .06)
        self.assertEqual(c.update(.90, 62), "run")
        self.assertAlmostEqual(c.total, .71)

    def test_hysteresis_and_timeout(self):
        c = cool.Control(11.)
        self.assertEqual(c.update(12., 76), "rest")
        self.assertEqual(c.update(12.2, 57), "rest")
        self.assertEqual(c.update(12.6, 67), "rest")
        self.assertEqual(c.update(12.7, 65), "run")
        self.assertEqual(c.update(13., 85), "rest")
        self.assertEqual(c.update(17., 54), "rest")
        self.assertEqual(c.update(18., 60), "run")
        self.assertEqual(c.update(19., 83), "rest")
        self.assertEqual(c.update(140., 70), "abort")
        self.assertEqual(c.peak, 85.)
        with self.assertRaises(ValueError):
            c.update(90., 75)
        with self.assertRaises(ValueError):
            c.update(150., float("nan"))

    def test_high_spike_aborts_child(self):
        proc = Mock()
        proc.poll.return_value = None
        stream = StringIO()
        with patch.object(cool.thermal, "read", return_value=98.), \
                patch.object(cool.thermal, "notify") as notify:
            with self.assertRaisesRegex(RuntimeError, "abort"):
                cool.supervise(proc, [], stream)
        self.assertEqual(notify.call_args_list,
                         [call(proc, signal.SIGTERM), call(proc, signal.SIGCONT)])
        self.assertIn(",98.0,abort,", stream.getvalue())

    def test_preflight_waits_after_storage_scan(self):
        marker = Mock()
        marker.exists.return_value = False
        with patch.object(cool.thermal,"read",side_effect=[64.,71.,64.,63.,65.]), \
                patch.object(cool.time,"sleep") as rest:
            self.assertEqual(cool.wait_for_start([], marker),65.)
            self.assertEqual(rest.call_count,4)
        with patch.object(cool.thermal,"read",return_value=95.):
            with self.assertRaisesRegex(RuntimeError,"No worker started"):
                cool.wait_for_start([], marker)
        marker.exists.return_value = True
        with self.assertRaisesRegex(RuntimeError, "Global pause"):
            cool.wait_for_start([], marker)
