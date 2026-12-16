"""Time and sensor inputs are artificial. No signals are sent."""
from io import StringIO
import signal
import unittest
from unittest.mock import Mock, patch, call

from cx import cool


class LowerLoad(unittest.TestCase):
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
