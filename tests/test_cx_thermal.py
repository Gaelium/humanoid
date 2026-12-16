"""No host signal or real hardware is required for the supervisor tests."""
import io
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import call, Mock, patch

from cx import thermal


class Temperature(unittest.TestCase):
    def test_use_named_zones(self):
        with TemporaryDirectory() as d:
            folder = Path(d)
            with self.assertRaises(RuntimeError):
                thermal.sensors(folder)
            for number, kind, value in ((3,"SEN3",48050),(11,"x86_pkg_temp",94000),
                                        (23,"x86_pkg_temp",63000)):
                root = folder/f"thermal_zone{number}"
                root.mkdir()
                (root/"type").write_text(kind+"\n")
                (root/"temp").write_text(str(value))
            probes = thermal.sensors(folder)
            self.assertEqual(len(probes), 2)
            self.assertEqual(thermal.read(probes),94.)
            probes[0].write_text("-1")
            with self.assertRaises(ValueError):
                thermal.read(probes)

    def test_scope(self):
        proc = Mock(pid=4711)
        proc.poll.return_value = None
        with patch("os.killpg") as kill, patch("os.getpgid",return_value=13):
            with self.assertRaises(RuntimeError):
                thermal.notify(proc,signal.SIGSTOP)
            kill.assert_not_called()

    def test_hysteresis(self):
        proc = Mock(returncode=0)
        proc.poll.side_effect = [None]*5+[0]
        out = io.StringIO()
        with patch.object(thermal,"read",side_effect=[78,84,82,76,83]), \
                patch.object(thermal,"notify") as notify:
            self.assertEqual(thermal.supervise(proc,[],out),0)
            self.assertEqual(notify.call_args_list,
                             [call(proc,signal.SIGSTOP),call(proc,signal.SIGCONT)])
        self.assertIn(",84,1,",out.getvalue())

    def test_blocked_sensor_interrupts_only_this_job(self):
        proc = Mock()
        proc.poll.return_value = None
        with patch.object(thermal,"read",side_effect=[89,OSError("sensor")]), \
                patch.object(thermal,"notify") as notify:
            with self.assertRaises(OSError):
                thermal.supervise(proc, [], io.StringIO())
        self.assertEqual(notify.call_args_list, [call(proc,s) for s in
                        (signal.SIGSTOP,signal.SIGTERM,signal.SIGCONT)])
