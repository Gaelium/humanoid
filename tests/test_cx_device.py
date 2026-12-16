"""Guard and telemetry logic on synthetic inputs, without GPU access."""
from io import StringIO
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

from cx import device


def sample(**changes):
    return dict(dict(temp=45, free=6120, worker=120., util=90, bandwidth=10, power=25.,
                     foreign=0, locked=0), **changes)


class GPU(TestCase):
    def test_registered_stages(self):
        jobs = dict(device.cloth_tasks())
        self.assertEqual(len(jobs), 42)
        self.assertEqual(jobs["cloth-nodes2-pilot"],
                         ("cxcloth.coupled_study", "--cell", "nodes2", "--max-blocks", "2"))
        self.assertNotIn("cloth-stagger2-pilot", jobs)
        for key, command in jobs.items():
            self.assertEqual(device.TASKS[key], command)
            if key.endswith("-resume"):
                self.assertEqual(command, jobs[key[:-7]]+("--resume",))

    def test_guard(self):
        device.guard(sample(temp=84, free=1332))
        device.guard(sample(temp=70, free=3328), True)
        for changes in (dict(temp=85), dict(temp=0), dict(free=1331), dict(locked=1),
                        dict(foreign=1), dict(temp=float("nan"))):
            with self.assertRaises(RuntimeError):
                device.guard(sample(**changes))
        with self.assertRaises(RuntimeError):
            device.guard(sample(free=3327), True)

    def test_advisory(self):
        with TemporaryDirectory() as folder:
            path = Path(folder).resolve()/"accelerator.lock"
            with device.exclusive(path):
                with self.assertRaises(BlockingIOError):
                    device.exclusive(path)
            with device.exclusive(path):
                self.assertTrue(path.is_file())
            link = path.parent/"alias"
            link.symlink_to(path)
            with self.assertRaises(ValueError):
                device.exclusive(link)

    def test_abort_without_restarting_device_worker(self):
        for changes in (dict(temp=85), dict(foreign=1), dict(free=1260)):
            proc, marker = Mock(), Mock()
            marker.exists.return_value = False
            proc.poll.side_effect = [None, -9]
            proc.returncode = -9
            log = StringIO()
            with patch.object(device, "read", return_value=sample(**changes)), \
                    patch.object(device.thermal, "read", return_value=62.), \
                    patch.object(device.thermal, "notify") as notify, \
                    patch("sys.stderr", new=StringIO()):
                with self.assertRaises(RuntimeError):
                    device.supervise(proc, None, None, [], marker, log)
            notify.assert_called_once_with(proc, signal.SIGKILL)
            self.assertIn(",abort,", log.getvalue())
