"""Known trip histories and synthetic shutdown timings."""
from io import StringIO
import signal
from unittest import TestCase
from unittest.mock import Mock, patch

from cx import cool, device, heat_incident as incident
from tests.test_cx_device import sample


class Limits(TestCase):
    def test_restart_gap_does_not_waive_shutdown(self):
        rows = [
            dict(cpu=55, state="run", utc="2026-12-16T12:08:32.739+00:00", s=1),
            dict(cpu=85, state="rest", utc="2026-12-16T12:08:32.789+00:00", s=1.05),
            dict(cpu=58, state="run", utc="2026-12-16T12:08:32.839+00:00", s=1.1),
            dict(cpu=90, state="rest", utc="2026-12-16T12:08:32.889+00:00", s=1.15),
            dict(cpu=94, state="abort", utc=incident.STOP, s=1.25)]
        self.assertEqual(incident.describe(rows)["recorded_ge85_last_2s"],3)
        self.assertIsNone(incident.describe(rows[:-1]))
        data = [dict(r,temp=48,free=6000) for r in rows]
        scored = incident.replay(data)
        self.assertEqual(scored["would_hold_s"],.05)
        self.assertTrue(scored["still_held_at_abort"])
        self.assertEqual(scored["hot_prior_run"],2)
        data[-1]["state"] = "rest"
        self.assertRaises(ValueError,incident.replay,data)

    def test_light_always_aborts_on_cpu_gpu_or_low_memory(self):
        for package,second in ((94,sample()),(56,sample(temp=85)),(57,sample(free=1331)),
                               (55,sample(locked=1)),(52,sample(foreign=1))):
            proc,marker = Mock(),Mock()
            marker.exists.return_value = False
            proc.poll.side_effect = [None,None,-9]
            proc.returncode = -9
            stream = StringIO()
            with patch.object(device,"read",side_effect=[sample(),second]), \
                    patch.object(cool.Maintenance,"busy",return_value=True), \
                    patch.object(device.thermal,"read",side_effect=[86,package]), \
                    patch.object(device.thermal,"notify") as notify, \
                    patch.object(device.time,"monotonic",side_effect=[0.,.05,.1,.11]), \
                    patch("sys.stderr",new=StringIO()):
                self.assertRaises(RuntimeError,device.supervise,proc,None,None,[],marker,stream,light=True)
            self.assertEqual([c.args[1] for c in notify.call_args_list],[signal.SIGSTOP,signal.SIGKILL])
            self.assertIn(",abort,",stream.getvalue().splitlines()[-1])

    def test_all_logical_cpus_including_siblings(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from cx.core_watch import ThrottleWatch
        with TemporaryDirectory() as folder:
            for i in range(2):
                base = Path(folder)/f"cpu{i}"
                (base/"topology").mkdir(parents=True)
                (base/"topology/core_id").write_text("4")
                (base/"thermal_throttle").mkdir()
                path = base/"thermal_throttle/core_throttle_count"
                path.write_text("0")
            watch = ThrottleWatch(Path(folder))
            self.assertEqual(len(watch.baseline),2)
            watch.check(0.)
            path.write_text("3")
            watch.check(.99)
            with self.assertRaisesRegex(RuntimeError,"1, 4, 3"):
                watch.check(.99,final=True)
            with self.assertRaisesRegex(RuntimeError,"1, 4, 3"):
                watch.check(1.)

    def test_watch_terminates_supervised_worker(self):
        proc,marker,watch = Mock(),Mock(),Mock()
        proc.poll.side_effect = [None,-9]
        proc.returncode = -9
        marker.exists.return_value = False
        watch.check.side_effect = RuntimeError("Core changed")
        log = StringIO()
        with patch.object(device,"read",return_value=sample()), \
                patch.object(device.thermal,"read",return_value=55), \
                patch.object(device.thermal,"notify") as notify, \
                patch("sys.stderr",new=StringIO()):
            with self.assertRaisesRegex(RuntimeError,"Core changed"):
                device.supervise(proc,None,None,[],marker,log,light=True,counters=watch)
        notify.assert_called_once_with(proc,signal.SIGKILL)
        self.assertIn(",abort,",log.getvalue().splitlines()[-1])

    def test_throttle_channel_is_first_sibling_and_only_bounds_a_gap(self):
        from datetime import datetime
        t = datetime.fromisoformat(incident.STOP).timestamp()
        cores = {"11":20,"10":20,"28":44}
        a,b = {"20":5,"44":1},{"20":12,"44":1}
        before = [dict(cores=cores,throttle=a),dict(t3=t-10),dict(throttle=a)]
        after = [dict(cores=cores,throttle=b,utc=t+5),dict(throttle=b)]
        gap = incident.counters(before,after)
        self.assertEqual(gap["window_s"],15.)
        self.assertEqual(gap["changed"],[dict(core=20,lanes=[10,11],observed_lane=10,delta=7)])
        after[-1]["throttle"] = a
        self.assertRaises(ValueError,incident.counters,before,after)
