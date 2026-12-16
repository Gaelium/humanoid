"""Synthetic host contention and pre-launch cooldown checks."""
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch
import signal

from cx import cool, quiet


class Load(TestCase):
    def test_bounded_additional_rest_around_predicted_peaks(self):
        with TemporaryDirectory() as folder:
            root = Path(folder).resolve()
            self.assertIsNone(quiet.anchor_for(root))
            (root/"heat").mkdir()
            p = root/"heat"/"period.utc"
            for bad in ("nan","0","broken","inf"):
                p.write_text(bad)
                self.assertRaises(ValueError,quiet.anchor_for,root)
            p.write_text("1797432715.762")
            origin = quiet.anchor_for(root)
        for cycle in (1,2,17,48):
            t = origin+cycle*quiet.PERIOD_S
            for dt in (-7.99,0.,5.99):
                self.assertTrue(quiet.pulse_rest(t+dt,origin))
            for dt in (-8.1,6.1,12.):
                self.assertFalse(quiet.pulse_rest(t+dt,origin))
        for past in (-1,0,49):
            self.assertFalse(quiet.pulse_rest(origin+past*quiet.PERIOD_S,origin))
        self.assertFalse(quiet.pulse_rest(t,None))

    def test_extra_window_keeps_sampling_and_ordinary_hold_survives_it(self):
        path = Mock()
        path.read_bytes.return_value = b"cpu 0\ncpu0 1 0 0 0 0 0 0\n"
        reader = quiet.Reader(path,anchor=100.)
        with patch.object(quiet.time,"time",return_value=100.+quiet.PERIOD_S) as wall:
            for k in range(16):
                self.assertTrue(reader.hold(k*.25))
            self.assertTrue(reader.hold(3.8))
            self.assertEqual(path.read_bytes.call_count,16)
            path.read_bytes.return_value = b"cpu 0\ncpu0 1 25 0 0 0 0 0\n"
            self.assertTrue(reader.hold(4.))
            wall.return_value += 7.
            self.assertTrue(reader.hold(4.05))
            self.assertTrue(reader.hold(4.25))
            self.assertEqual(reader.load.hits,1)

    def test_native_cli_continues_same_load_reader_after_launch(self):
        with TemporaryDirectory() as folder, \
                patch.object(cool.thermal,"ROOT",Path(folder).resolve()), \
                patch.object(cool.thermal,"sensors",return_value=[]), \
                patch.object(cool.os,"sched_getaffinity",return_value={28}), \
                patch.object(cool.signal,"signal"),patch.object(cool.Maintenance,"preflight"), \
                patch.object(cool.core_watch,"ThrottleWatch") as counters, \
                patch.object(cool,"wait_for_start",return_value=52.) as start, \
                patch.object(cool.subprocess,"Popen"),patch.object(cool,"supervise",return_value=0) as run, \
                patch("sys.argv",["cx.cool","--light","unittest"]),patch("sys.stderr",new=StringIO()):
            with self.assertRaises(SystemExit) as done:
                cool.main()
            self.assertEqual(done.exception.code,0)
            reader = start.call_args.kwargs["load"]
            self.assertIsInstance(reader,quiet.Reader)
            self.assertIs(run.call_args.kwargs.get("load"),reader)
            self.assertIs(run.call_args.kwargs.get("counters"),counters.return_value)
            self.assertTrue(run.call_args.kwargs["light"])

    def test_single_short_burst_sustained_load_and_last_sample(self):
        load = quiet.Load(100)
        short = {k:[6,1,4,1] for k in range(3)}
        self.assertFalse(load.sample(1,.2,short))
        self.assertFalse(load.sample(1.2,.2,{}))
        self.assertFalse(load.sample(1.4,.2,short))
        self.assertTrue(load.sample(1.6,.2,short))
        self.assertTrue(load.sample(4.59,.2,{}))
        self.assertFalse(load.sample(4.61,.2,{}))
        self.assertTrue(load.sample(5.,.2,{7:[0,12,0,0]}))
        self.assertFalse(load.sample(8.1,.2,{}))
        self.assertTrue(load.sample(9.,.2,{k:[18,0,0,0] for k in range(4)}))
        self.assertEqual(load.hits,3)
        for invalid in (-1,0,1.2):
            self.assertRaises(ValueError,load.sample,10,invalid,{})

    def test_reader_requires_quiet_start_and_recovers_gap(self):
        path = Mock()
        path.read_bytes.return_value = b"cpu 0\ncpu0 1 0 0 0 0 0 0\n"
        reader = quiet.Reader(path)
        for k in range(12):
            self.assertTrue(reader.hold(k*.25))
        self.assertFalse(reader.hold(3.))
        self.assertTrue(reader.hold(5.))
        self.assertTrue(reader.hold(5.01))
        self.assertEqual(path.read_bytes.call_count,14)
        path.read_bytes.return_value = b"cpu 0\n"
        self.assertRaises(ValueError,reader.hold,5.5)

    def test_busy_defers_even_cool_launch(self):
        load = Mock()
        load.hold.side_effect = [True,True,False,False,False]
        marker = Mock()
        marker.exists.return_value = False
        with patch.object(cool.thermal,"read",return_value=55.),patch.object(cool.time,"sleep") as rest:
            self.assertEqual(cool.wait_for_start([],marker,load=load),55.)
            self.assertEqual(rest.call_count,4)

    def test_extra_hold_never_cancels_temperature_stop(self):
        proc,load = Mock(),Mock()
        proc.poll.return_value = None
        load.hold.return_value = True
        record = StringIO()
        with patch.object(cool.thermal,"read",side_effect=[60.,94.]), \
                patch.object(cool.thermal,"notify") as notify,patch("sys.stderr",new=StringIO()):
            self.assertRaises(RuntimeError,cool.supervise,proc,[],record,light=True,load=load)
        self.assertEqual(notify.call_args_list[0].args[1],signal.SIGSTOP)
        self.assertIn(",94.0,abort,",record.getvalue())
        self.assertEqual(load.hold.call_count,1)

    def test_historical_trigger_never_changes_earlier_time(self):
        from cx.heat_contention import assess
        rows = [dict(t0=i/5,t2=(i+1)/5,t3=(i+1)/5+.001,lanes={"10":[0,18 if i==1 else 0,0,0]})
                for i in range(30)]
        check = assess(rows,100,{"onset":(0.,2.),"after":(.42,1.6)})
        self.assertFalse(check["onset"]["first_held"])
        self.assertEqual(check["onset"]["first_trigger_ms"],400.)
        self.assertEqual(check["onset"]["held_s"],1.6)
        self.assertTrue(check["after"]["first_held"])
        self.assertRaises(ValueError,assess,rows[:1],100,{"missing":(0.,1.)})

    def test_native_stop_records_changed_counters_even_at_low_package_reading(self):
        proc,counters = Mock(),Mock()
        proc.poll.return_value = None
        counters.check.side_effect = RuntimeError("step change")
        record = StringIO()
        with patch.object(cool.thermal,"read",return_value=56.), \
                patch.object(cool.thermal,"notify") as notify,patch("sys.stderr",new=StringIO()):
            with self.assertRaisesRegex(RuntimeError,"step change"):
                cool.supervise(proc,[],record,light=True,counters=counters)
        self.assertEqual(notify.call_args_list[0].args[1],signal.SIGTERM)
        self.assertIn(",56.0,abort,",record.getvalue())
