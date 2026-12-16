"""Controlled pacing without a real GPU, hot CPU, or simulation."""
from io import StringIO
from unittest import TestCase
from unittest.mock import Mock, patch
import signal

from cx import cool, device, pace_trial as study
from tests.test_cx_device import sample


def trial(mode="cpu",level=0):
    rows = []
    for i in range(4*level,4*level+4):
        r = study.entry(mode,i)
        w = dict(p95_C=63.,worker_C=61.,possible_work_highs=0,suspended_highs=0,
                 peak_C=71.,median_C=54.,other=.5,GPU_C=52.,min_free=7048,allocation=160,
                 activity=46)
        rows.append(dict(**r,control_sha256=r["case"],result_sha256="match",work=w,
                         idle=dict(w,median_C=51.),rise_C=12.,wall_s=40. if r["candidate"] else 50.))
    return rows


class Pace(TestCase):
    def test_all_adjacent_levels_and_matched_tasks(self):
        for mode in ("cpu","cloth"):
            for level in range(4):
                rows = trial(mode,level)
                gate = study.step(rows)
                self.assertTrue(gate["passed"])
                self.assertEqual(gate["speedup"],1.25)
                a,b = study.RATIOS[level:level+2]
                self.assertEqual([r["ratio"] for r in rows],[a,b,b,a])
                self.assertEqual([r["case"] for r in rows[::2]],list(study.WORK[mode]))
                self.assertRaises(ValueError,study.step,rows[::-1])
                self.assertRaises(ValueError,study.step,rows[:3])
                rows[0]["result_sha256"] = "changed"
                self.assertRaises(ValueError,study.step,rows)
        self.assertRaises(ValueError,study.entry,"cpu",16)

    def test_thermal_exposure_unequal_background_and_slowdown_veto_speed(self):
        for change in (dict(p95_C=71.),dict(worker_C=76.),dict(possible_work_highs=1),
                       dict(peak_C=90.),dict(GPU_C=74.),dict(min_free=2047),
                       dict(activity=0),dict(allocation=0),dict(other=2.)):
            rows = trial("cloth")
            rows[1]["work"].update(change)
            self.assertFalse(study.step(rows)["passed"])
        for change in (dict(wall_s=51.),dict(rise_C=21.)):
            rows = trial()
            rows[2].update(change)
            self.assertFalse(study.step(rows)["passed"])
        rows = trial()
        rows[1]["idle"]["median_C"] = 57.
        self.assertFalse(study.step(rows)["passed"])
        rows = trial()
        rows[1]["wall_s"],rows[2]["wall_s"] = 30.,55.01
        self.assertIn("slower-cup",study.step(rows)["failures"])

    def test_rest_evidence_does_not_remove_a_high_sample(self):
        result = dict(idle=1.,start=16.,end=24.,wall_s=8.,idle_cpu_s=.001,cpu_s=1.)
        data = [dict(t=i/10.,package=87. if i in (90,179,185) else 50.,worker=50.,
                     gpu=0,free=0,allocation=0,activity=0,off=.6,after_rest_s=3. if i==179 else .2)
                for i in range(250)]
        report = study.summarize(result,data)
        self.assertEqual(report["idle"]["idle_highs"],1)
        w = report["work"]
        self.assertEqual((w["peak_C"],w["possible_work_highs"],w["suspended_highs"]),(87.,1,1))
        self.assertRaises(ValueError,study.summarize,result,data[:50]+data[62:])

    def test_production_falls_back_on_warm_interval_and_never_upshifts(self):
        meter = study.Meter.__new__(study.Meter)
        meter.trial = False
        meter.ratio,meter.last_run = 1,0.
        meter.last_load,meter.background,meter.bin = 2.,.3,[]
        load = Mock(last=2.)
        with patch("sys.stderr",new=StringIO()):
            meter.observe(5.,85.,62.,True,load)
            self.assertEqual(meter.ratio,1)
            for i in range(6,68):
                meter.observe(i,71.,62.,False,load)
            self.assertEqual(meter.ratio,7)
            meter.observe(68.,50.,52.,False,load)
            self.assertEqual(meter.ratio,7)

    def test_native_guard_aborts_regardless_of_fastest_ratio(self):
        for violation in ("package","core","counter"):
            proc,counters,load,meter = Mock(),Mock(),Mock(),Mock()
            proc.poll.return_value = None
            load.hold.return_value = False
            meter.ratio = 1
            meter.temperature.return_value = 94. if violation=="core" else 56.
            if violation=="counter":
                counters.check.side_effect = RuntimeError("New throttle")
            with patch.object(cool.thermal,"read",return_value=94. if violation=="package" else 56.), \
                    patch.object(cool.thermal,"notify") as notify,patch("sys.stderr",new=StringIO()):
                self.assertRaises(RuntimeError,cool.supervise,proc,[],StringIO(),
                                  light=True,counters=counters,load=load,meter=meter)
            self.assertEqual(notify.call_args_list[0].args[1],signal.SIGTERM)
            meter.observe.assert_not_called()

    def test_device_limits_still_abort_on_first_unsafe_sample(self):
        for event in (sample(temp=85),sample(free=1331),sample(foreign=1),sample(locked=1),sample()):
            proc,marker,lanes,load,meter = Mock(),Mock(),Mock(),Mock(),Mock()
            proc.poll.side_effect = [None,-9]
            proc.returncode = -9
            load.load.hits = 0
            marker.exists.return_value = False
            meter.ratio = 1
            lanes.read.return_value = dict(core_guard=50.,core_worker=52.,throttle_guard=0,throttle_worker=0)
            with patch.object(device,"read",return_value=event), \
                    patch.object(cool.thermal,"read",return_value=94. if event==sample() else 60.), \
                    patch.object(cool.thermal,"notify") as notify,patch("sys.stderr",new=StringIO()):
                self.assertRaises(RuntimeError,device.supervise,proc,None,None,[],marker,StringIO(),
                                  lanes=lanes,light=True,counters=Mock(),load=load,meter=meter)
            self.assertEqual(notify.call_args_list[0].args[1],signal.SIGKILL)
            meter.observe.assert_not_called()
