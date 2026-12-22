import csv
import io
import unittest
from unittest.mock import patch

from cx import epoch_native, room_epoch, thermal_epoch as epoch


def series(seconds, device=False):
    return [dict(t=i, package=53., worker=46., paused=int(i%8 != 1), off=.4,
                 **(dict(gpu=55., free=4900, allocation=193., util=24.) if device else {}))
            for i in range(seconds+1)]


class EpochTests(unittest.TestCase):
    def test_sustained(self):
        r = epoch.sustained(series(1800), 0., 1800., work=True)
        self.assertTrue(r["qualified"])
        self.assertEqual(30, r["complete_minutes"])
        self.assertEqual(5, len(r["final_five"]))
        self.assertEqual(225., r["full"]["run_s"])
        self.assertFalse(epoch.sustained(series(1799), 0., 1799., work=True)["qualified"])
        self.assertFalse(epoch.sustained(series(1800), 0., 1800., work=False)["qualified"])

    def test_first_bad_minute_and_tail_veto(self):
        for index, key, value in ((17, "package", 85.), (1804, "worker", 69.)):
            rows = series(1807)
            rows[index][key] = value
            self.assertFalse(epoch.sustained(rows, 0., 1807., work=True)["qualified"])
        rows = series(1800)
        for r in rows[:60]:
            r["paused"] = 1
        self.assertEqual([1], epoch.sustained(rows, 0., 1800., work=True)["failed_minutes"])

    def test_weighted_time_and_split_intervals(self):
        rows = series(60)
        for r in rows[:3]:
            r["package"] = 75.
        # Nine extra hot readings within one second must not change the duty or p95.
        dense = [dict(rows[0], t=i/10, paused=0) for i in range(1, 10)]
        rows = rows[:1]+dense+rows[1:]
        times = [r["t"] for r in rows]
        v = epoch.weighted_window(rows, times, 0., 60.)
        self.assertEqual(53., v["p95_C"])
        self.assertEqual(8., v["run_s"])
        self.assertAlmostEqual(7.6, epoch.weighted_window(rows, times, .4, 59.2)["run_s"])
        rows[12]["package"] = 75.
        self.assertEqual(75., epoch.weighted_window(rows, times, 0., 60.)["p95_C"])

    def test_bad_coverage(self):
        for times in ([.1, .1, 1.], [.2, .1, 1.], [0., 1.001, 2.],
                      [1.1, 2.], [0., .999], [0., float("nan"), 2.]):
            with self.assertRaises(RuntimeError):
                epoch.coverage(times, 0., 2.)
        rows = series(1800)
        rows.pop(301)
        with self.assertRaises(RuntimeError):
            epoch.sustained(rows, 0., 1800., work=True)
        with self.assertRaises(RuntimeError):
            epoch.sustained(series(1800), -1., 1800., work=True)

    def test_device_requires_live_evidence(self):
        rows = series(1800, device=True)
        self.assertTrue(epoch.sustained(rows, 0., 1800., work=True, device=True)["qualified"])
        for key, value in (("gpu", 68.), ("free", 3071), ("allocation", 0), ("util", 0)):
            records = [dict(v, **{key:value}) if i <= 60 else v for i, v in enumerate(rows)]
            self.assertFalse(epoch.sustained(records, 0., 1800., work=True, device=True)["qualified"])
        with self.assertRaises(RuntimeError):
            epoch.sustained(series(1800), 0., 1800., work=True, device=True)

    def test_stale_boot_and_changed_counters(self):
        data = dict(start=100., end=700., screened=True, last_counters={"4":3}, cores={"0":4})
        with patch.object(epoch, "idle", return_value=data), patch.object(epoch, "boot", return_value="new"), \
             patch.object(epoch.time, "time", return_value=750.), \
             patch.object(epoch.time, "clock_gettime", return_value=680.) as uptime, \
             patch.object(epoch, "counters", return_value=(None, {"4":3})) as counts, \
             patch.object(epoch.heat_probe, "topology", return_value=({0:4}, None)), \
             patch.object(epoch.Path, "read_text", return_value="old"):
            self.assertTrue(epoch.admit_idle("x")["screened"])
            counts.return_value = None, {"4":4}
            with self.assertRaises(RuntimeError):
                epoch.admit_idle("x")
            counts.return_value = None, {"4":3}
            uptime.return_value = 350.
            with self.assertRaises(RuntimeError):
                epoch.admit_idle("x")

    def test_changed_old_files(self):
        before = {"starts":{"a":"old"}}
        self.assertEqual({"b"}, room_epoch.unchanged(before, {"starts":{"a":"old","b":"new"}}, "starts"))
        for after in ({"starts":{}}, {"starts":{"a":"different"}}):
            with self.assertRaises(RuntimeError):
                room_epoch.unchanged(before, after, "starts")

    def test_meter_stops_early_and_logs_peak(self):
        buf = io.StringIO()
        with patch.object(epoch.heat_probe, "topology", return_value=({28:44}, {44:None})):
            meter = epoch_native.Meter(buf, 28)
        load = type("Load", (), {"last":1., "previous":{28:(1, 2), 4:(0, 2)}})()
        for p, w in ((85., 48.), (52., 76.)):
            with self.assertRaises(RuntimeError):
                meter.observe(1., p, w, True, load)
        self.assertEqual(2, len(list(csv.DictReader(io.StringIO(buf.getvalue())))))
        self.assertEqual(7., meter.ratio)

    def test_stopped_trial_never_supplies_a_lease(self):
        from cx import epoch_read
        with patch.object(epoch.Path, "resolve", autospec=True, side_effect=lambda p:p), \
             patch.object(epoch.Path, "exists", return_value=True):
            with self.assertRaises(RuntimeError):
                epoch_read.admit("room-"+"a"*32)

    def test_interrupted_receipt_ignores_later_completion(self):
        from cx import epoch_receipt
        launch = "b"*32
        jobs = [str(i) for i in range(14)]
        jobs[11] = "D-7335852022955743-item"
        before = dict(pending=jobs, launches={}, starts={}, completed={})
        now = dict(launches={launch:"digest"}, starts={k+"-"+launch:"start" for k in jobs[:12]},
                   completed={k:"result" for k in jobs[:12]})
        request = dict(variant="D",case=dict(task="mug"))
        owners = {k:launch for k in jobs[:11]}
        owners[jobs[11]] = "later"
        def load(p):
            if p.parent.name == "launches":
                return dict(jobs=jobs,limit=14,workers=1,affinity=[28])
            if p.parent.name == "starts":
                return dict(utc="test",request=request)
            return dict(job=p.stem,request=request,execution=owners[p.stem],rows=[1],
                        human_interventions=0,cpu_s=1.)
        with patch.object(room_epoch,"load",side_effect=load), \
             patch.object(epoch_receipt,"read",return_value=b"start"):
            self.assertEqual(11, epoch_receipt.interrupted(before,now,launch)["completed"])
            owners[jobs[11]] = launch
            with self.assertRaises(RuntimeError):
                epoch_receipt.interrupted(before,now,launch)
