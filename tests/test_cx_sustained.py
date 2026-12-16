import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from cx.sustained import accounting, minutes, review_fixed, summarize, cpu_row, device_row, sha


def minute(ratio, **overrides):
    row = dict(samples=1174,median_C=56,p95_C=60,peak_C=84,worker_C=64,other=1.4,
               GPU_C=48,min_free=7240,possible_work_highs=0,suspended_highs=0)
    row.update(overrides)
    return f"Production minute {ratio} "+json.dumps(row)


BEGIN = "Pacing cloth 5 qualified"
RESTORE = "Restore 1:7 156.48 86.0 55.0"


class Production(TestCase):
    def read(self,*lines):
        count = sum(s.startswith("Production minute") for s in lines)
        return minutes("\n".join((BEGIN,)+lines),"cloth",5,min(188.,60*count+8.))

    def test_high_after_rest_is_retained_and_no_false_return(self):
        r = self.read(minute(5,peak_C=87,suspended_highs=2),minute(5))
        self.assertEqual(r["suspended_high_samples"],2)
        self.assertEqual(r["original_minutes"],2)
        self.assertIsNone(r["restore"])

    def test_warm_minute_switch_after_output(self):
        r = self.read(minute(5,p95_C=71),RESTORE,minute(7))
        self.assertEqual((r["original_minutes"],r["mixed_or_uncertain"],r["fallback_minutes"]),(1,0,1))

    def test_unassigned_high_mid_interval_and_in_partial_tail(self):
        r = self.read(minute(5),RESTORE,minute(7,peak_C=86,possible_work_highs=1),minute(7))
        self.assertEqual((r["original_minutes"],r["mixed_or_uncertain"],r["fallback_minutes"]),(1,1,1))
        self.assertEqual(r["possible_work_high_samples"],1)
        r = self.read(minute(5),RESTORE)
        self.assertIsNotNone(r["restore"])
        self.assertEqual(r["mixed_or_uncertain"],0)
        self.assertEqual(r["minutes"],1)

    def test_impossible_histories(self):
        with self.assertRaises(ValueError):
            minutes(BEGIN+"\n"+minute(5),"cloth",5,246.)
        for lines in [(minute(7),),(minute(5,worker_C=77),),(minute(5,min_free=1300),),
                      (minute(5,other=float("nan")),),(minute(5),RESTORE,minute(5)),
                      (minute(5),RESTORE,RESTORE),(minute(5),)*4,(minute(5),BEGIN)]:
            with self.subTest(lines=lines), self.assertRaises(ValueError):
                self.read(*lines)

    def test_rate_counts_stopped_attempts_in_denominator(self):
        a = dict(launch="a",elapsed_s=1500,rest_s=1200,saved=0)
        b = dict(launch="b",elapsed_s=300,rest_s=240,saved=1200)
        r = summarize("deep8",[a,b])
        self.assertEqual(r["suspended_pct"],80.)
        self.assertEqual(r["per_hour"],2400)
        with self.assertRaises(ValueError):
            summarize("deep8",[b,b])

    def test_retains_stopped_run_shorter_than_one_minute(self):
        r = minutes(BEGIN+"\n"+RESTORE,"cloth",5,31.)
        self.assertIsNone(r["max_p95_C"])
        self.assertIsNotNone(r["restore"])

    def test_light_recovery_is_not_a_qualified_minute(self):
        old = dict(worker_exit=-9,elapsed_s=77.)
        new = dict(worker_exit=0,elapsed_s=102.)
        stamp = dict(light=True,paced=True,elapsed_s=102.,exit=0)
        def read(prev=old,prefix="",**kwargs):
            txt = prefix+"Device measurements "+json.dumps(dict(stamp,**kwargs))
            return accounting(txt,"cloth",5,new,prev)
        self.assertEqual(accounting(BEGIN+"\n"+minute(5),"cloth",5,old,None)["kind"],"qualified")
        self.assertEqual(read(),dict(requested_rest=7,kind="recovery",intervals=None))
        self.assertEqual(read(None)["kind"],"fixed")
        for bad in [dict(light=False),dict(paced=False),dict(exit=-9),dict(elapsed_s=99.),
                    dict(prev=new),dict(prefix=BEGIN+"\n"+minute(5)+"\n"),
                    dict(prefix=RESTORE+"\n"),dict(prefix=minute(7)+"\n")]:
            with self.subTest(bad=bad),self.assertRaises(ValueError):
                read(**bad)
        with self.assertRaises(ValueError):
            accounting("","cpu",2,new,None)

    def test_recovery_needs_full_duration_and_includes_partial_tail(self):
        rows = [dict(s=(i+1)*.5,utc="example",state="rest" if i%8 else "run",
                     core_worker=56,cpu=57,temp=48,free=7110,foreign=0,locked=0)
                for i in range(2402)]
        self.assertTrue(review_fixed(rows,0)["eligible_for_review"])
        self.assertEqual(review_fixed(rows[:2399],0)["failed"],["duration"])
        rows[11]["cpu"] = 86
        self.assertEqual(review_fixed(rows,0)["failed"],["no_unassigned_high"])
        rows[11]["cpu"],rows[7]["cpu"] = 60,86
        self.assertTrue(review_fixed(rows,0)["eligible_for_review"])
        rows[-1].update(cpu=91,temp=74,core_worker=76,free=1900,state="abort")
        for r in rows[:12]:
            r["cpu"] = 71
        self.assertEqual(review_fixed(rows,-9)["failed"],
                         ["completed","no_unassigned_high","worker","sustained","package","device","memory"])

    def test_launch_identity_excludes_previous_actions(self):
        with TemporaryDirectory() as td, patch("cx.sustained.STORE",Path(td).resolve()):
            base = Path(td)
            for d in ("thermals","cxrooms02/launches","cxrooms02/completed"):
                (base/d).mkdir(parents=True)
            (base/"thermals/x.csv").write_text("utc,elapsed_s,state\n2026-12-16T00:00:01+00:00,0,rest\n")
            meta = dict(workers=1,affinity=[28],jobs=["A"],utc="2026-12-16T00:00:02+00:00")
            (base/"cxrooms02/launches/new.json").write_text(json.dumps(meta))
            for row,label in (("A","new"),("B","earlier")):
                result = dict(execution=label,job=row,finished="2026-12-16T00:00:04+00:00",cpu_s=1.1)
                (base/"cxrooms02/completed"/(row+".json")).write_text(json.dumps(result))
            text = "CPU [28], paced True, light True, log x.csv\nElapsed 10.00 s, suspended 7.00 s, peak CPU package 70.0 C"
            row = cpu_row(text)
            self.assertEqual((row["saved"],row["recorded_action_cpu_s"]),(1,1.1))

    def test_device_matches_guard_digest(self):
        with TemporaryDirectory() as td, patch("cx.sustained.STORE",Path(td).resolve()):
            root = Path(td)/"device"
            root.mkdir()
            (root/"z.csv").write_bytes(b"guard")
            r = dict(run="sample",elapsed_s=75.,rest_s=60.,cpu_peak_C=65.,new_saved_exchanges=200,
                     restored_exchanges=9682,worker_exit=0,gpu_peak_C=47,worker_peak_MiB=166,
                     min_free_MiB=7200,activity_peak_pct=52,telemetry_sha256=sha(b"guard"))
            text = "Preflight batch z.csv details\nPacing cloth 5 qualified"
            self.assertEqual(device_row(text,[r])["saved"],200)
            with self.assertRaises(ValueError):
                device_row(text,[r,r])
