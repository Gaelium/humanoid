import unittest

from cx import garment_epoch, garment_stop
from tests.test_cx_garment_epoch import fixture


class GarmentCutoff(unittest.TestCase):
    def test_only_clear_package_cutoff(self):
        metrics = dict(paced=True, light=True, samples=3, rest_s=.5, peak_cpu_C=87.,
                       peak_gpu_C=46, peak_activity_pct=35, peak_worker_MiB=160,
                       min_free_MiB=7000, peak_W=11, max_interval_ms=500,
                       observed_worker_samples=3, elapsed_s=1.1, exit=-9)
        raw = ("utc,s,cpu,state,temp,free,worker,util,bandwidth,power,foreign,locked,"
               "core_guard,core_worker,throttle_guard,throttle_worker,hold\n")
        for at,t,cpu,state in (("02.800",.01,55,"run"),("03.300",.51,55,"rest"),("03.800",1.01,87,"abort")):
            raw += (f"2026-12-17T00:00:{at}+00:00,{t},{cpu},{state},46,7000,160,35,5,11,"
                    "0,0,41,52,0,0,0\n")
        rows = garment_stop.abort_rows(raw.encode(),metrics)
        self.assertEqual([r["state"] for r in rows],["run","rest","abort"])
        self.assertEqual(rows[-1]["cpu"],87.)
        for temp in (84,94):
            with self.assertRaises(RuntimeError):
                garment_stop.abort_rows(raw.replace("87,abort",f"{temp},abort").encode(),
                                        dict(metrics,peak_cpu_C=temp))
        for before,after in (("41,52","76,52"),("41,52","41,76"),("03.800","04.500"),
                             ("52,0,0,0","52,0,1,0"),("52,0,0,0","52,0,0,1")):
            with self.assertRaises(RuntimeError):
                left,_,right = raw.rpartition(before)
                garment_stop.abort_rows((left+after+right).encode(),metrics)

    def test_no_skipping_or_dropping_verified_blocks(self):
        h,rows = fixture()
        rows[0]["schedule"]["saved"] = 282
        for count in (82,482):
            with self.assertRaises(RuntimeError):
                garment_epoch.merge([rows[0],dict(rows[1],restored=count)],h,"short0","grip")
        rows[1]["restored"] = 282
        self.assertEqual(garment_epoch.merge(rows,h,"short0","grip"),rows)
