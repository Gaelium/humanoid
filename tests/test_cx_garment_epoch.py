from copy import deepcopy
import json
import unittest

from cx import garment_epoch as reader


def header(run, at):
    return (dict(run=run, utc="2026-12-17T00:00:0"+at+"+00:00", resume=True, through="grip",
                 max_blocks=None), "start-"+run)


def fixture():
    h = [header("first", "1"), header("second", "3")]
    cases = [dict(run=r["run"], start_sha256=s, utc=r["utc"], cell="short0", stage="grip",
                  guard_sha256="guard-"+s, device={"exit":-9 if not i else 0},
                  restored=82 if i else 0, schedule=dict(begin_utc=r["utc"],
                  end_utc=r["utc"].replace("+00:00", ".900+00:00")))
             for i, (r, s) in enumerate(h)]
    return h, cases


class MixedAttempts(unittest.TestCase):
    def test_unique_chronological_linkage(self):
        h, rows = fixture()
        self.assertEqual(reader.merge(rows[::-1], h, "short0", "grip"), rows)
        for bad in (rows[:1], rows*2, rows[:1]*2):
            with self.assertRaises(RuntimeError):
                reader.merge(bad, h, "short0", "grip")
        for key, value in (("restored", 83), ("guard_sha256", rows[0]["guard_sha256"]),
                           ("schedule", rows[0]["schedule"]), ("start_sha256", "new")):
            with self.assertRaises(RuntimeError):
                reader.merge([rows[0], dict(rows[1], **{key:value})], h, "short0", "grip")
        with self.assertRaises(RuntimeError):
            reader.merge([dict(rows[0], device={"exit":0}), rows[1]], h, "short0", "grip")

    def test_isolated_clock_has_no_native_duty(self):
        h, _ = fixture()
        job = "cloth-garment-short0-grip-resume"
        guard = job+"-"+"a"*32+".csv"
        metrics = dict(paced=True, light=True, samples=3, rest_s=.5, peak_cpu_C=55.,
                       peak_gpu_C=46, peak_activity_pct=35, peak_worker_MiB=160,
                       min_free_MiB=7000, peak_W=11, max_interval_ms=500,
                       observed_worker_samples=3, elapsed_s=1.1, exit=0)
        text = (f"Preflight {job} {guard} NVIDIA\nVerified worker wait policy {{'policy': 'block'}}\n"
                "short0 replay 82 active ticks, stop before 47201\nDevice measurements "+json.dumps(metrics))
        data = ("utc,s,cpu,state,temp,free,worker,util,bandwidth,power,foreign,locked,"
                "core_guard,core_worker,throttle_guard,throttle_worker,hold\n")
        for at, elapsed, state in (("02.800", .01, "run"), ("03.300", .51, "rest"), ("03.800", 1.01, "run")):
            data += (f"2026-12-17T00:00:{at}+00:00,{elapsed},55,{state},46,7000,160,35,5,11,"
                     "0,0,41,52,0,0,0\n")
        def read(name):
            self.assertEqual(guard, name)
            return data.encode()
        result = reader.isolated("short0", "grip", text, h, read)
        self.assertIsNone(result["schedule"]["native"])
        self.assertFalse(result["schedule"]["qualified"])
        self.assertEqual(result["restored"], 82)
        self.assertEqual(result["run"], "second")
        for changed in (text.replace("'block'", "'auto'"), text.replace("47201", "71720"),
                        text.replace("short0", "long0"), text.replace('"light": true', '"light": false')):
            with self.assertRaises((RuntimeError, ValueError)):
                reader.isolated("short0", "grip", changed, h, read)
        invalid = deepcopy(h)
        invalid[1][0]["resume"] = False
        with self.assertRaises(RuntimeError):
            reader.isolated("short0", "grip", text, invalid, read)
