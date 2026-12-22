"""Synthetic guard records only. These tests never touch a CUDA device or a study directory."""
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from cx import device_evidence as audit, epoch_probe, isolated_device as run


def probe():
    measurements = dict(paced=True, light=True, samples=3, rest_s=.5, peak_cpu_C=55.,
                        peak_gpu_C=46, peak_activity_pct=35, peak_worker_MiB=160,
                        min_free_MiB=7000, peak_W=11, max_interval_ms=500,
                        observed_worker_samples=3, elapsed_s=1.1, exit=0)
    guard = "probe-"+"a"*32+".csv"
    transcript = (f"Preflight probe {guard} NVIDIA GeForce RTX 4070 Laptop GPU driver\n"
                  "Accelerated environment 1.20.1 1.9.0 4.1.0 4.1.0\n"
                  "Verified 4194304 values on cuda:0 with NVML process allocation MiB 160.0\n"
                  "CUDA driver API 12060\nEGL NVIDIA GeForce RTX 4070 Laptop GPU/PCIe/SSE2\n"
                  "Device measurements "+json.dumps(measurements))
    data = ("utc,s,cpu,state,temp,free,worker,util,bandwidth,power,foreign,locked,"
            "core_guard,core_worker,throttle_guard,throttle_worker,hold\n")
    for at, elapsed, state in (("02.800", .01, "run"), ("03.300", .51, "rest"), ("03.800", 1.01, "run")):
        data += (f"2026-12-17T00:00:{at}+00:00,{elapsed},55,{state},46,7000,160,35,5,11,"
                 "0,0,41,52,0,0,0\n")
    return data.encode(), transcript


def samples(seconds):
    clocks, gpu = [], []
    for i in range(seconds+1):
        clocks.append(dict(t=i+10., utc=600.+i, package=50., guard=45., lane=46., worker=46.,
                           paused=i > 0 and i%8 != 1, off=.4))
        gpu.append(dict(utc=600.+i,s=i,state="run" if i%8 == 0 else "rest",cpu=50.,hold=0,
                        core_guard=45.,core_worker=46.,temp=55.,util=31,worker=180.,free=7000.))
    return clocks,gpu


class Probe(unittest.TestCase):
    def test_requires_computation_and_vendor_and_guard(self):
        data, transcript = probe()
        good = epoch_probe.measure(transcript, lambda _:data)
        self.assertEqual(good["values"],4194304)
        self.assertFalse(good["sustained_qualification"])
        for original, invalid in (("4194304","1024"), ("cuda:0","cpu"), ("EGL NVIDIA","EGL Mesa"),
                 ("12060","0"), ("MiB 160.0","MiB 0.0"), ("1.20.1","1.0"), ('"light": true','"light": false')):
            with self.assertRaises((RuntimeError,ValueError)):
                epoch_probe.measure(transcript.replace(original,invalid),lambda _:data)
        for altered in (data.replace(b"41,52",b"41,72"),data.replace(b",55,",b",86,"),
                        data.replace(b",35,",b",0,"),data.replace(b",46,7000",b",69,2500")):
            with self.assertRaises((RuntimeError,ValueError)):
                epoch_probe.measure(transcript,lambda _:altered)

    def test_initialize(self):
        nv = SimpleNamespace(nvmlDeviceGetCurrentClocksThrottleReasons=Mock(return_value=0),
                             nvmlClocksThrottleReasonHwThermalSlowdown=1)
        r = dict(temp=45,free=7000,foreign=0,locked=0)
        with patch.object(run.device,"read",return_value=r) as read:
            self.assertEqual(run.ready(nv,"0"),r)
            for k,v in (("free",5375),("temp",61),("foreign",1),("locked",1)):
                read.return_value = dict(r, **{k:v})
                with self.assertRaises(RuntimeError):
                    run.ready(nv,"0")
            read.return_value = r
            nv.nvmlDeviceGetCurrentClocksThrottleReasons.return_value = 1
            with self.assertRaises(RuntimeError):
                run.ready(nv,"0")


class Sustained(unittest.TestCase):
    def test_no_shifted_clocks_or_state_confusion(self):
        clock, device = samples(5)
        self.assertEqual(len(audit.sync(clock, device)),6)
        for k,v in (("utc",610.),("s",7.),("core_guard",46.),("temp",77.),("state","abort"),
                    ("state","run"),("hold",1)):
            damaged = list(device)
            damaged[1] = dict(damaged[1], **{k:v})
            with self.assertRaises(RuntimeError):
                audit.sync(clock, damaged)
        with self.assertRaises(RuntimeError):
            audit.sync(clock[1:],device)

    def test_real_load_duration_and_feeder_cost(self):
        rows = audit.sync(*samples(1900))
        def read(start=670.,cost=210.):
            return audit.measured(rows,start,2490.,cost,1901.,exchanges=5400)
        self.assertTrue(read()["qualified"])
        self.assertFalse(read(start=700.)["qualified"])
        self.assertFalse(read(cost=242.)["qualified"])
        rows[1]["gpu"] = 68.
        self.assertFalse(read()["qualified"])
        rows[1]["gpu"] = 59.
        for r in rows[60:160]:
            r["util"] = 0
        self.assertFalse(read()["qualified"])

    def test_new_meter_inherits_extra_stops(self):
        lane = dict(core_worker=57.,core_guard=49.)
        clock = SimpleNamespace(r=lane,observe=Mock(),load=SimpleNamespace(paused=True))
        nv = SimpleNamespace(nvmlClocksThrottleReasonHwThermalSlowdown=8,
                             nvmlDeviceGetCurrentClocksThrottleReasons=Mock(return_value=0))
        meter = run.Meter(nv, "0", clock)
        gpu = dict(temp=48.,free=7000.)
        def go(p=50.,w=57.,g=gpu):
            meter.observe(3.,p,w,True,clock.load,g)
        self.assertEqual(meter.ratio,7)
        go()
        clock.observe.assert_called_once_with(3.,50.,57.,True,clock.load)
        for kwargs in (dict(w=76),dict(p=85),dict(g=dict(gpu,temp=74)),dict(g=dict(gpu,free=2303))):
            with self.assertRaises(RuntimeError):
                go(**kwargs)
        nv.nvmlDeviceGetCurrentClocksThrottleReasons.return_value = 8
        with self.assertRaises(RuntimeError):
            go()
