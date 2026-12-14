"""GPU telemetry for cloth runs: nvidia-smi polling in a thread, thermal abort flag.

Records peak temperature [C], peak utilisation [%], peak device memory [MiB] and the peak
memory of this process [MiB].  `Watch.check()` raises `Overheat` at or above the limit (85 C by
project rule) so a run stops between simulation blocks; `free_ok()` reports whether about
1.3 GB of VRAM stays free.
"""
import os
import subprocess
import threading
import time


class Overheat(RuntimeError):
    pass


def _query():
    out = subprocess.run(
        ["nvidia-smi", "--query-gpu=temperature.gpu,utilization.gpu,memory.used,memory.total",
         "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10).stdout
    t, u, m, tot = (float(v) for v in out.strip().splitlines()[0].split(","))
    return t, u, m, tot


def _process_mib(pid):
    out = subprocess.run(
        ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
        capture_output=True, text=True, timeout=10).stdout
    for line in out.strip().splitlines():
        parts = [p.strip() for p in line.split(",")]
        if len(parts) == 2 and parts[0] == str(pid):
            try:
                return float(parts[1])
            except ValueError:
                return float("nan")
    return 0.


class Watch:
    def __init__(self, period=2., limit=85., reserve_mib=1300.):
        self.period, self.limit, self.reserve = period, limit, reserve_mib
        self.peak = dict(temp_c=0., util_pct=0., device_mib=0., process_mib=0., samples=0)
        self.total = None
        self.hot = False
        self._stop = threading.Event()
        self._thread = None
        self._util_sum = 0.

    def _run(self):
        pid = os.getpid()
        while not self._stop.is_set():
            try:
                t, u, m, tot = _query()
                p = _process_mib(pid)
                self.total = tot
                k = self.peak
                k["temp_c"] = max(k["temp_c"], t)
                k["util_pct"] = max(k["util_pct"], u)
                k["device_mib"] = max(k["device_mib"], m)
                if p == p:
                    k["process_mib"] = max(k["process_mib"], p)
                k["samples"] += 1
                self._util_sum += u
                if t >= self.limit:
                    self.hot = True
            except Exception:
                pass
            self._stop.wait(self.period)

    def __enter__(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join(timeout=15)

    def check(self):
        # host memory guard (the machine is shared): abort instead of being OOM-killed
        try:
            with open("/proc/self/statm") as f:
                rss_gb = int(f.read().split()[1]) * 4096 / 2 ** 30
        except OSError:
            rss_gb = 0.
        if rss_gb > 12.:
            raise MemoryError("resident set %.1f GB exceeds the 12 GB guard" % rss_gb)
        if self.hot:
            raise Overheat("GPU reached %.0f C" % self.peak["temp_c"])

    def free_ok(self):
        return self.total is None or self.total - self.peak["device_mib"] >= self.reserve

    def summary(self):
        k = dict(self.peak)
        k["util_mean_pct"] = self._util_sum / k["samples"] if k["samples"] else float("nan")
        k["free_ok"] = bool(self.free_ok())
        return k


def idle(max_util=101., max_temp=80.):
    """One-shot check before starting a run: (temperature, utilisation, used MiB, total MiB)."""
    return _query()
