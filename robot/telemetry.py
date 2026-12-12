"""Opt-in local CUDA measurement. Import the driver only for device workloads."""
from contextlib import contextmanager
import os
import statistics
import threading
import time

MIB = 2**20


def limits(celsius, free_mib, extra_mib=0, *, software=False, hardware=False):
    """The laptop stays on its own firmware profile. Never change power or clocks."""
    if celsius >= 85:
        return "temperature"
    if free_mib < 1280+extra_mib:
        return "memory"
    if hardware or celsius>=82 or (software and celsius>=70):
        return "cool"
    return "pace" if software else "ready"


def boundary_status(recent,extra_mib=0):
    """Latch transient constraints observed between graph boundaries."""
    priority=("ready","pace","cool","memory","temperature")
    return max((limits(s["temp"],s["free"],extra_mib,hardware=s["hardware"],software=s["software"])
                for s in recent),key=priority.index)


def summary(samples):
    def values(k):
        return [s[k] for s in samples]
    if not samples:
        raise ValueError("No device telemetry")
    return dict(samples=len(samples),
                peak_process_mib=max(values("process")), min_free_mib=min(values("free")),
                peak_used_mib=max(values("used")), peak_temperature_c=max(values("temp")),
                mean_gpu_pct=statistics.fmean(values("util")), peak_gpu_pct=max(values("util")),
                mean_memory_pct=statistics.fmean(values("memory")), peak_power_w=max(values("watts")),
                mean_clock_mhz=statistics.fmean(values("clock")), thermal_samples=sum(values("throttled")))


class Meter:
    """Same GPU by UUID. Sample device counters and this process's allocation at 10 Hz."""
    def __init__(self, extra_mib):
        import warp as wp
        import pynvml as nv
        wp.init()
        self.wp = wp
        self.nv = nv
        self.dev = wp.get_device("cuda:0")
        if not self.dev.is_cuda:
            raise RuntimeError("CUDA device required")
        wp.set_device(self.dev)
        nv.nvmlInit()
        self.h = nv.nvmlDeviceGetHandleByUUID(self.dev.uuid)
        self.pid = os.getpid()
        self.samples = []
        self.checked = 0
        self.error = None
        self.timeouts = 0
        self.paced = 0
        self.last = None
        self.wait_s = 0.
        self.start = self.read()
        self.check(extra_mib)

    def read(self):
        n,h = self.nv,self.h
        rates = n.nvmlDeviceGetUtilizationRates(h)
        mem = n.nvmlDeviceGetMemoryInfo(h)
        mask = n.nvmlDeviceGetCurrentClocksThrottleReasons(h)
        thermal = n.nvmlClocksThrottleReasonSwThermalSlowdown | n.nvmlClocksThrottleReasonHwThermalSlowdown
        own = next((p.usedGpuMemory for p in n.nvmlDeviceGetComputeRunningProcesses(h)
                    if p.pid == self.pid), 0)
        return dict(process=own/MIB, free=mem.free/MIB, used=mem.used/MIB,
                    temp=n.nvmlDeviceGetTemperature(h,n.NVML_TEMPERATURE_GPU),
                    util=rates.gpu, memory=rates.memory, watts=n.nvmlDeviceGetPowerUsage(h)/1000,
                    clock=n.nvmlDeviceGetClockInfo(h,n.NVML_CLOCK_SM), throttled=int(bool(mask & thermal)),
                    software=bool(mask & n.nvmlClocksThrottleReasonSwThermalSlowdown),
                    hardware=bool(mask & n.nvmlClocksThrottleReasonHwThermalSlowdown),
                    power_cap=bool(mask & n.nvmlClocksThrottleReasonSwPowerCap))

    def check(self, extra_mib=0):
        # Safe boundaries between bounded groups of graph launches.
        start = time.monotonic()
        cooling = False
        while True:
            sample = self.read()
            if self.error is not None:
                raise self.error
            stop=len(self.samples)
            status=boundary_status([*self.samples[self.checked:stop],sample],extra_mib)
            self.checked=stop
            if status in ("memory","temperature"):
                raise RuntimeError("GPU "+status+" guard")
            if status!="cool" and (not cooling or sample["temp"]<=77):
                # Firmware clock governance may be active at a cool die temperature.
                # Shed 20% of the submission duty in that case. Never set clocks.
                if status=="pace" and self.last is not None and not cooling:
                    time.sleep(.25*(start-self.last))
                    self.paced+=1
                if self.last is not None and (status=="pace" or cooling):
                    self.wait_s += time.monotonic()-start
                if self.last is not None:
                    self.last = time.monotonic()
                return
            if time.monotonic()>start+90:
                raise RuntimeError("GPU did not cool")
            self.timeouts += 1
            cooling = True
            time.sleep(.5)

    def _poll(self):
        try:
            while not self.stop.wait(.1):
                self.samples.append(self.read())
        except Exception as err:
            self.error = err

    @contextmanager
    def measure(self, record):
        wp = self.wp
        self.check()
        self.stop = threading.Event()
        self.error = None
        thread = threading.Thread(target=self._poll,daemon=True)
        wp.synchronize_device(self.dev)
        begin,end = wp.Event(enable_timing=True),wp.Event(enable_timing=True)
        self.samples = [self.read()]
        self.checked=0
        thread.start()
        try:
            start = time.perf_counter()
            self.last = time.monotonic()
            self.wait_s = 0.
            self.paced = 0
            wp.record_event(begin)
            yield
            wp.record_event(end)
            wp.synchronize_device(self.dev)
            elapsed = time.perf_counter()-start
        finally:
            self.last = None
            self.stop.set()
            thread.join()
        if self.error is not None:
            raise self.error
        self.samples.append(self.read())
        ms = wp.get_event_elapsed_time(begin,end)
        result = summary(self.samples)
        if ms<=0 or result["peak_process_mib"]<=0:
            raise RuntimeError("No CUDA activity in this process")
        if result["peak_temperature_c"]>=85 or result["min_free_mib"]<1280:
            raise RuntimeError("GPU crossed operating limits")
        record.update(result, device=self.dev.name, sm=self.dev.arch,
                      driver=self.nv.nvmlSystemGetDriverVersion(),
                      vram_mib=self.nv.nvmlDeviceGetMemoryInfo(self.h).total/MIB,
                      initial_free_mib=self.start["free"], initial_temperature_c=self.start["temp"],
                      hardware_thermal_samples=sum(s["hardware"] for s in self.samples),
                      software_thermal_samples=sum(s["software"] for s in self.samples),
                      power_cap_samples=sum(s["power_cap"] for s in self.samples),
                      paced_groups=self.paced, guard_wait_s=self.wait_s,
                      wall_s=elapsed, cuda_interval_ms=ms,cooldown_checks=self.timeouts)

    def close(self):
        self.nv.nvmlShutdown()
