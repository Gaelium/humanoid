"""Select a synchronization policy on a fresh worker's private CUDA context.

No device resets, clocks, driver or persistent configuration changes.
Imported only before Warp initializes, inside cx.device supervision.
"""
from ctypes import CDLL, byref, c_int, c_uint, POINTER
import os
from pathlib import Path
import sys

SCHED_MASK = 7
SCHED_BLOCKING_SYNC = 4


def target(flags, active, mode):
    if mode not in {"auto", "block"} or active or flags & SCHED_MASK:
        raise RuntimeError("Require a new, unconfigured CUDA primary context")
    return flags | (SCHED_BLOCKING_SYNC if mode == "block" else 0)


def require_context(expected, flags, active):
    if active != 1 or (flags & SCHED_MASK) != (expected & SCHED_MASK):
        raise RuntimeError("CUDA wait policy was not retained")


def configure(mode):
    root = Path(__file__).resolve().parents[1]
    if (os.environ.get("CX_GPU_GUARDED") != "1" or os.environ.get("CUDA_VISIBLE_DEVICES") != "0"
            or len(os.sched_getaffinity(0)) != 1 or Path(sys.prefix) != root/".local/gpu"):
        raise RuntimeError("Use the supervised GPU worker")
    driver = CDLL("libcuda.so.1")

    def call(name, types, *args):
        f = getattr(driver, name)
        f.restype, f.argtypes = c_int, types
        status = f(*args)
        if status:
            raise RuntimeError(f"CUDA {name} returned {status}")

    call("cuInit", [c_uint], 0)
    dev, flags, active = c_int(), c_uint(), c_int()
    call("cuDeviceGet", [POINTER(c_int), c_int], byref(dev), 0)

    def query():
        call("cuDevicePrimaryCtxGetState", [c_int, POINTER(c_uint), POINTER(c_int)],
             dev, byref(flags), byref(active))
        return flags.value, active.value

    initial, used = query()
    expected = target(initial, used, mode)
    if expected != initial:
        call("cuDevicePrimaryCtxSetFlags_v2", [c_int, c_uint], dev, expected)
    import warp as wp
    wp.init()
    gpu = wp.get_device("cuda:0")
    if not gpu.is_primary or not gpu.is_cuda or not gpu.context:
        raise RuntimeError("Warp did not create a primary CUDA context")
    actual, used = query()
    require_context(expected, actual, used)
    record = dict(policy=mode, initial=initial, active=used, actual=actual,
                  device=gpu.name, warp=wp.__version__)
    print("Verified worker wait policy", record, flush=True)
    return record
