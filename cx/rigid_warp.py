"""Batched device prediction with the full plate mesh and original implicit-fast solver."""
from time import perf_counter, process_time

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import warp as wp

from robot.telemetry import Meter
from .rigid import N, STEPS


@wp.kernel
def audit(q: wp.array2d(dtype=wp.float32), v: wp.array2d(dtype=wp.float32),
          rows: wp.array(dtype=wp.int32), contacts: wp.array(dtype=wp.int32),
          overflow: wp.array(dtype=wp.int32), summary: wp.array(dtype=wp.int32)):
    i, j = wp.tid()
    if j < q.shape[1] and not wp.isfinite(q[i, j]):
        wp.atomic_max(summary, 0, 1)
    if j < v.shape[1] and not wp.isfinite(v[i, j]):
        wp.atomic_max(summary, 0, 1)
    if j == 0:
        wp.atomic_max(summary, 1, rows[i])
        wp.atomic_max(summary, 2, contacts[0])
        if overflow[i] != 0:
            wp.atomic_max(summary, 3, 1)


def parallel(m, streams):
    meter = Meter(2048)
    dev = meter.dev
    model = mw.put_model(m)
    model.opt.deterministic = int(mw.DeterminismType.CONTACTS | mw.DeterminismType.CONSTRAINT)
    state = mw.put_data(m, mj.MjData(m), nworld=N, nconmax=192, njmax=512)
    high = wp.zeros(4, dtype=wp.int32, device=dev)
    if any(getattr(state, k).device != dev for k in streams):
        raise RuntimeError("No device allocation")
    start, end = wp.Event(enable_timing=True), wp.Event(enable_timing=True)

    def upload():
        mw.reset_data(model, state)
        high.zero_()
        for k, x in streams.items():
            getattr(state, k).assign(x.astype(np.float32))

    def one():
        mw.step(model, state)
        wp.launch(audit, (N, max(m.nq, m.nv)),
                  inputs=[state.qpos, state.qvel, state.nefc, state.nacon, state.overflow, high],
                  device=dev)

    upload()
    one()
    wp.synchronize_device(dev)
    meter.check()
    with wp.ScopedCapture() as captured:
        one()

    def solve():
        meter.check()
        t, cpu = perf_counter(), process_time()
        upload()
        wp.record_event(start)
        for _ in range(STEPS):
            wp.capture_launch(captured.graph)
        wp.record_event(end)
        wp.synchronize_device(dev)
        q, v = state.qpos.numpy(), state.qvel.numpy()
        clock, signal = state.time.numpy(), high.numpy()
        elapsed = perf_counter()-t
        cost = process_time()-cpu
        ms = wp.get_event_elapsed_time(start, end)
        if (signal[0] or signal[3] or not np.allclose(clock, .005, atol=1.e-8, rtol=0)
                or not ms > 0 or not signal[2]):
            raise RuntimeError(f"Solver or contact audit failed {signal} {clock.min()} {ms}")
        return q, v, dict(cpu_s=cost, elapsed_s=elapsed, integrate_s=ms*.001,
                          max_nefc=int(signal[1]), max_contacts=int(signal[2]))
    return solve
