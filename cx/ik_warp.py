"""Warp implementation of the frozen Fable analytic IK, 9824e71.

The input panel contains straight approach poses on the original fixed
heading x-only chassis. Each row is evaluated on both arms and branches.
Double precision is deliberate around joint limits and modulo boundaries.
"""
import os
if os.environ.get("CX_GPU_GUARDED") != "1":
    raise RuntimeError("Require cx.device")

import numpy as np
import warp as wp


@wp.func
def wrap(angle: wp.float64, pi: wp.float64):
    # NumPy uses floor-based remainder. Device fmod differs for negatives.
    period = wp.float64(2)*pi
    shift = angle + pi
    return (shift - wp.floor(shift/period)*period) - pi


@wp.kernel
def evaluate(stations: wp.array2d(dtype=wp.float64), arms: wp.array2d(dtype=wp.float64),
             segment: wp.array(dtype=wp.int32), pi: wp.float64,
             dense: int, joints: wp.array3d(dtype=wp.float64),
             margin: wp.array2d(dtype=wp.float64), minimum: wp.array2d(dtype=wp.float64)):
    group, j = wp.tid()
    arm = group // 2
    branch = wp.float64(1-2*(group % 2))
    side = arms[arm, 0]
    diameter = wp.float64(2) * arms[arm, 1]
    offset = arms[arm, 4]
    yaw = stations[j, 3]
    pitch = stations[j, 4]
    reach = offset * wp.cos(pitch)
    x = (stations[j, 0] - stations[j, 6]) - arms[arm, 3] - reach*wp.cos(yaw)
    y = stations[j, 1] - side*arms[arm, 2] - reach*wp.sin(yaw)
    r = wp.sqrt(x*x + y*y)
    alpha = wp.acos(wp.min(r/diameter, wp.float64(1))) * side * branch
    upper = wp.atan2(y, x) + alpha
    elbow = wp.float64(-2) * alpha
    wrist = wrap(yaw - upper - elbow, pi)
    height = stations[j, 2] + offset * wp.sin(pitch)
    q = wp.vector(height, wrap(upper, pi), elbow, wrist, pitch,
                  wrap(stations[j, 5], pi), length=6, dtype=wp.float64)
    score = wp.min(diameter-r, r)
    for i in range(6):
        bound = wp.min(q[i] - arms[arm, i+5], arms[arm, i+11] - q[i])
        score = wp.min(score, bound)
        if dense == 1:
            joints[group, j, i] = q[i]
    if dense == 1:
        margin[group, j] = score
    wp.atomic_min(minimum, group, segment[j], score)


class Screen:
    def __init__(self, arrays):
        wp.init()
        self.dev = wp.get_device("cuda:0")
        if not self.dev.is_cuda:
            raise RuntimeError("CUDA required")
        wp.set_device(self.dev)
        self.n, self.k = len(arrays["stations"]), len(arrays["counts"])
        self.joints = wp.empty((4, self.n, 6), dtype=wp.float64, device=self.dev)
        self.margins = wp.empty((4, self.n), dtype=wp.float64, device=self.dev)
        self.minimum = wp.empty((4, self.k), dtype=wp.float64, device=self.dev)
        self.arms = wp.empty((2,17), dtype=wp.float64, device=self.dev)
        self.segment = wp.empty(self.n, dtype=wp.int32, device=self.dev)
        self.stations = wp.empty((self.n, 7), dtype=wp.float64, device=self.dev)
        self.start, self.stop = [wp.Event(enable_timing=True) for _ in range(2)]
        self.info = dict(device=self.dev.name, warp=wp.__version__, arch=int(self.dev.arch))

    def run(self, arrays, dense):
        if arrays["stations"].shape != (self.n, 7) or arrays["counts"].shape != (self.k,):
            raise ValueError("Unregistered number of candidates")
        self.stations.assign(arrays["stations"])
        self.arms.assign(arrays["geometry"])
        self.segment.assign(np.repeat(np.arange(self.k, dtype=np.int32), arrays["counts"]))
        self.minimum.fill_(np.inf)
        wp.record_event(self.start)
        wp.launch(evaluate, (4,self.n), inputs=[self.stations, self.arms, self.segment, np.pi,
                  int(dense), self.joints, self.margins, self.minimum], device=self.dev)
        wp.record_event(self.stop)
        wp.synchronize_device(self.dev)
        result = dict(minimum=self.minimum.numpy())
        if dense:
            result.update(joints=self.joints.numpy(), margin=self.margins.numpy())
        return result, wp.get_event_elapsed_time(self.start, self.stop)
