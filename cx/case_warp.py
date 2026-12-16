"""Upright OBB separating planes on a fixed matrix of robot and mounting poses."""
import os

if os.environ.get("CX_GPU_GUARDED") != "1":
    raise RuntimeError("Require cx.device")

import warp as wp


@wp.kernel
def planes(rows: wp.array2d(dtype=wp.float64), delta: wp.array2d(dtype=wp.float64),
           a: wp.float64, b: wp.float64, h: wp.float64, result: wp.array2d(dtype=wp.float64)):
    k, i = wp.tid()
    c, s = rows[i,3], rows[i,4]
    u, v = wp.abs(c), wp.abs(s)
    x = rows[i,0] + delta[k,0]*c
    y = rows[i,1] + delta[k,0]*s
    z = rows[i,2] + delta[k,1]
    dx, dy, dz = rows[i,5], rows[i,6], rows[i,7]
    wx = wp.abs(x) - dx - u*a - v*b
    wy = wp.abs(y) - dy - v*a - u*b
    ax = wp.abs(c*x + s*y) - a - u*dx - v*dy
    ay = wp.abs(c*y - s*x) - b - v*dx - u*dy
    result[k,i] = wp.max(wp.abs(z)-dz-h, wp.max(wp.max(wx,wy),wp.max(ax,ay)))


class Batch:
    def __init__(self, rows, delta, half):
        wp.init()
        self.device = wp.get_device("cuda:0")
        if not self.device.is_cuda:
            raise RuntimeError("No CUDA")
        wp.set_device(self.device)
        self.inputs = wp.empty(rows.shape, dtype=wp.float64, device=self.device)
        self.delta = wp.empty(delta.shape, dtype=wp.float64, device=self.device)
        self.half = half
        self.outputs = wp.empty((len(delta),len(rows)),dtype=wp.float64,device=self.device)
        self.begin, self.end = [wp.Event(enable_timing=True) for _ in range(2)]
        self.info = dict(device=self.device.name, arch=int(self.device.arch), warp=wp.__version__)

    def run(self, data, delta):
        self.inputs.assign(data)
        self.delta.assign(delta)
        wp.record_event(self.begin)
        wp.launch(planes, self.outputs.shape, inputs=[self.inputs,self.delta,*self.half,self.outputs],
                  device=self.device)
        wp.record_event(self.end)
        wp.synchronize_device(self.device)
        return self.outputs.numpy(), wp.get_event_elapsed_time(self.begin,self.end)
