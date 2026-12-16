"""CUDA optical warning, loaded only by the supervised device worker."""
import os

if os.environ.get("CX_GPU_GUARDED") != "1":
    raise RuntimeError("Use cx.device")

import numpy as np
import warp as wp

from . import foreground

LIMIT = wp.constant(foreground.DELTA_MM)
COUNT = wp.constant(foreground.MINIMUM)
RADIUS = wp.constant(foreground.SELF_PX)
WIDTH = wp.constant(2*foreground.SELF_PX+1)
AREA = wp.constant((2*foreground.SELF_PX+1)**2)
GAP = wp.constant(foreground.SELF_MM)


@wp.func
def clear(old: wp.array(dtype=wp.uint16), x: int, y: int, width: int, height: int, estimate: wp.float64):
    count = int(0)
    for k in range(25):
        u = x+k%5-2
        v = y+k//5-2
        if u >= 0 and v >= 0 and u < width and v < height:
            d = int(old[v*width+u])
            if d > 0 and d <= 3000:
                if wp.float64(d) <= estimate+wp.float64(LIMIT):
                    return False
                count += 1
    return count >= COUNT


@wp.func
def explained(a: wp.array(dtype=wp.uint16), b: wp.array(dtype=wp.uint16),
              x: int, y: int, w: int, h: int, z: int):
    for k in range(AREA):
        u = x+k%WIDTH-RADIUS
        v = y+k//WIDTH-RADIUS
        if u >= 0 and v >= 0 and u < w and v < h:
            j = v*w+u
            s = int(a[j])
            t = int(b[j])
            if (s > 0 and wp.abs(s-z) <= GAP) or (t > 0 and wp.abs(t-z) <= GAP):
                return True
    return False


@wp.kernel
def eligible(old: wp.array(dtype=wp.uint16), now: wp.array(dtype=wp.uint16),
             prior: wp.array(dtype=wp.uint16), future: wp.array(dtype=wp.uint16),
             rays: wp.array(dtype=wp.vec3d), eye: wp.vec3d, axes: wp.mat33d, offset: wp.vec3d,
             w: int, h: int, f: wp.float64, votes: wp.array(dtype=int)):
    i = wp.tid()
    votes[i] = 0
    z = int(now[i])
    if z > 0 and z <= 3000:
        x = i%w
        y = i//w
        delta = rays[i]*wp.float64(z)
        p = eye+delta
        if (p[0] > wp.float64(373) and p[0] < wp.float64(1830) and wp.abs(p[1]) < wp.float64(550)
                and p[2] > wp.float64(365) and p[2] < wp.float64(1623)
                and clear(old, x, y, w, h, wp.float64(z))):
            earlier = axes@delta+offset
            depth = earlier[2]
            if depth > wp.float64(0) and depth <= wp.float64(3000):
                ix = int(wp.floor(wp.float64(w)*wp.float64(.5)+f*earlier[0]/depth))
                iy = int(wp.floor(wp.float64(h)*wp.float64(.5)+f*earlier[1]/depth))
                if ix >= 0 and ix < w and iy >= 0 and iy < h and clear(old, ix, iy, w, h, depth):
                    if not explained(prior, future, x, y, w, h, z):
                        votes[i] = 1


@wp.kernel
def reduce(votes: wp.array(dtype=int), width: int, height: int, lanes: int,
           totals: wp.array(dtype=int)):
    lane = wp.tid()
    total = int(0)
    big = int(0)
    for p in range(lane, width*height, lanes):
        total += votes[p]
        x = p%width
        y = p//width
        local = int(0)
        for k in range(25):
            u = x+k%5-2
            v = y+k//5-2
            if u >= 0 and u < width and v >= 0 and v < height:
                local += votes[v*width+u]
        big = wp.max(big, local)
    wp.atomic_add(totals, 0, total)
    wp.atomic_max(totals, 1, big)


class Foreground:
    def __init__(self, camera):
        wp.init()
        dev = wp.get_device("cuda:0")
        if not dev.is_cuda:
            raise RuntimeError("CUDA required")
        wp.set_device(dev)
        self.camera = camera
        self.dev = dev
        self.n = n = camera.width*camera.height
        self.lanes = min(8192, n)
        self.depths = [wp.empty(n, dtype=wp.uint16, device=dev) for _ in range(4)]
        self.votes = wp.empty(n, dtype=int, device=dev)
        self.totals = wp.empty(2, dtype=int, device=dev)
        self.rays = wp.array(np.ascontiguousarray(camera.rays), dtype=wp.vec3d, device=dev)
        self.eye = wp.vec3d(*(np.asarray(camera.eye)*1000.))
        self.f = wp.float64(camera.f)
        self.begin = wp.Event(enable_timing=True)
        self.finish = wp.Event(enable_timing=True)
        self.ms = 0.
        arrays = (*self.depths, self.votes, self.totals, self.rays)
        if any(a.device != dev for a in arrays):
            raise RuntimeError("Non-CUDA workspace")
        self.bytes = sum(int(a.capacity) for a in arrays)

    def vote(self, query):
        c = self.camera
        query.check(c)
        for dst, src in zip(self.depths, (query.earlier, query.latest, query.previous_self,
                                          query.predicted_self), strict=True):
            dst.assign(src.ravel())
        self.totals.zero_()
        args = [*self.depths, self.rays, self.eye, wp.mat33d(*query.axes.ravel()), wp.vec3d(*query.offset),
                c.width, c.height, self.f, self.votes]
        wp.record_event(self.begin)
        wp.launch(eligible, self.n, inputs=args, device=self.dev)
        wp.launch(reduce, self.lanes, inputs=[self.votes, c.width, c.height, self.lanes, self.totals], device=self.dev)
        wp.record_event(self.finish)
        wp.synchronize_device(self.dev)
        self.ms = float(wp.get_event_elapsed_time(self.begin, self.finish))
        if not np.isfinite(self.ms) or self.ms <= 0:
            raise RuntimeError("Unavailable CUDA event timing")
        return tuple(map(int, self.totals.numpy()))
