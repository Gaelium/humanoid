"""Guarded Warp kernels, loaded only by the CUDA subprocess in cxsense.depthbench."""
import os

if os.environ.get("CX_GPU_GUARDED") != "1":
    raise RuntimeError("The CUDA depth kernels require the project device supervisor")

import numpy as np
import warp as wp


@wp.kernel
def clean_pixels(image: wp.array(dtype=wp.uint16), width: int, height: int, output: wp.array(dtype=wp.uint16)):
    p = wp.tid()
    x = p % width
    y = p // width
    value = int(image[p])
    neighbours = int(0)
    if value > 0:
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                u = x+dx
                v = y+dy
                if (dx != 0 or dy != 0) and u >= 0 and u < width and v >= 0 and v < height:
                    if wp.abs(int(image[v*width+u])-value) <= 8:
                        neighbours += 1
    if neighbours >= 2:
        output[p] = image[p]
    else:
        output[p] = wp.uint16(0)


@wp.func
def variance(mm: int):
    z = wp.float64(mm)/wp.float64(1000)
    sigma = (wp.float64(6)/wp.float64(10))*(wp.float64(1)+z*z)
    return sigma*sigma + wp.float64(1)/wp.float64(12)


@wp.kernel
def compare_pixels(a: wp.array(dtype=wp.uint16), b: wp.array(dtype=wp.uint16),
                   rays: wp.array(dtype=wp.vec3d), eye: wp.vec3d,
                   state: wp.array(dtype=int), weighted: wp.array(dtype=wp.float64)):
    p = wp.tid()
    old = int(a[p])
    new = int(b[p])
    position = eye*wp.float64(1000)+rays[p]*wp.float64(old)
    state[p] = 0
    weighted[p] = wp.float64(0)
    if (old > 0 and old <= 3000 and position[0] > wp.float64(373) and position[0] < wp.float64(1830)
            and wp.abs(position[1]) < wp.float64(550) and position[2] > wp.float64(365)
            and position[2] < wp.float64(1623)):
        state[p] = 1
        if new > 0 and new <= 3000:
            state[p] = 2
            d = wp.float64(new-old)/wp.sqrt(variance(old)+variance(new))
            weighted[p] = wp.clamp(d, wp.float64(-4), wp.float64(4))


@wp.kernel
def horizontal(width: int, state: wp.array(dtype=int), weighted: wp.array(dtype=wp.float64),
               pairs: wp.array(dtype=int), gaps: wp.array(dtype=int), total: wp.array(dtype=wp.float64)):
    p = wp.tid()
    x = p % width
    count = int(0)
    missing = int(0)
    score = wp.float64(0)
    for dx in range(-3, 4):
        if x+dx >= 0 and x+dx < width:
            i = p+dx
            if state[i] == 1:
                missing += 1
            if dx >= -2 and dx <= 2 and state[i] == 2:
                score += weighted[i]
                count += 1
    pairs[p] = count
    gaps[p] = missing
    total[p] = score


@wp.kernel
def vertical(width: int, height: int, lanes: int, state: wp.array(dtype=int),
             pairs: wp.array(dtype=int), gaps: wp.array(dtype=int), total: wp.array(dtype=wp.float64),
             statistics: wp.array(dtype=int), peak: wp.array(dtype=wp.float64)):
    # Striding separates neighboring active threads by one pixel and reduces
    # contention. Only integer sums and maxima cross a thread boundary.
    lane = wp.tid()
    a = int(0)
    b = int(0)
    lost = int(0)
    biggest = int(0)
    best = wp.float64(0)
    for p in range(lane, width*height, lanes):
        if state[p] > 0:
            a += 1
        if state[p] == 2:
            b += 1
        y = p // width
        n = int(0)
        holes = int(0)
        score = wp.float64(0)
        for dy in range(-3, 4):
            if y+dy >= 0 and y+dy < height:
                i = p+dy*width
                holes += gaps[i]
                if dy >= -2 and dy <= 2:
                    n += pairs[i]
                    score += total[i]
        lost = wp.max(lost, holes)
        biggest = wp.max(biggest, n)
        if n >= 15:
            best = wp.max(best, wp.abs(score)/wp.sqrt(wp.float64(n)))
    wp.atomic_add(statistics, 0, a)
    wp.atomic_add(statistics, 1, b)
    wp.atomic_max(statistics, 2, lost)
    wp.atomic_max(statistics, 3, biggest)
    wp.atomic_max(peak, 0, best)


class Device:
    def __init__(self, camera):
        wp.init()
        dev = wp.get_device("cuda:0")
        if not dev.is_cuda:
            raise RuntimeError("Explicit CUDA execution required")
        wp.set_device(dev)
        self.device = dev
        self.info = dict(warp=wp.__version__, device=dev.name, arch=int(dev.arch))
        self.camera = camera
        self.n = n = camera.width*camera.height
        self.lanes = min(8192, n)
        self.eye = wp.vec3d(*camera.eye)
        self.rays = wp.array(np.ascontiguousarray(camera.rays, dtype=np.float64), dtype=wp.vec3d, device=dev)
        self.a, self.b, self.out = [wp.empty(n, dtype=wp.uint16, device=dev) for _ in range(3)]
        self.state, self.pairs, self.gaps = [wp.empty(n, dtype=int, device=dev) for _ in range(3)]
        self.signal, self.total = [wp.empty(n, dtype=wp.float64, device=dev) for _ in range(2)]
        self.statistics = wp.empty(4, dtype=int, device=dev)
        self.peak = wp.empty(1, dtype=wp.float64, device=dev)
        arrays = [v for v in vars(self).values() if isinstance(v, wp.array)]
        if len(arrays) != 11 or any(v.device != dev for v in arrays):
            raise RuntimeError("Expected eleven resident CUDA arrays")
        self.info["resident_bytes"] = sum(int(v.capacity) for v in arrays)

    def clean(self, image):
        if image.dtype != np.uint16 or image.shape != (self.camera.height, self.camera.width):
            raise ValueError("Expected a single calibrated frame")
        self.b.assign(image.ravel())
        wp.launch(clean_pixels, self.n, inputs=[self.b, self.camera.width, self.camera.height, self.out],
                  device=self.device)
        wp.synchronize_device(self.device)
        return self.out.numpy().reshape(image.shape)

    def compare(self, first, second):
        if first.camera != self.camera or second.camera != self.camera:
            raise ValueError("Camera calibration changed")
        self.a.assign(first.image.ravel())
        self.b.assign(second.image.ravel())
        self.statistics.zero_()
        self.peak.zero_()
        wp.launch(compare_pixels, self.n, inputs=[self.a, self.b, self.rays, self.eye, self.state,
                                                self.signal], device=self.device)
        wp.launch(horizontal, self.n, inputs=[self.camera.width, self.state, self.signal, self.pairs,
                                            self.gaps, self.total], device=self.device)
        wp.launch(vertical, self.lanes, inputs=[self.camera.width, self.camera.height, self.lanes,
                                               self.state, self.pairs, self.gaps, self.total,
                                               self.statistics, self.peak], device=self.device)
        wp.synchronize_device(self.device)
        counts = tuple(map(int, self.statistics.numpy()))
        high = float(self.peak.numpy()[0])
        return counts, high
