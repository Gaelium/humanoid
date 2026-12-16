"""Disjoint optical fixtures for the guarded front-surface kernels."""
import json
import os
import time

import numpy as np

from robot import home_view
from . import foreground


def synthetic(camera):
    h, w = camera.height, camera.width
    cy, cx = h//2, w//2
    patch = np.s_[cy-7:cy+8, cx-7:cx+8]
    levels = np.full((h, w), 1300, np.uint16)
    for name in ("ordinary", "intrusion", "at_limit", "behind", "self", "prior", "missing", "moving"):
        a = levels.copy()
        b = a.copy()
        prior, forecast = np.zeros_like(a), np.zeros_like(a)
        offset = np.zeros(3)
        if name != "ordinary":
            b[patch] = 800
        if name == "at_limit":
            b[patch] = 1300-foreground.DELTA_MM
        if name == "behind":
            forecast[patch] = 600
        if name == "self":
            forecast[patch] = 800+foreground.SELF_MM
        if name == "prior":
            prior[patch] = 800-foreground.SELF_MM
        if name == "missing":
            a[patch] = 0
        if name == "moving":
            offset = np.array([3., 4., 7.])
        yield name, foreground.Query(a, b, prior, forecast, camera.axes.copy(), offset, False)


def guarded(camera):
    if os.environ.get("CX_GPU_GUARDED") != "1":
        raise RuntimeError("Use cx.device")
    from .front_cuda import Foreground
    return Foreground(camera)


def check(engine, camera):
    answers = {}
    for name, q in synthetic(camera):
        result = engine.vote(q)
        host = foreground.reference(camera, q)
        expected = name in ("intrusion", "behind", "moving")
        if result != host or (foreground.classify(*result)["result"] == "changed") != expected:
            raise RuntimeError(f"Host/accelerated check failed {name} host={host} device={result}")
        answers[name] = list(result)
    return answers


def main():
    camera = home_view.calibration("right")
    t = time.perf_counter()
    engine = guarded(camera)
    checks = check(engine, camera)
    print(json.dumps(dict(checks=checks, resident=engine.bytes, elapsed_s=time.perf_counter()-t)))


if __name__ == "__main__":
    main()
