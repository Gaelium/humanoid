"""Delayed right-camera exposure and refusal composition. Only frames reach the detector."""
from unittest.mock import patch

import numpy as np

from robot import depth, home_view

from . import optics, reverse, still
from .still_study import CLEAR, MOTION, NEW, UNKNOWN

OLDER = "R4"
LAG = .1
ROLLING = {"moving": (.20,10.,0.), **reverse.VARIANTS, **NEW}


def earlier(m, v, seed, profile):
    """Right exposure three frame intervals before the latest one."""
    if profile in ROLLING:
        cam = home_view.calibration("right")
        sensor = depth.Synthetic(cam, seed)
        sensor.rng = np.random.default_rng([seed,12361,3])
        z = reverse.raster(m,v,sensor,-LAG,*ROLLING[profile])
        good = (z > .28) & (z < 3.) & (sensor.rng.random(len(z)) > sensor.drop)
        ranges = z[good]
        ranges += sensor.rng.normal(size=len(ranges))*sensor.noise*(.5+.5*ranges*ranges)
        image = np.zeros((cam.height,cam.width),np.uint16)
        image.ravel()[good] = np.rint(ranges*1000)
        return optics.Frame(cam,image)
    if profile not in optics.PROFILES:
        raise ValueError("Unknown static profile")
    # Reuse the unchanged optical fault procedure. Only its two time-varying
    # right exposure streams receive the additional chronological index.
    original = np.random.default_rng
    seen = []
    def stream(key):
        source = tuple(key)
        if source in ((seed,12361),(seed,13577,1)):
            seen.append(source)
            return original([*source,3])
        if source not in ((seed,153),(seed,6593,0)):
            raise ValueError("Unexpected fixed optical stream")
        return original(key)
    with patch.object(np.random,"default_rng",stream):
        image = optics.observe(m,v,seed,"R2",profile)
    if seen != ([(seed,12361)] if profile == "nominal" else [(seed,12361),(seed,13577,1)]):
        raise ValueError("Missing optical fault stream")
    return image


def capture(m, v, seed, slot, profile):
    if slot != OLDER:
        raise ValueError("Expect the older right frame")
    return earlier(m,v,seed,profile)


def combine(short, long):
    if short not in (CLEAR,MOTION,UNKNOWN) or long not in (CLEAR,MOTION,UNKNOWN):
        raise ValueError("Unexpected optical status")
    return long if short == CLEAR else short


def compare(latest, previous, oldest):
    """Score Long even after a short veto, while always retaining the older policy's refusal."""
    short = still.check(latest,previous)
    long = still.check(latest,oldest)
    return short, long, combine(short.decision,long.decision)
