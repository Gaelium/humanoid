"""Read-only, three-snapshot veto. The decision sees no chassis truth or depth."""
from dataclasses import dataclass
from itertools import product
from math import tau

import numpy as np

RADIUS = .085
TRACK = .43
HORIZON = .100
PERIOD = .050
LIMIT = .004
COUNT = tau / 4096
SCALES = np.array(list(product((.997, 1.003), repeat=2)))
PAIRS = ((0, 1), (1, 2), (0, 2))


def anchors():
    from robot.home_view import calibration

    cam = calibration("right")
    offsets = np.array(list(product((-150., 0., 150.), (-112.5, 0., 112.5))))
    return np.asarray(cam.eye) + np.c_[offsets/cam.f, np.ones(9)] @ cam.axes


@dataclass(frozen=True)
class Evidence:
    command: np.ndarray
    encoders: np.ndarray
    combined: np.ndarray
    valid: np.ndarray


def envelope(radians, reach, rounding):
    """Maximize the planar surrogate over independent, bounded wheel errors."""
    errors = (-COUNT, COUNT) if rounding else (0.,)
    bound = np.zeros(radians.shape[:-1])
    for delta in product(errors, repeat=2):
        lengths = ((radians+delta)[..., None, :]*RADIUS)*SCALES
        x = np.abs(lengths[..., 0]+lengths[..., 1])*.5
        yaw = np.abs(lengths[..., 1]-lengths[..., 0])/TRACK
        bound = np.maximum(bound, (x+reach*yaw).max(axis=-1))
    return bound


def veto(times, counts, applied, now):
    """One row of output per three inputs. Invalid evidence holds all channels.

    times and now are on the same simulated clock. The caller must explicitly
    provide the evaluation time for each decision. Axle counts are unwrapped.
    """
    t, ticks, requested, current = (np.asarray(a, dtype=float)
                                    for a in (times, counts, applied, now))
    if (t.ndim != 1 or len(t) < 3 or ticks.shape != (len(t), 2)
            or requested.shape != ticks.shape or current.shape != (len(t)-2,)):
        raise ValueError("Require three or more synchronized wheel samples")
    finite = (np.isfinite(t) & np.isfinite(ticks).all(axis=1)
              & (ticks == np.rint(ticks)).all(axis=1)
              & np.isfinite(requested).all(axis=1))
    valid = (finite[:-2] & finite[1:-1] & finite[2:]
             & np.isfinite(current) & (current >= t[2:]) & (current < t[2:]+PERIOD))
    with np.errstate(invalid="ignore"):
        gap = np.abs(np.diff(t)-PERIOD) <= 1.e-6
    valid &= gap[:-1] & gap[1:]
    ticks = np.where(finite[:, None], ticks, 0.)
    requested = np.where(finite[:, None], requested, 0.)

    reach = float(np.linalg.norm(anchors()[:, :2], axis=1).max())
    n = len(t)-2
    span = np.maximum.reduce([envelope((ticks[j:j+n]-ticks[i:i+n])*COUNT, reach, True)
                              for i, j in PAIRS])
    command = envelope(requested*HORIZON, reach, False)
    planned = np.maximum.reduce([command[i:i+n] for i in range(3)])
    return Evidence(~valid | (command[2:] >= LIMIT), ~valid | (span >= LIMIT),
                    ~valid | (np.maximum(planned, span) >= LIMIT), valid)
