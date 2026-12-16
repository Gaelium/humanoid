"""Moving nose geometry and material diagnostics for a free three-layer pile.

Use millimetres in a fixed cuff frame. +x points from the free edge into the
article. Finger 0 starts inboard and finger 1 outboard. Loads are in newtons.
"""
import numpy as np


def dot(x, y):
    return np.einsum("...i,...i->...", x, y)


def frame(yaw):
    """Row-vector transform from world to the fixed cuff axes."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def barrel(center, axis, radius, half_span=32.):
    """The height of the lowest generatrix at midspan and its overall minimum."""
    if radius <= 0. or half_span <= 0. or center.shape != axis.shape or center.shape[-1] != 3:
        raise ValueError("Invalid cylindrical section")
    if not np.allclose(dot(axis, axis), 1., rtol=0., atol=1e-10):
        raise ValueError("Non-unit cylinder axis")
    vertical = axis[..., 2]
    middle = center[..., 2]-radius*np.sqrt(np.maximum(0., 1.-vertical**2))
    return middle, middle-half_span*np.abs(vertical)


def separation(point, center, axis, radius, half_span=32.):
    """Signed distance to the closed, flat-ended finite cylinder."""
    p = point-center
    u = dot(p, axis)
    radial = np.linalg.norm(p-u[..., None]*axis, axis=-1)-radius
    cap = np.abs(u)-half_span
    return np.minimum(0., np.maximum(radial, cap))+np.hypot(np.maximum(radial, 0.), np.maximum(cap, 0.))


def planar_bounds(center, axis, radius, width, length, z=7., skin=2., half_span=32.):
    """Bound overlap with a motionless, nominally settled rectangular cuff.

    Circumscribe the cylinder with a capsule. The distance to the rectangle
    is minimized along its center line by bracketing a monotone derivative.
    For a witness, test the projected point against the actual flat endcaps.
    Positive values mean overlap. Caps can make the result indeterminate.
    """
    if width <= 0. or length <= 0. or skin <= 0.:
        raise ValueError("Empty cuff or contact radius")
    barrel(center, axis, radius, half_span)
    lower, upper = [0., -.5*width, z], [length, .5*width, z]
    lo = np.full(center.shape[:-1], -float(half_span))
    hi = -lo
    for _ in range(36):
        mid = .5*(lo+hi)
        point = center+mid[..., None]*axis
        descending = dot(point-np.clip(point, lower, upper), axis) < 0.
        lo = np.where(descending, mid, lo)
        hi = np.where(descending, hi, mid)
    point = center+(.5*(lo+hi))[..., None]*axis
    witness = np.clip(point, lower, upper)
    # Distance to a closed set is 1-Lipschitz along this unit-speed line.
    possible = radius+skin-np.linalg.norm(point-witness, axis=-1)+.5*(hi-lo)
    certain = skin-separation(witness, center, axis, radius, half_span)
    return certain, possible


def force_window(t, top, other, dt):
    """Count exchange-averaged loads. No inference between rigid ticks."""
    t, top, other = map(np.asarray, (t, top, other))
    if (t.ndim != 1 or not len(t) or top.shape != (len(t), 2) or other.shape != top.shape or dt <= 0.
            or not np.isfinite(t).all() or not np.isfinite(top).all() or not np.isfinite(other).all()
            or np.min(top) < 0. or np.min(other) < 0. or not np.allclose(np.diff(t), dt, rtol=0., atol=1e-10)):
        raise ValueError("Need contiguous finite per-finger observations")
    peak = top.max(axis=0)
    report = {}
    for j, key in enumerate(("inboard", "outboard")):
        active = np.flatnonzero(top[:, j] > .001)
        report[key] = dict(peak_N=float(peak[j]), peak_other_N=float(other[:, j].max()),
                           positive_ticks=int((top[:, j] > 0.).sum()), over_mN_ticks=len(active),
                           first_over_mN_s=float(t[active[0]]) if active.size else None,
                           last_over_mN_s=float(t[active[-1]]) if active.size else None,
                           impulse_Ns=float(dt*top[:, j].sum()))
    pair = (top >= .05).all(axis=1)
    return dict(samples=len(t), pair_ticks=int(pair.sum()), pair_fraction=float(pair.mean()), **report)


def patch_motion(before, lift, pad_before, pad_lift):
    """Two endpoints of the *same material IDs*. Never infer transient stick or slip.

    Sweep counts require opposite sides of the cylinder axis with a 0.5 mm
    guard at each endpoint. A rising or folding patch can also cross that
    axis. Keep axial motion, uplift and lower-layer tests separate.
    """
    before, lift, pad_before, pad_lift = map(np.asarray, (before, lift, pad_before, pad_lift))
    if (not before.size or before.ndim != 2 or before.shape[1] != 3 or before.shape != lift.shape
            or pad_before.shape != (2, 3) or pad_lift.shape != (2, 3)
            or not all(np.isfinite(a).all() for a in (before, lift, pad_before, pad_lift))):
        raise ValueError("Bad paired patch or finger geometry")
    d = lift-before
    sweep = []
    for k, sign in enumerate((1., -1.)):
        start = sign*(before[:, 0]-pad_before[k, 0])
        stop = sign*(lift[:, 0]-pad_lift[k, 0])
        motion = sign*(pad_before[k, 0]-pad_lift[k, 0])
        crossed = (start <= -.5) & (stop >= .5)
        sweep.append(dict(travel_mm=float(motion), crossed=int(crossed.sum())))
    med = np.median(d, axis=0)
    p90 = float(np.percentile(np.linalg.norm(d, axis=1), 90))
    return dict(points=len(d), median_mm=med.tolist(), max_up_mm=float(d[:, 2].max()),
                p90_mm=p90, max_mm=float(np.linalg.norm(d, axis=1).max()),
                net_push_away=bool(med[0] >= 4.), net_pull_out=bool(med[0] <= -4.),
                nearly_stationary=bool(p90 <= 1. and np.max(np.abs(d[:, 2])) <= 1.),
                inboard=sweep[0], outboard=sweep[1])


def classify(motion, forces, acquire):
    """Distinct endpoint signatures. Contact on a particular material point is unknown."""
    tags = []
    if motion["net_push_away"]:
        tags.append("patch_displaced_inward")
    if motion["net_pull_out"]:
        tags.append("patch_displaced_outward")
    if motion["max_up_mm"] >= 4.:
        tags.append("local_rise")
    for name in ("inboard", "outboard"):
        finger, loads = motion[name], forces[name]
        if not loads["over_mN_ticks"]:
            tags.append(name+"_no_resolved_touch")
        elif (finger["travel_mm"] >= 4. and finger["crossed"] > 0 and motion["nearly_stationary"]
              and acquire["pair_fraction"] < .9):
            tags.append(name+"_sweep_past_stationary_patch")
    if acquire["pair_fraction"] >= .9:
        tags.append("bilateral_pre_lift_load")
    return tags
