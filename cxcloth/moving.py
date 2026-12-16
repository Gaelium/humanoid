"""Passive sampled diagnostics for a future coupled pile experiment.

SI units throughout the input. At an observed rigid tick copy pre-exchange
top positions and velocities, plus the arm interface packet. Use the same
tick's 60-substep mean normal sums as an independent coverage check. Nothing
in this module updates any body, shell, contact memory, sensor or command.
"""
from dataclasses import dataclass

import numpy as np

from .transport import dot, frame


@dataclass(frozen=True)
class Skin:
    radius: float
    rho: float
    stiffness: float
    damping: float
    half_span: float = .032
    thickness: float = .004


def barrel_sites(x, velocity, area, packet, sign, skin):
    """First-substep normal and relative velocity on the rounded barrel only.

    The restricted observer ignores caps, heel and flat strip. Compare its
    sum with the full exchange before interpreting relative motion.
    """
    if (sign not in (-1, 1) or x.ndim != 2 or x.shape[1] != 3 or velocity.shape != x.shape
            or area.shape != (len(x),) or packet.shape != (6, 3) or np.any(area <= 0.)
            or min(skin.rho, skin.radius, skin.thickness, skin.half_span, skin.stiffness) <= 0.
            or skin.damping < 0. or skin.radius not in (.002, .008)
            or not all(np.isfinite(v).all() for v in (x, velocity, area, packet))):
        raise ValueError("Bad contact section")
    # The R2 center moves 6 mm toward the opposing finger on its R8 heel.
    a, b, c = packet[1:4]
    offset = sign*(skin.radius-.008)*a+(skin.radius-.029)*c
    p = x-packet[0]
    local = (p-offset)@packet[1:4].T
    radial = np.hypot(local[:, 0], local[:, 2])
    indent = .5*skin.thickness+skin.radius-radial
    ids = np.flatnonzero((indent > 0.) & (local[:, 2] < 0.)
                         & (np.abs(local[:, 1]) <= skin.half_span)
                         & (dot(p, p) < .071**2))
    normal = (local[ids, 0, None]*a+local[ids, 2, None]*c)/radial[ids, None]
    relative = velocity[ids]-packet[4]-np.cross(packet[5], p[ids])
    vn = dot(relative, normal)
    tangential = relative-vn[:, None]*normal
    load = area[ids]*np.maximum(
        0., skin.stiffness*indent[ids]-2.*skin.damping*np.sqrt(skin.stiffness*skin.rho)*vn)
    return ids, load, tangential


def point_values(field, ids, weights):
    return np.einsum("ij,ijk->ik", weights, field[ids])


class Probe:
    """Track the original material and detect motion even if it later returns."""
    def __init__(self, sheet, chart_length, yaw, skin):
        from robot.quadrature import samples
        self.ids, self.weights, self.area = samples(sheet, 2)
        self.mass = sheet.mass_fraction
        # Fixed top IDs keep following the edge when the hand loses it.
        x = sheet.vertices[:, 0]+.5*chart_length
        self.edge = np.abs(x) < 1.e-9
        self.front = x <= .016
        if self.edge.sum() < 2 or not self.front.any() or not np.isclose(self.mass.sum(), 1.):
            raise ValueError("Need the complete unshifted material chart")
        self.basis = frame(yaw)
        self.skin = skin
        self.start = None
        self.rows = []

    def observe(self, tick, x, velocity, packet, top_N, lower_N):
        """Call every 20 ticks (5 ms) beginning 650 ms before Grip."""
        if (packet.shape != (2, 6, 3) or x.shape != (len(self.mass), 3) or velocity.shape != x.shape
                or top_N.shape != (2,) or lower_N.shape != (2,) or not np.isfinite(top_N).all()
                or not np.isfinite(lower_N).all() or np.any(top_N < 0.) or np.any(lower_N < 0.)
                or (self.rows and tick != self.rows[-1]["tick"]+20)):
            raise ValueError("Lost a sample or mismatched the top chart")
        if self.start is None:
            self.start = x.copy()
        delta = 1000.*(x-self.start)@self.basis
        row = dict(tick=int(tick), edge_x_mm=float(np.median(delta[self.edge, 0])),
                   edge_up_mm=float(delta[self.edge, 2].max()), body_x_mm=float(self.mass@delta[:, 0]),
                   front_up_mm=float(delta[self.front, 2].max()), lower_N=float(lower_N.max()))
        pos = point_values(x, self.ids, self.weights)
        speed = point_values(velocity, self.ids, self.weights)
        for k, (name, sign) in enumerate((("inboard", 1), ("outboard", -1))):
            _, f, tangent = barrel_sites(pos, speed, self.area, packet[k], sign, self.skin)
            force = float(f.sum())
            active = bool(top_N[k] > .001)
            matched = active and force > .001 and abs(force-top_N[k]) <= max(.0005, .2*top_N[k])
            row[name] = dict(
                exchange_N=float(top_N[k]), sampled_N=force, matched=matched,
                relative_mm_s=float(1000.*f@np.linalg.norm(tangent, axis=1)/force) if matched else None,
                along_mm_s=float(1000.*sign*f@(tangent@self.basis[:, 0])/force) if matched else None)
        self.rows.append(row)

    def score(self):
        """Descriptive motion until Lift. Retain all rows outside Git."""
        if not self.rows:
            raise ValueError("No observations")
        result = dict(samples=len(self.rows), lower_peak_N=max(r["lower_N"] for r in self.rows),
                      front_peak_up_mm=max(r["front_up_mm"] for r in self.rows))
        for region in ("edge", "body"):
            d = np.array([r[region+"_x_mm"] for r in self.rows])
            result[region] = dict(inward_mm=float(d.max()), outward_mm=float(-d.min()),
                                  inward_20ms=longest(d >= 4.) >= 5, outward_20ms=longest(d <= -4.) >= 5)
        for name in ("inboard", "outboard"):
            all_frames = [row[name] for row in self.rows]
            valid = [r for r in all_frames if r["matched"]]
            total = sum(r["exchange_N"] for r in all_frames)
            coverage = sum(r["exchange_N"] for r in valid)/total if total > 0. else None
            # Integrate only intervals with a valid reading at each end.
            paths = np.zeros(2)
            intervals = 0
            for a, b in zip(all_frames, all_frames[1:]):
                if a["matched"] and b["matched"]:
                    paths += .0025*np.array([a[k]+b[k] for k in ("relative_mm_s", "along_mm_s")])
                    intervals += 1
            result[name] = dict(coverage=coverage, observations=len(valid), paired_ms=5*intervals,
                                loaded_path_mm=float(paths[0]), closing_path_mm=float(paths[1]),
                                resolved=bool(intervals >= 4 and coverage is not None and coverage >= .90))
        return result


def longest(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    return int((edges[1::2]-edges[::2]).max(initial=0))


class Watch:
    """Wrap exchange.step locally for a new run. Never fill telemetry from a replay."""
    def __init__(self, exchange, probe, begin, stop):
        self.exchange, self.probe = exchange, probe
        if begin % 20 or stop % 20 or begin < 0 or stop <= begin:
            raise ValueError("Need a complete 200 Hz observation window")
        self.begin, self.stop = begin, stop
        self.count = len(probe.mass)

    def step(self, tick, shell):
        """Use between mj_step1 and mj_step2 once the original exchange starts."""
        hand = self.exchange
        record = self.begin <= tick < self.stop and tick % 20 == 0
        if record:
            pos = shell.x.numpy()[-self.count:].copy()
            vel = shell.v.numpy()[-self.count:].copy()
        ok = hand.step(shell)
        if ok and record:
            self.probe.observe(tick, pos, vel, hand.arm.packet, hand.normal, hand.other)
        return ok

    def finish(self):
        if len(self.probe.rows) != (self.stop-self.begin)//20:
            raise ValueError("Incomplete moving-layer probe")
        return self.probe.score()


def target_rows(rows, names, yaw, aim_mm, deeper_mm):
    """Isolated experimental path deltas, preserving scene, timings and other arm."""
    base = np.asarray(rows, dtype=float)
    if (base.shape != (len(names)+1, 14) or not np.isfinite(base).all()
            or not np.isfinite(yaw+aim_mm+deeper_mm) or not 1. <= aim_mm <= 12.
            or not 0. <= deeper_mm <= .25):
        raise ValueError("Unexpected trajectory or offset")
    if [k for k in names if k in ("Extend", "Descend", "Touch", "Grip", "Lift")] != [
            "Extend", "Descend", "Touch", "Grip", "Lift"]:
        raise ValueError("Expected the original pile path")
    out = base.copy()
    out[names.index("Extend")+1:, 2:4] += .001*(aim_mm-1.)*frame(yaw)[:2, 0]
    for key in ("Descend", "Touch", "Grip"):
        out[names.index(key)+1, 4] -= .001*deeper_mm
    return out
