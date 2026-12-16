"""cxhand02. Can two blocks share an R2 jaw load inside the original guard?

Distances in mm except inside force and moment transforms (N, m). A linear
support envelope and a separate web screen, neither a hardware qualification.
"""
from dataclasses import dataclass
from itertools import product
import json
from math import hypot, pi, radians, tan

import numpy as np

from robot.jaw_guide import AXIS, BASE, DATA, TOOTH, STROKE
from .hand_fit import PROFILES, profile

SINGLE = DATA["MGN9H"]
NORMAL = 36.
TANGENT = .85 * NORMAL
SIGNS = np.array(list(product((-1., 1.), repeat=5))).T
HOLE_Z = (-18., -3.)


@dataclass(frozen=True)
class Layout:
    code: str
    pitch: float
    length: float

    def __post_init__(self):
        if self.code not in ("MGN9C", "MGN9H") or self.pitch <= self.block.longest:
            raise ValueError("Incompatible blocks")
        if not (0 < self.length <= 150 and min(self.reserve) >= 1):
            raise ValueError("Outside spine or rail")

    @property
    def block(self):
        return DATA[self.code]

    @property
    def half_row(self):
        return 8. if self.code == "MGN9H" else 5.

    @property
    def front(self):
        return 6. - self.half_row  # retain both forward tool bores

    @property
    def centers(self):
        return self.front - self.pitch, self.front

    @property
    def rows(self):
        return tuple(c+v for c in self.centers for v in (-self.half_row, self.half_row))

    @property
    def tail(self):
        return self.rows[0] - 4

    @property
    def reserve(self):
        half = self.block.longest / 2
        return (self.centers[0] - half - (75 - self.length),
                75 - STROKE - self.front - half)

    @property
    def guide_mass(self):
        return 2*(2*self.block.block_g + .001*self.length*self.block.rail_g_m)

    def geometry(self):
        return dict(code=self.code, pitch_mm=self.pitch, block_centers_mm=self.centers,
                    rail_limits_mm=(75-self.length, 75), interblock_gap_mm=self.pitch-self.block.longest,
                    end_clear_mm=self.reserve, side_clear_mm=82 - 75, bolt_rows_mm=self.rows,
                    tail_mm=self.tail, total_guide_g=self.guide_mass,
                    guide_delta_g=self.guide_mass - SINGLE.package()["combined_g"])


C32 = Layout("MGN9C", 32., 125.)
C48 = Layout("MGN9C", 48., 150.)
C56 = Layout("MGN9C", 56., 150.)
H50 = Layout("MGN9H", 50., 150.)
CONFIGS = dict(C32=C32, C48=C48, C56=C56, H50=H50)


def external(heel, nose, center):
    """Resultants (Fx, Fz, Mx, My, Mz) and tangent coefficients at center Y."""
    profile(heel, nose)
    vertex = [(s, q, d, x, sign*z)
              for s, q, d, sign in product((-1, 1), (0., STROKE), (-3, 3), (-1, 1))
              for x, z in ((126., heel/2), (170., heel/2), (184., nose/2))]
    side, q, offset, x, z = np.array(vertex).T
    x0 = BASE + SINGLE.height/2  # common dimensions of both size 9 blocks
    k = SINGLE.offset
    gx, gy, gz = x - x0, -center, z + k
    tx, ty, tz = TOOTH - x0, side*AXIS + offset - q - center, k - 10
    fz = -NORMAL * tan(radians(20))
    zero = np.zeros_like(q)
    # Grip force (0,N,0) plus mesh force (0,-N,fz).
    base = np.column_stack((zero, zero + fz, (ty*fz + (tz - gz)*NORMAL)*.001,
                            zero - tx*fz*.001, (gx - tx)*NORMAL*.001))
    ux = np.column_stack((zero+1, zero, zero, gz*.001, zero - gy*.001))
    uz = np.column_stack((zero, zero+1, zero + gy*.001, -gx*.001, zero))
    return base, ux, uz, vertex


def maximize(loads, columns):
    """Support of all contact cases and the complete 30.6 N tangent disk."""
    base, ux, uz, vertices = loads
    values = base @ columns + TANGENT * np.hypot(ux @ columns, uz @ columns)
    i, j = np.unravel_index(values.argmax(), values.shape)
    return float(values[i, j]), vertices[i]


def single(heel, nose):
    use, _ = maximize(external(heel, nose, -2), SIGNS/SINGLE.scale[:, None])
    return 1/use


def pair_model(layout, share, half_span):
    """Outer bounds on k-weighted centroid and local moment fractions.

    k1+k2=1. The rotational stiffness of either transverse bearing is
    k_i * variance_i in the ideal positive, symmetric spring model.
    For fixed total M, only M - centroid*F drives the angular response.
    """
    if not .5 <= share < 1. or not 0 <= half_span <= layout.block.longest/2:
        raise ValueError("Invalid support bounds")
    length = layout.pitch * .001
    variance = (half_span * .001)**2
    least = length**2 * share * (1 - share)
    total = variance/(least + variance)
    one = share*variance/(least + share*variance)
    return length, (share - .5)*length, one, total


def intervals(length, bias, one, total, sign):
    """Map [F,M] to [block reaction, local moment] about one transverse axis.

    At fixed e the support is convex in b, and at fixed b it is convex
    on either side of the local cap in e. Endpoints enclose the continuum
    for positive sums of absolute component loads.
    """
    for e, b in product(sorted({0., one, total}), sorted({-bias, bias})):
        w = min(e, one)
        yield np.array([[.5 + sign*e*b/length, sign*(1-e)/length], [-w*b, w]])


def transforms(layout, share, roll_share, half_span):
    if not .5 <= roll_share <= 1:
        raise ValueError("Roll fraction must be in [0.5, 1]")
    params = pair_model(layout, share, half_span)
    for sign in (-1, 1):
        # Cross products about the reference center give Mz=-y*Fx and Mx=y*Fz.
        for x, z in product(intervals(*params, -sign), intervals(*params, sign)):
            transform = np.zeros((5, 5))
            transform[np.ix_([0, 4], [0, 4])] = x
            transform[np.ix_([1, 2], [1, 2])] = z
            transform[3, 3] = roll_share
            yield transform


def peak(loads, matrices, weights):
    """Bound the sum of nonnegative weights times absolute reactions."""
    signs = np.unique(np.array(weights)[:, None] * SIGNS, axis=1)
    return maximize(loads, np.hstack([t.T @ signs for t in matrices]))


def mismatch(layout, share, spare):
    """Normal step across the mounting faces. One transverse axis only.

    Returns the worst added use per N of K_total times step (consistent
    distance units). Direct force and local moment maxima relaxed separately.
    """
    length = layout.pitch * .001
    a = layout.block.longest * .0005
    # p=k1*k2. Force coefficient p*v/(p*L²+v) increases with p and v.
    force = .25*a*a/(.25*length**2 + a*a)
    # k*(1-k)*a²/((1-k)*L²+a²) peaks at the stationary point or upper end.
    k = min(share, 1 - a/(hypot(a, length) + a))
    couple = length*k*(1-k)*a*a/((1-k)*length**2 + a*a)
    use = force/layout.block.static_N + couple/layout.block.pitch_Nm
    limit = max(spare, 0.) / use
    # HIWIN G99TE24-2410 Table 2-4-7 radial values per block, Z0 then Z1.
    ratings = (86., 165.) if layout.code == "MGN9H" else (59., 110.)
    return dict(use_per_N=use, K_delta_N=limit, K_N_per_um_at_80um=limit/80,
                step_um_Z0=limit/(2*ratings[0]), step_um_Z1=limit/(2*ratings[1]))


def pair(heel, nose, layout, share=.8, roll_share=1., half_span=None):
    """Bound the guide load under one transverse and one roll-share ceiling."""
    if half_span is None:
        half_span = layout.block.longest/2
    loads = external(heel, nose, layout.front-layout.pitch/2)
    matrices = list(transforms(layout, share, roll_share, half_span))
    use, witness = peak(loads, matrices, 1/layout.block.scale)
    return dict(factor=1/use, tripled=3*use, witness_side_q_d_x_z=witness,
                spare_before_tripled_gate=1/3 - use)


def joint(heel, nose, layout, share=.8):
    """Four-bolt group on one block. Equivalent load increments before preload.

    Assign Mx in shear and transfer My, Mz by linear normal tractions. A
    conservative absolute sum covers the 5 mm transfer to the mounting plane.
    """
    loads = external(heel, nose, layout.front-layout.pitch/2)
    matrices = list(transforms(layout, share, 1., layout.block.longest/2))
    a, b = .0075, layout.half_row*.001
    axial, _ = peak(loads, matrices, [.25, .005/(4*a), 0., 1/(4*a), 1/(4*b)])
    shear, _ = peak(loads, matrices, [0., .25, 1/(4*hypot(a, b)), 0., 0.])
    area = pi*(2.35**2 - 1.6**2)
    return dict(tripled_axial_N=3*axial, tripled_shear_N=3*shear,
                projected_tripled_mean_MPa=3*axial/area)


def summary():
    from . import tandem_web
    out = {}
    for key, layout in CONFIGS.items():
        checks = {}
        for h, n in PROFILES:
            high = pair(h, n, layout)
            checks[f"{h}_{n}"] = dict(
                single=single(h, n), pinned=pair(h, n, layout, .5, .5, 0),
                shared_65=pair(h, n, layout, .65, .65),
                roll_65=pair(h, n, layout, .65), roll_80=high,
                roll_90=pair(h, n, layout, .9),
                mismatch=mismatch(layout, .8, high["spare_before_tripled_gate"]),
                fastener=joint(h, n, layout))
        out[key] = dict(geometry=layout.geometry(), checks=checks)
    return dict(layouts=out, web=tandem_web.summary(), qualified=False)


if __name__ == "__main__":
    print(json.dumps(summary(), indent=2, allow_nan=False))
