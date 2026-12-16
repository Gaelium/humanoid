"""Elastic counterexample to assuming a rigid tandem mount.

Uniform Euler-Bernoulli member, two distributed bearing springs, all external
load applied at the leading block. The catalogue gives radial stiffness only.
Lateral, rotational and preload responses here are sensitivity assumptions.
"""
import json
from math import sqrt

import numpy as np

from .tandem import H50, SIGNS, TANGENT, external
from .tandem_web import ANGLES, section

# HIWIN G99TE24-2410, Tables 2-4-4, 2-4-5 and 2-4-7.
RADIAL = {"Z0": 86., "Z1": 165.}  # MGN9H, N/µm per block
PAIR_UM = {"C": 30., "H": 15., "P": 7.}
RUN_UM = {"C": 15., "H": 9., "P": 4.}  # 125–200 mm rail
RMS_SPAN = 29.9/sqrt(12)  # uniform over metal length, not identified


def stiffness(moment, modulus):
    """Rear and front [x, z, dx/dy, dz/dy] in mm and radians."""
    h = H50.pitch
    k = np.array([[12, 6*h, -12, 6*h], [6*h, 4*h*h, -6*h, 2*h*h],
                  [-12, -6*h, 12, -6*h], [6*h, 2*h*h, -6*h, 4*h*h]])
    return np.kron(k, modulus*moment/h**3)


def response(shape, drilled, preload, front=.5, rms=RMS_SPAN, lateral=1., modulus=69000.):
    """Map [Fx,Fz,Mx,My,Mz,step in µm] to the two block wrenches (N, N m).

    Rear block height error is a differential support displacement along X.
    Each roll result independently assumes that block carries the whole twist.
    Only the transverse columns are simultaneous equilibrium solutions.
    """
    if not (0 < front < 1 and 0 <= rms <= H50.block.longest/2
            and 0 < lateral and 0 < modulus):
        raise ValueError("Invalid support stiffness")
    _, moment, _ = section(shape, drilled)
    beam = stiffness(moment, modulus)
    k = np.array([1., lateral, rms*rms, lateral*rms*rms])
    guide = np.diag(2*1000*RADIAL[preload]*np.kron([1-front, front], k))
    # Virtual work for rotation: theta_x=dz/dy, theta_z=-dx/dy.
    case = np.zeros((8, 6))
    case[4, 0], case[5, 1], case[6, 4], case[7, 2] = 1., 1., -1000., 1000.
    gap = np.zeros_like(case)
    gap[0, 5] = .001
    state = np.linalg.solve(beam+guide, case+guide @ gap)
    reaction = guide @ (state-gap)
    result = np.zeros((2, 5, 6))
    for i, r in enumerate((reaction[:4], reaction[4:])):
        result[i, 0:2] = r[:2]
        result[i, 2] = r[3]*.001
        result[i, 3, 3] = 1.
        result[i, 4] = -r[2]*.001
    return result


def capacity(maps, heel=64, nose=48):
    """Exact disk support for fixed linear maps and either sign of mismatch."""
    base, ux, uz, _ = external(heel, nose, H50.front)
    signs = SIGNS/H50.block.scale[:, None]
    columns = np.hstack([m.T @ signs for m in maps])
    c = columns[:5]
    load = (base @ c + TANGENT*np.hypot(ux @ c, uz @ c)).max(axis=0)
    per_um = abs(columns[5])
    spare = 1/3 - load
    active = per_um > 1e-12
    step = None  # no mismatch response in the ideal point-bearing model
    if load.max() > 1/3:
        step = 0.
    elif active.any():
        step = float(np.min(spare[active]/per_um[active]))
    return dict(
        factor_zero_step=1/float(load.max()),
        step_um_tripled_all=step, step_um_tripled_external_only=None if step is None else 3*step,
        tripled_all_by_grade={grade: 3*float((load+per_um*gap).max())
                              for grade, gap in PAIR_UM.items()},
        tripled_all_pair_plus_run={grade: 3*float((load+per_um*(gap+RUN_UM[grade])).max())
                                   for grade, gap in PAIR_UM.items()},
        tripled_external_only={grade: float((3*load+per_um*gap).max())
                               for grade, gap in PAIR_UM.items()})


def summary():
    sections = {}
    for shape in ANGLES:
        for drilled in (False, True):
            tag = shape + ("_net" if drilled else "_gross")
            sections[tag] = {key: capacity(response(shape, drilled, key)) for key in RADIAL}
    # Deliberately vary only one assumption per row against the net rib.
    cases = dict(front_20=dict(front=.2), front_80=dict(front=.8),
                 half_lateral=dict(lateral=.5), double_lateral=dict(lateral=2.),
                 metal_extremes=dict(rms=14.95), seal_extremes=dict(rms=20.45),
                 point=dict(rms=0.), half_modulus=dict(modulus=34500.))
    checks = {case: {key: capacity(response("rib", True, key, **params))
                     for key in RADIAL} for case, params in cases.items()}
    return dict(layout="H50", heel_nose_mm=(64, 48), radial_N_per_um=RADIAL,
                pair_um=PAIR_UM, run_um=RUN_UM, sections=sections, net_rib=checks, qualified=False)


if __name__ == "__main__":
    print(json.dumps(summary(), indent=2, allow_nan=False))
