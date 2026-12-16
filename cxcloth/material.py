"""Constitutive mapping and cylinder tests. SI units in all functions.

See protocol.md for source attribution, the equilateral-lattice derivation
and the limits of this two-coefficient model away from the principal axes.
"""
import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Fabric:
    code: str
    density: float
    tensile: tuple[float, float]
    shear: float
    fast: tuple[float, float]
    kes: tuple[float, float]
    measured: float


def samples():
    with Path(__file__).with_name("fabrics.csv").open() as f:
        for row in csv.DictReader(f):
            yield Fabric(
                row["code"], float(row["mass_g_m2"]) / 1000,
                tuple(10000 / float(row[f"fast_{axis}_pct"]) for axis in "uv"),
                float(row["fast_shear_N_m"]),
                tuple(float(row[f"fast_{axis}_uNm"]) * 1e-6 for axis in "uv"),
                tuple(float(row[f"kes_{axis}_cNcm"]) * 1e-4 for axis in "uv"),
                float(row["measured_Kd"]),
            )


def weights(bending, mapping):
    """Hinge rigidity in N m, first the horizontal edge then each oblique."""
    bu, bv = bending
    if mapping == "fx":
        # Fable 9824e71 ipn.hex0_bend_scale, expressed as absolute rigidity.
        values = ((9 * bv - bu) / 8, bu)
    elif mapping == "cx":
        values = (bv, (9 * bu - bv) / 8)
    else:
        raise ValueError(mapping)
    if min(values) <= 0 or not np.isfinite(values).all():
        raise ValueError("Anisotropy outside the positive range of this lattice")
    return values


def cylinder(h, curvature, axis_angle, rigidity):
    """Finite isometric roll of one complete set of hex-lattice rhombi.

    The two opposing vertices and two edge vertices determine each
    dihedral by independent face normals. One hinge of each orientation
    occupies a parallelogram of area h * altitude. Return 2E / (A k^2).
    """
    phi = np.arange(3) * np.pi / 3 - axis_angle
    e = np.column_stack([np.cos(phi), np.sin(phi)])
    altitude = h * np.sqrt(3) / 2
    perpend = e[:, ::-1] * (-1., 1.)
    xy = np.stack([-e*h/2, e*h/2, perpend*altitude, -perpend*altitude])
    y = xy[:, :, 1]
    xyz = np.stack([xy[:, :, 0], np.sin(curvature*y)/curvature,
                    2*np.sin(curvature*y/2)**2/curvature], axis=2)
    a, b, p, q = xyz
    n0 = np.cross(b-a, p-a)
    n1 = np.cross(q-a, b-a)
    theta = np.arctan2(np.linalg.norm(np.cross(n0, n1), axis=1), (n0*n1).sum(1))
    return float(np.dot([rigidity[0], rigidity[1], rigidity[1]],
                        (theta / (altitude*curvature))**2))
