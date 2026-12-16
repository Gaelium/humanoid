"""Local pressure on a straight cloth edge under a cylindrical jaw.

Coordinates in mm unless a variable name states otherwise. This isolated
operator assumes a patch parallel to the cylinder axis, a rigid prescribed
shape and zero relative velocity. See protocol04.md for its decision scope.
"""
from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np

from robot.quadrature import samples as checkpoint_samples
from robot.textile import rectangle


K = .05             # 50 MPa/m -> N/mm^3 in the checkpoint penalty law
R_CLOTH = 2.         # midsurface contact radius, mm
HALF_SPAN = 32.      # finite nose
EXTENT = 16.         # first 16 nominal mm of the flat material chart
GAUSS_X, GAUSS_W = np.polynomial.legendre.leggauss(6)


def inward_target(radius, thickness):
    """Align 1.5 mm inside the cuff when the opening equals the thickness."""
    if radius <= 0 or thickness <= 0 or not math.isfinite(radius+thickness):
        raise ValueError("Need a positive nose radius and thickness")
    return radius + .5*thickness + 1.5


@dataclass(frozen=True)
class Contact:
    """Cylinder center in material tangent and up-normal coordinates."""
    center: float
    height: float
    effective_radius: float

    @property
    def support(self):
        if not np.isfinite([self.center, self.height, self.effective_radius]).all():
            raise ValueError("Invalid contact geometry")
        if self.height <= 0. or self.effective_radius <= 0.:
            raise ValueError("Nose must remain above the midsurface")
        half = math.sqrt(max(0., self.effective_radius**2-self.height**2))
        return max(0., self.center-half), max(0., self.center+half)


def outboard(radius, aim, opening, overlap, tilt):
    """Outboard nose on the negative side of the cuff material axis.

    The cloth starts at world x,z = 0,0. Positive tilt rises into the
    article from that free edge. Keep all contact on the lower cylinder.
    """
    if opening < 0 or radius <= 0 or abs(tilt) >= 90.:
        raise ValueError("Unsupported geometry")
    theta = math.radians(tilt)
    c, s = math.cos(theta), math.sin(theta)
    rho = radius+R_CLOTH
    x, z = aim-radius-opening/2., rho-overlap
    section = Contact(c*x+s*z, c*z-s*x, rho)
    low, high = section.support
    if max(s*low, s*high) >= z:
        raise ValueError("Patch leaves the lower semi-cylinder")
    return section


@dataclass(frozen=True)
class Load:
    normal_sum: float
    pressure_center: float | None
    tangent: float
    up: float


def exact(section, width):
    """Closed integrals of pressure, first moment and radial traction."""
    if not 0. < width <= 2*HALF_SPAN:
        raise ValueError("Patch extends beyond the barrel")
    lo, hi = section.support
    if hi <= lo:
        return Load(0., None, 0., 0.)
    r, c, z = section.effective_radius, section.center, section.height

    def primitive(s):
        u = s-c
        d = math.hypot(u, z)
        a = math.asinh(u/z)
        # p/K = r - d. Contact direction = (u, -z)/d.
        return (r*u-.5*(u*d+z*z*a), .5*r*u*u-d**3/3.,
                r*d-.5*u*u, -z*(r*a-u))

    f, m, tangent, up = [K*width*(b-a) for a, b in zip(primitive(lo), primitive(hi))]
    if f <= 0.:
        raise ArithmeticError("Unresolved positive pressure interval")
    return Load(f, c+m/f, tangent, up)


@dataclass(frozen=True)
class Stencil:
    ids: np.ndarray
    bary: np.ndarray
    area: np.ndarray


@lru_cache(maxsize=6)
def strip(item, pitch):
    """Constant-width leading cuff of the checkpoint's mapped grid."""
    if item not in ("pile", "sock") or pitch not in (1, 2, 4):
        raise ValueError("Unknown strip")
    length, raw_width = (274*.74, 342*.245) if item == "pile" else (205., 83.)
    whole_length = 4*math.ceil(length/4)
    whole_width = 4*math.ceil(raw_width/4)
    reach = EXTENT*length/whole_length
    if reach >= .14*length:
        raise ValueError("Not a constant-width cuff")
    w = .76*raw_width
    shape = (1+int(EXTENT/pitch), 1+whole_width//pitch)
    # Use original triangle ordering and nodal integration, in SI.
    sheet = rectangle(shape, (.001*reach, .001*w))
    ids, weights, area = checkpoint_samples(sheet, 2)
    uv = 1000*sheet.vertices[:, :2]
    return uv, sheet.triangles, Stencil(ids, weights, 1e6*area)


def clipped(uv, tri, section):
    """Clip each material triangle against the pressure band before sampling.

    Two possible intervals per triangle, split at the middle s coordinate.
    At each s the two side intersections give exact transverse length and
    midpoint. That midpoint integrates each affine shape function exactly
    across the width because pressure and normal are independent of y.
    """
    low, high = section.support
    if high > np.max(uv[:, 0]):
        raise ValueError("Truncated contact strip")
    if np.ptp(uv[:, 1]) > 2*HALF_SPAN:
        raise ValueError("Patch extends beyond the barrel")
    order = np.argsort(uv[tri, 0], axis=1)
    ordered = np.take_along_axis(tri, order, axis=1)
    s = uv[ordered, 0]
    parts = []
    basis = np.eye(3)
    for j in (0, 1):
        lo = np.maximum(s[:, j], low)
        hi = np.minimum(s[:, j+1], high)
        active = hi > lo
        if not active.any():
            continue
        local = ordered[active]
        length = (hi[active]-lo[active])[:, None]*.5
        x = lo[active, None]+length*(1.+GAUSS_X)

        def side(a, b):
            begin, end = s[active, a, None], s[active, b, None]
            t = ((x-begin)/(end-begin))[:, :, None]
            return basis[a]+t*(basis[b]-basis[a])

        first, second = side(0, 2), side(j, j+1)
        width = np.abs(np.einsum("nki,ni->nk", first-second, uv[local, 1]))
        area = width*length*GAUSS_W
        parts.append((np.repeat(local, len(GAUSS_X), axis=0),
                      (.5*(first+second)).reshape(-1, 3), area.ravel()))
    if not parts:
        return Stencil(np.empty((0, 3), int), np.empty((0, 3)), np.empty(0))
    return Stencil(*(np.concatenate(arrays) for arrays in zip(*parts)))


def forces(uv, stencil, section):
    """Return the integrated load and nodal pressure sum and vector components."""
    s = np.einsum("ni,ni->n", stencil.bary, uv[stencil.ids, 0])
    u = s-section.center
    d = np.hypot(u, section.height)
    f = K*stencil.area*np.maximum(0., section.effective_radius-d)
    values = np.column_stack((f, f*u/d, -f*section.height/d))
    nodal = np.zeros((len(uv), 3))
    np.add.at(nodal, stencil.ids, stencil.bary[:, :, None]*values[:, None, :])
    total, tangent, up = nodal.sum(axis=0)
    center = float(uv[:, 0] @ nodal[:, 0]/total) if total > 0. else None
    return Load(float(total), center, float(tangent), float(up)), nodal


def deviations(load, reference):
    """Check scalar load, vector load and pressure center independently."""
    scalar = abs(load.normal_sum-reference.normal_sum)
    vector = math.hypot(load.tangent-reference.tangent, load.up-reference.up)
    center = None
    if load.pressure_center is not None and reference.pressure_center is not None:
        center = abs(load.pressure_center-reference.pressure_center)
    if reference.normal_sum == 0.:
        passes = load.normal_sum < 1e-12 and vector < 1e-12
    else:
        threshold = max(1e-6, .001*reference.normal_sum)
        passes = bool(max(scalar, vector) <= threshold and center is not None and center <= .01)
    return {"abs_N": scalar, "vector_error_N": vector, "center_error_mm": center,
            "passed": bool(passes)}
