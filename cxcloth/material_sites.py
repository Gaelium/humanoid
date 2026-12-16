"""Material-fixed hand sampling and a separate clipped contact integral.

Site construction uses the undeformed chart in metres. Positions for the
prescribed-geometry check are in millimetres. Barycentric IDs and sample
areas remain constant as the vertices move. No inertial vertices are added.
"""
from functools import lru_cache
from types import SimpleNamespace
from typing import NamedTuple

import numpy as np

from robot.quadrature import samples, surface
from .transport import dot

# SI penalty of 5e7 N/m³, 4 mm top thickness and 64 mm barrel.
K, SKIN, HALF = .05, 2., 32.


class Sites(NamedTuple):
    ids: np.ndarray
    bary: np.ndarray
    area: np.ndarray

    def points(self, vertices):
        return np.einsum("ij,ijk->ik", self.bary, vertices[self.ids])

    def scatter(self, loads, count):
        """Adjoint of the linear velocity interpolation used at contact."""
        out = np.zeros((count, 3))
        np.add.at(out, self.ids, self.bary[:, :, None]*loads[:, None, :])
        return out


def face_area(x):
    return .5*np.linalg.norm(np.cross(x[:, 1]-x[:, 0], x[:, 2]-x[:, 0]), axis=1)


@lru_cache(maxsize=12)
def gauss(count):
    x, w = np.polynomial.legendre.leggauss(count)
    return .5*(1.+x), .5*w


def projected(chart, pitch, middle, bins, stagger):
    """Split at the middle x coordinate, then integrate each triangular fan.

    At t from the apex to its opposite cross-section, the area element
    integrated across that section is 2 A t dt. Its midpoint integrates
    every affine field across the section. Two longitudinal Gauss points
    per interval preserve each basis function's integral exactly.
    """
    xyz = chart.vertices[chart.triangles]
    order = np.argsort(xyz[:, :, 0], axis=1, kind="stable")
    unit = np.eye(3)[order]
    low, mid, high = np.take_along_axis(xyz[:, :, 0], order, axis=1).T
    if bins < 1 or pitch <= 0. or np.any(high-low < 1.e-10):
        raise ValueError("Need finite chart width and transverse pitch")
    split = (mid-low)/(high-low)
    long_edge = (1.-split[:, None])*unit[:, 0]+split[:, None]*unit[:, 2]
    halfway = .5*(unit[:, 1]+long_edge)
    areas = face_area(xyz)
    nodes, weights = gauss(2)
    parts = []
    for end, fraction in ((0, split), (2, 1.-split)):
        take = fraction > 0.
        if not take.any():
            continue
        apex, base = unit[take, end], halfway[take]
        size = areas[take]*fraction[take]
        center = np.einsum("ij,ij->i", (apex+2.*base)/3., xyz[take, :, 1])
        phase = np.full(len(size), .5)
        if stagger:
            # Depend on chart geometry, never the current pad location or
            # face enumeration. Quantization bounds the narrowest interval.
            turn = .5*(np.sqrt(5.)-1.)
            phase = (np.floor(32.*np.mod(.5+turn*(center-middle)/pitch, 1.))+.5)/32.
        breaks = np.zeros((len(size), bins+2))
        breaks[:, 1:-1] = (np.arange(bins)+phase[:, None])/bins
        breaks[:, -1] = 1.
        span = np.diff(breaks, axis=1)
        t = (breaks[:, :-1, None]+span[:, :, None]*nodes).reshape(len(size), -1)
        dt = (span[:, :, None]*weights).reshape(t.shape)
        bary = apex[:, None, :]+t[:, :, None]*(base-apex)[:, None, :]
        ids = np.repeat(chart.triangles[take], t.shape[1], axis=0)
        area = 2.*size[:, None]*t*dt
        parts.append(Sites(ids, bary.reshape(-1, 3), area.ravel()))
    return join(parts)


def join(parts):
    return Sites(*(np.concatenate(arrays, axis=0) for arrays in zip(*parts, strict=True)))


def contact_sites(sheet, rule="stagger12", first=0, width=.032):
    """Apply a local rule to the leading edge of the final article only.

    Other faces keep the checkpoint's order-two weights including their
    contributions to shared boundary nodes. 'first' indexes the top chart
    in a joined stack. The returned tuple has the checkpoint's layout.
    """
    if rule == "nodes":
        return Sites(*samples(sheet, 2))
    if not 0 <= first < len(sheet.vertices) or width <= 0.:
        raise ValueError("Invalid top chart or focus")
    tri = sheet.triangles
    top = tri >= first
    if np.any(top.any(axis=1) != top.all(axis=1)):
        raise ValueError("Face crosses the article boundary")
    x = sheet.vertices[:, 0]
    edge = x[first:].min()
    ys = np.sort(sheet.vertices[first:, 1][np.abs(x[first:]-edge) <= 1.e-10])
    if len(ys) < 2:
        raise ValueError("Missing leading edge")
    focus = top.all(axis=1) & (x[tri].min(axis=1) < edge+width)

    def subset(mask):
        corners = tri[mask]
        return SimpleNamespace(vertices=sheet.vertices, triangles=corners,
                               area=face_area(sheet.vertices[corners]).sum())

    patch = subset(focus)
    if rule == "orbit12":
        front = Sites(*surface(patch, 2, "orbit"))
    else:
        variants = {f"{kind}{n}": (n//2-1, kind == "stagger")
                    for n in (12, 24, 48) for kind in ("aligned", "stagger")}
        if rule not in variants:
            raise ValueError("Unknown hand rule")
        front = projected(patch, np.median(np.diff(ys)), .5*(ys[0]+ys[-1]), *variants[rule])
    sites = join([front, Sites(*samples(subset(~focus), 2))]) if (~focus).any() else front
    if (np.min(sites.area) <= 0. or not np.isfinite(sites.bary).all() or np.min(sites.bary) < -1.e-14
            or not np.allclose(sites.bary.sum(axis=1), 1., atol=1.e-13, rtol=0.)
            or not np.isclose(sites.area.sum(), sheet.area, rtol=1.e-12, atol=0.)):
        raise ArithmeticError("Invalid contact stencil")
    return sites


class Pressure(NamedTuple):
    load: float
    vector: np.ndarray
    center: np.ndarray


def pressure(points, area, center, axis, radius):
    """Static rest pressure on the rounded distal half including flat endcaps.

    Positions and radius are mm. Material areas are mm². The caller must
    exclude other parts and the rear half using the recorded pad frame.
    """
    p = points-center
    axial = p@axis
    spoke = p-axial[:, None]*axis
    length = np.linalg.norm(spoke, axis=1)
    radial = length-radius
    end = np.maximum(0., np.abs(axial)-HALF)
    if np.any(radial <= 0.):
        raise ValueError("This study requires material exterior to the drum radius")
    d = np.hypot(radial, end)
    live = d < SKIN
    if not live.any():
        return Pressure(0., np.zeros(3), np.zeros(3))
    normals = (spoke[live]*(radial[live]/length[live])[:, None]
               +(np.sign(axial[live])*end[live])[:, None]*axis)/d[live, None]
    load = K*area[live]*(SKIN-d[live])
    total = float(load.sum())
    return Pressure(total, load@normals, load@points[live]/total)


class Clipped:
    """Independent reference on a prescribed, frozen deformed top surface.

    Each triangle is parameterized along rays from a longitudinal apex.
    Clip each ray to the actual infinite-cylinder pressure band first.
    Correct for the finite ends at integration sites. Use undeformed areas.
    """
    def __init__(self, sheet, points):
        tri = sheet.triangles
        x = sheet.vertices[tri, 0]
        order = np.argsort(x, axis=1, kind="stable")
        u = np.take_along_axis(x, order, axis=1)
        # The archived 4 mm triangles have a transverse base. Place the
        # distinct x vertex first. This keeps the rays well conditioned.
        reverse = (u[:, 2]-u[:, 1]) > (u[:, 1]-u[:, 0])
        order[reverse] = order[reverse, ::-1]
        self.vertices = points[np.take_along_axis(tri, order, axis=1)]
        self.area = face_area(sheet.vertices[tri])*1.e6
        self.zmax = points[:, 2].max()
        self.limits = self.vertices[:, :, 0].min(axis=1), self.vertices[:, :, 0].max(axis=1)

    def integrate(self, center, axis, radius, transverse, longitudinal):
        # A possible contact must satisfy both |axial| <= H+h and
        # |radial| <= R+h. Exclude faces outside their common x bounds.
        r = radius+SKIN
        height = max(0., center[2]-self.zmax-abs(axis[2])*(HALF+SKIN))
        extent = np.sqrt(max(0., r*r-height*height))+abs(axis[0])*(HALF+SKIN)+1.e-9
        hit = (self.limits[0] <= center[0]+extent) & (self.limits[1] >= center[0]-extent)
        if height > r+1.e-9 or not hit.any():
            return Pressure(0., np.zeros(3), np.zeros(3))
        apex, left, right = self.vertices[hit].transpose(1, 0, 2)
        ray, wr = gauss(transverse)
        t, wt = gauss(longitudinal)
        slope = (left-apex)[:, None, :]+ray[None, :, None]*(right-left)[:, None, :]
        p = apex-center
        origin = (p-(p@axis)[:, None]*axis)[:, None, :]
        direction = slope-(slope@axis)[:, :, None]*axis
        length_sq = dot(direction, direction)
        if np.min(length_sq) <= 1.e-12:
            raise ArithmeticError("Ray parallel to axis")
        mid = -np.sum(origin*direction, axis=2)/length_sq
        near = origin+mid[:, :, None]*direction
        half = np.sqrt(np.maximum(0., (r*r-dot(near, near))/length_sq))
        lo, hi = np.maximum(0., mid-half), np.minimum(1., mid+half)
        i, j = np.nonzero(hi > lo)
        if not len(i):
            return Pressure(0., np.zeros(3), np.zeros(3))
        span = hi[i, j]-lo[i, j]
        distance = lo[i, j, None]+span[:, None]*t
        xyz = apex[i, None, :]+distance[:, :, None]*slope[i, j, None, :]
        da = 2.*self.area[hit][i]*wr[j]*span
        areas = da[:, None]*distance*wt
        return pressure(xyz.reshape(-1, 3), areas.ravel(), center, axis, radius)
