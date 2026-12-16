"""Independent contact-free thin sheet in SI units.

The scalar 'fx' control re-expresses the continuum and discrete energy
specified by Fable 9824e71 ipn.py. Derivatives here are for static energy.
This module has no time step, damping, contact, friction or solver.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy import sparse

from .material import weights


def dot(a, b):
    return np.einsum("ij,ij->i", a, b)


def interior_edges(tri):
    """Return (p, q, a, b) where p a b and q b a are CCW incident faces."""
    directed = np.vstack([np.roll(tri, k, axis=1) for k in range(3)])
    face = np.tile(np.arange(len(tri)), 3)
    a, b = np.sort(directed[:, :2], axis=1).T
    order = np.lexsort((b, a))
    repeated = np.flatnonzero((np.diff(a[order]) == 0) & (np.diff(b[order]) == 0))
    if np.any(np.diff(repeated) == 1):
        raise ValueError("More than two incident triangles")
    first, second = order[repeated], order[repeated+1]
    if not np.array_equal(directed[first, :2], directed[second, 1::-1]):
        raise ValueError("Inconsistent face orientation")
    hinge = np.column_stack((directed[first, 2], directed[second, 2], directed[first, :2]))
    return hinge, np.column_stack((face[first], face[second]))


@dataclass(frozen=True)
class Sheet:
    uv: np.ndarray
    tri: np.ndarray
    held: np.ndarray
    area: np.ndarray
    lumped: np.ndarray
    derivative: np.ndarray
    hinge: np.ndarray
    incident: np.ndarray
    line: np.ndarray
    length: np.ndarray
    tangent: np.ndarray

    @classmethod
    def build(cls, uv, tri, held=None):
        uv = np.asarray(uv, float)
        tri = np.asarray(tri)
        if (uv.shape != (len(uv), 2) or not np.isfinite(uv).all()
                or tri.shape != (len(tri), 3) or not len(tri)
                or tri.dtype.kind not in "iu" or np.min(tri) < 0 or np.max(tri) >= len(uv)):
            raise ValueError("Invalid sheet mesh")
        held = np.zeros(len(uv), bool) if held is None else np.asarray(held)
        if held.shape != (len(uv),) or held.dtype != bool:
            raise ValueError("Need a fixed-vertex mask")
        d = np.swapaxes(uv[tri[:, 1:]] - uv[tri[:, :1]], 1, 2)
        area = .5 * np.linalg.det(d)
        if np.any(area <= 0.):
            raise ValueError("Need nondegenerate CCW triangles")
        lumped = np.bincount(tri.ravel(), np.repeat(area / 3., 3), minlength=len(uv))
        if np.min(lumped) <= 0.:
            raise ValueError("Unreferenced vertex")
        inverse = np.linalg.inv(d)
        grad = np.concatenate((-inverse.sum(axis=1, keepdims=True), inverse), axis=1)
        hinge, incident = interior_edges(tri)
        p, q, a, b = hinge.T
        line = held[a] & held[b] & (held[p] ^ held[q])
        edge = uv[b] - uv[a]
        length = np.linalg.norm(edge, axis=1)
        return cls(uv, tri, held, area, lumped, grad, hinge, incident, line, length,
                   edge / length[:, None])

    def curvature(self):
        """Map signed angles to (Kuu, Kvv, Kuv) per triangle in m^-1.

        Split each edge's integrated curvature equally between incident
        faces. Give the entire clamp contribution to the exterior face.
        Free edges have no measured turn. See protocol02.md for limits.
        """
        face = self.incident.ravel()
        h = np.repeat(np.arange(len(self.hinge)), 2)
        u, v = self.tangent[h].T
        tensor = np.column_stack((v*v, u*u, -u*v))
        scale = -self.length[h] / (2*self.area[face])
        scale[self.line[h]] *= 2.
        scale[self.held[self.tri[face]].all(axis=1)] = 0.
        rows = (3*face[:, None] + np.arange(3)).ravel()
        return sparse.csr_matrix(((scale[:, None] * tensor).ravel(), (rows, np.repeat(h, 3))),
                                 shape=(3*len(self.tri), len(self.hinge)))

    def stiffness(self, bending, rule):
        """Quadratic form on hinge angles, with rigidities in N m."""
        if min(bending) <= 0 or not np.isfinite(bending).all():
            raise ValueError("Need positive, finite bending rigidities")
        if rule == "tensor":
            bu, bv = bending
            q = self.curvature()
            coeff = self.area[:, None] * [bu, bv, 2*math.sqrt(bu*bv)]
            return (q.T @ sparse.diags(coeff.ravel()) @ q).tocsr()
        horizontal, oblique = weights(bending, rule)
        u, v = np.abs(self.tangent.T)
        b = np.where(v < u * math.tan(math.pi/6), horizontal, oblique)
        k = b * self.length**2 / self.area[self.incident].sum(axis=1)
        k[self.line] *= 2.
        return sparse.diags(k, format="csr", shape=(len(k), len(k)))


def dihedral(x):
    """Signed angles and d(theta)/dx for point rows p, q, a, b."""
    p, q, a, b = np.swapaxes(x, 0, 1)
    e = b-a
    normal = np.stack([np.cross(e, p-a), np.cross(q-a, e)], axis=1)
    n2 = np.sum(normal**2, axis=2)
    l2 = dot(e, e)
    if np.any(n2 <= 1e-30) or np.any(l2 <= 1e-30):
        raise ValueError("Degenerate deformed triangle")
    length = np.sqrt(l2)
    angle = np.arctan2(dot(e, np.cross(normal[:, 0], normal[:, 1])) / length,
                       dot(normal[:, 0], normal[:, 1]))
    gp, gq = np.swapaxes(normal * (-length[:, None] / n2)[:, :, None], 0, 1)
    gb = -(dot(p-a, e)[:, None]*gp + dot(q-a, e)[:, None]*gq) / l2[:, None]
    return angle, np.stack((gp, gq, -gp-gq-gb, gb), axis=1)


def distribute(indices, values, vertex_count):
    out = np.zeros((vertex_count, 3))
    np.add.at(out, indices.ravel(), values.reshape(-1, 3))
    return out


@dataclass(frozen=True)
class State:
    stretch_J: np.ndarray
    shear_J: np.ndarray
    bend_J: np.ndarray
    gravity_J: np.ndarray
    strain: np.ndarray
    angle: np.ndarray
    gradient: np.ndarray
    mass: np.ndarray

    @property
    def terms(self):
        return self.stretch_J, self.shear_J, self.bend_J, self.gravity_J

    @property
    def energy(self):
        return float(sum(t.sum() for t in self.terms))

    @property
    def residual(self):
        return np.linalg.norm(self.gradient, axis=1) / self.mass


def evaluate(sheet, xyz, fabric, stiffness, gravity=(0., 0., -9.81), c12=0.):
    """StVK triangle membrane and signed dihedral bending with rest weights."""
    xyz = np.asarray(xyz, float)
    if xyz.shape != (len(sheet.uv), 3) or not np.isfinite(xyz).all():
        raise ValueError("Missing or nonfinite vertex")
    c11, c22 = fabric.tensile
    if (min(c11, c22, fabric.shear, fabric.density) <= 0 or c12**2 >= c11*c22
            or not np.isfinite([c11, c22, fabric.shear, fabric.density, c12]).all()):
        raise ValueError("Nonphysical membrane constants")
    tri = sheet.tri
    edges = xyz[tri[:, 1:]] - xyz[tri[:, :1]]
    f = np.swapaxes(edges, 1, 2) @ sheet.derivative[:, 1:]
    c = np.swapaxes(f, 1, 2) @ f
    strain = np.sqrt(np.maximum(np.linalg.eigvalsh(c), 0.)) - 1.
    eu, ev, gamma = .5*(c[:, 0, 0]-1.), .5*(c[:, 1, 1]-1.), c[:, 0, 1]
    stress = np.empty_like(c)
    stress[:, 0, 0] = c11*eu + c12*ev
    stress[:, 1, 1] = c12*eu + c22*ev
    stress[:, 0, 1] = stress[:, 1, 0] = fabric.shear * gamma
    stretch = .5 * sheet.area * (eu*stress[:, 0, 0] + ev*stress[:, 1, 1])
    shear = .5 * sheet.area * gamma * stress[:, 0, 1]
    grad_face = sheet.derivative @ stress @ np.swapaxes(f, 1, 2)
    grad = distribute(tri, sheet.area[:, None, None] * grad_face, len(xyz))
    angle, jacobian = dihedral(xyz[sheet.hinge])
    torque = stiffness @ angle
    grad += distribute(sheet.hinge, torque[:, None, None]*jacobian, len(xyz))
    mass = fabric.density * sheet.lumped
    load = mass[:, None] * np.asarray(gravity)
    return State(stretch, shear, .5*angle*torque, -dot(xyz, load), strain, angle,
                 grad - load, mass)
