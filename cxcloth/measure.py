"""Read-only geometric measurements in material coordinates, independent of Warp."""
import numpy as np
from scipy.spatial import Delaunay

CLAMP, SAMPLE = 0.09, 0.15


def discs(h):
    """Reconstruct the corrected fxcloth02 lattice to index its archived xyz.

    Geometry and ordering follow drape.disc_mesh at 9824e71. The two rings
    are appended after the interior, in the order outer, inner.
    """
    span = int(np.ceil(2.4 * SAMPLE / h)) + 4
    ab = np.arange(-span, span + 1)
    a, b = np.repeat(ab, len(ab)), np.tile(ab, len(ab))
    pts = np.stack([(a + b * 0.5) * h, b * np.sqrt(3) / 2 * h], axis=1) + h / 4
    radii = np.hypot(*pts.T)
    keep = (radii < SAMPLE - h/2) & (np.abs(radii - CLAMP) > h/2)
    points = [pts[keep]]
    for radius in (SAMPLE, CLAMP):
        n = round(2 * np.pi * radius / h)
        angle = (np.arange(n) + 0.5) * 2 * np.pi / n
        points.append(radius * np.column_stack((np.cos(angle), np.sin(angle))))
    uv = np.vstack(points)
    tri = Delaunay(uv).simplices
    a, b, c = uv[tri].transpose(1, 0, 2)
    area = ((b[:, 0]-a[:, 0]) * (c[:, 1]-a[:, 1]) - (b[:, 1]-a[:, 1]) * (c[:, 0]-a[:, 0])) / 2
    if not (area > 1e-4 * h**2).all():
        raise ValueError("Unexpected degenerate or reversed triangle")
    return uv, tri


def shadow(xyz, triangles, step=0.0001):
    """Projected union in m². Integrate merged intervals on horizontal scanlines.

    Intersections are continuous along x. Each triangle spans two y ranges.
    A horizontal edge contributes no height. Shared edges are half-open in y.
    """
    if step <= 0 or not np.isfinite(step):
        raise ValueError("Scanline spacing must be positive and finite")
    pts = np.asarray(xyz, float)[:, :2]
    if not np.isfinite(pts).all():
        raise ValueError("Invalid projected position")
    if not len(triangles):
        return 0.
    tri = np.asarray(triangles)
    v = np.take_along_axis(tri, np.argsort(pts[tri, 1], axis=1), axis=1)
    a, b, c = pts[v].transpose(1, 0, 2)
    line = np.ceil(pts[:, 1] / step - 0.5).astype(np.int64)
    blocks = []
    for p, q, j in ((a, b, 0), (b, c, 1)):
        count = line[v[:, j+1]] - line[v[:, j]]
        rows = np.repeat(np.arange(len(v)), count)
        if not len(rows):
            continue
        offset = line[v[:, j]] - (np.cumsum(count) - count)
        iy = np.arange(len(rows)) + offset[rows]
        y = (iy + 0.5) * step

        def x_at(start, end):
            u = start[rows]
            slope = end[rows] - u
            return u[:, 0] + slope[:, 0] * ((y - u[:, 1]) / slope[:, 1])

        x0, x1 = x_at(a, c), x_at(p, q)
        # Translate scanlines into disjoint intervals on a *single* axis.
        sep = (iy - line.min()) * (1. + np.ptp(pts[:, 0]))
        blocks.append(np.stack((np.minimum(x0, x1) + sep, np.maximum(x0, x1) + sep)))
    if not blocks:
        return 0.
    left, right = np.hstack(blocks)
    order = np.argsort(left)
    left, right = left[order], right[order]
    covered = np.maximum.accumulate(right)
    left[1:] = np.maximum(left[1:], covered[:-1])
    return float(step * np.maximum(0., right - left).sum())


def drape(xyz, tri, step=0.0001):
    area = shadow(xyz, tri, step)
    return (area / np.pi - CLAMP**2) / (SAMPLE**2 - CLAMP**2)


def hang_difference(a, b):
    """RMS Euclidean displacement of matched 10 mm material samples."""
    if a.shape != (1271, 3) or b.shape != a.shape or not np.isfinite([a, b]).all():
        raise ValueError("Need both 31 × 41 material grids, in order")
    delta = (b - a).reshape(31, 41, 3) * 1000.
    d2 = np.square(delta).sum(axis=-1)
    row = int(np.argmax(d2.mean(axis=0)))
    return {
        "rms_mm": float(np.sqrt(d2.mean())),
        "max_mm": float(np.sqrt(d2.max())),
        "rms_xz_mm": float(np.sqrt(np.mean(delta[:, :, 0]**2 + delta[:, :, 2]**2))),
        "rms_y_mm": float(np.sqrt(np.mean(delta[:, :, 1]**2))),
        "rms_by_quarter_mm": [float(np.sqrt(band.mean())) for band in np.split(d2, [10, 20, 30], axis=1)],
        "largest_rms_row_mm": row * 10,
    }
