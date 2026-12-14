"""Independent self-intersection and layer-order audit (numpy + scipy, float64, CPU).

Deliberately shares no code with any solver: it reads vertex positions and triangle indices
only.  Two triangles that share no vertex intersect iff an edge of one crosses the interior of
the other, so the audit tests every unique mesh edge against every triangle that does not
contain either endpoint.

  broad phase   cKDTree of triangle centroids against edge midpoints within
                (longest half edge + largest centroid-to-vertex distance): conservative.
  narrow phase  exact-sign segment/triangle test from five orient3d determinants (float64).
                Touching (a zero determinant) is not counted as a crossing.

`intersections` returns the number of crossing (edge, triangle) pairs; zero means the surface is
free of triangle-triangle intersections between non-adjacent triangles.  Adjacent triangles
(sharing a vertex) can only intersect by folding flat onto each other, which is reported
separately by `folded_hinges` (dihedral beyond a threshold).
"""
import numpy as np


def unique_edges(tris):
    t = np.asarray(tris, np.int64)
    e = np.concatenate((t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]))
    e.sort(axis=1)
    return np.unique(e, axis=0)


def _orient(a, b, c, d):
    return np.einsum("ij,ij->i", np.cross(b - a, c - a), d - a)


class Exploded(RuntimeError):
    """The mesh has too many grossly stretched elements for a meaningful (or affordable) audit."""


def _candidates(x, tris, edges, pad=0., oversize=4., max_oversized=400, max_pairs=60_000_000):
    """Candidate (edge, triangle) index pairs.  The kd-tree radius is taken from the ordinary
    elements; elements more than `oversize` times the median size are paired with everything
    (a single stretched element must not turn the broad phase into all pairs: that once used
    more than 20 GB).  Raises Exploded when there are too many of them or too many candidates."""
    from scipy.spatial import cKDTree
    if not np.isfinite(x).all():
        raise Exploded("non-finite positions")
    tc = x[tris].mean(1)
    tr = np.linalg.norm(x[tris] - tc[:, None], axis=2).max(1)
    em = .5 * (x[edges[:, 0]] + x[edges[:, 1]])
    er = .5 * np.linalg.norm(x[edges[:, 0]] - x[edges[:, 1]], axis=1)
    big_t = np.nonzero(tr > oversize * np.median(tr))[0]
    big_e = np.nonzero(er > oversize * np.median(er))[0]
    if len(big_t) + len(big_e) > max_oversized:
        raise Exploded("%d triangles and %d edges are more than %g times the median size"
                       % (len(big_t), len(big_e), oversize))
    ok_t, ok_e = np.ones(len(tris), bool), np.ones(len(edges), bool)
    ok_t[big_t] = False
    ok_e[big_e] = False
    it, ie = np.nonzero(ok_t)[0], np.nonzero(ok_e)[0]
    radius = tr[it].max() + er[ie].max() + pad
    tree_e, tree_t = cKDTree(em[ie]), cKDTree(tc[it])
    n = tree_e.count_neighbors(tree_t, radius)
    if n > max_pairs:
        raise Exploded("%d candidate pairs" % n)
    pairs = tree_e.sparse_distance_matrix(tree_t, radius, output_type="ndarray")
    ei, ti = [ie[pairs["i"]]], [it[pairs["j"]]]
    for t in big_t:                      # oversized triangle against every edge
        ei.append(np.arange(len(edges)))
        ti.append(np.full(len(edges), t))
    for e in big_e:                      # oversized edge against every ordinary triangle
        ei.append(np.full(len(it), e))
        ti.append(it)
    return np.concatenate(ei).astype(np.int64), np.concatenate(ti).astype(np.int64)


def intersections(x, tris, pairs=False, chunk=1_500_000):
    """Number of (edge, triangle) crossings between non-adjacent primitives.

    With pairs=True also returns the (edge vertex pair, triangle id) rows that cross.
    """
    x = np.asarray(x, np.float64)
    tris = np.asarray(tris, np.int64)
    edges = unique_edges(tris)
    ei, ti = _candidates(x, tris, edges)
    count, found = 0, []
    for s in range(0, len(ei), chunk):
        e, t = edges[ei[s:s + chunk]], tris[ti[s:s + chunk]]
        apart = ((e[:, :1] != t).all(1)) & ((e[:, 1:] != t).all(1))
        e, t = e[apart], t[apart]
        p, q = x[e[:, 0]], x[e[:, 1]]
        a, b, c = x[t[:, 0]], x[t[:, 1]], x[t[:, 2]]
        dp, dq = _orient(a, b, c, p), _orient(a, b, c, q)
        straddle = dp * dq < 0.
        if not straddle.any():
            continue
        p, q, a, b, c = (v[straddle] for v in (p, q, a, b, c))
        s1, s2, s3 = _orient(p, q, a, b), _orient(p, q, b, c), _orient(p, q, c, a)
        hit = ((s1 > 0.) & (s2 > 0.) & (s3 > 0.)) | ((s1 < 0.) & (s2 < 0.) & (s3 < 0.))
        count += int(hit.sum())
        if pairs and hit.any():
            found.append(np.concatenate((e[straddle][hit], ti[s:s + chunk][apart][straddle][hit][:, None]), 1))
    if pairs:
        return count, (np.concatenate(found) if found else np.zeros((0, 3), np.int64))
    return count


def folded_hinges(x, tris, limit=3.0):
    """Number of interior hinges whose |dihedral| exceeds `limit` rad (adjacent triangles folded
    nearly flat onto each other: the adjacent-pair analogue of an intersection)."""
    from .mesh import edge_table, dihedral
    e = edge_table(tris)
    return int((np.abs(dihedral(np.asarray(x, np.float64), e)) > limit).sum())


def min_gap(x, tris, labels):
    """Smallest vertex-to-triangle distance between primitives of different labels (per-vertex
    labels).  Slow reference implementation for stacks of a few thousand vertices."""
    from scipy.spatial import cKDTree
    x = np.asarray(x, np.float64)
    tris = np.asarray(tris, np.int64)
    tc = x[tris].mean(1)
    tr = np.linalg.norm(x[tris] - tc[:, None], axis=2).max()
    d, j = cKDTree(tc).query(x, k=min(24, len(tris)), distance_upper_bound=4. * tr)
    best = np.inf
    for col in range(d.shape[1]):
        ok = np.isfinite(d[:, col])
        v = np.nonzero(ok)[0]
        t = tris[j[ok, col]]
        other = labels[v] != labels[t[:, 0]]
        if not other.any():
            continue
        v, t = v[other], t[other]
        best = min(best, float(point_triangle_distance(x[v], x[t[:, 0]], x[t[:, 1]], x[t[:, 2]]).min()))
    return best


def point_triangle_distance(p, a, b, c):
    """Vectorised closest distance from points p to triangles (a, b, c) (Ericson 5.1.5)."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = p - b
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = p - c
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    out = np.empty((len(p), 3))
    done = np.zeros(len(p), bool)

    def put(mask, val):
        m = mask & ~done
        out[m] = val[m]
        done[m] = True
    put((d1 <= 0.) & (d2 <= 0.), a)
    put((d3 >= 0.) & (d4 <= d3), b)
    with np.errstate(divide="ignore", invalid="ignore"):
        put((vc <= 0.) & (d1 >= 0.) & (d3 <= 0.), a + (d1 / (d1 - d3))[:, None] * ab)
        put((d6 >= 0.) & (d5 <= d6), c)
        put((vb <= 0.) & (d2 >= 0.) & (d6 <= 0.), a + (d2 / (d2 - d6))[:, None] * ac)
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        put((va <= 0.) & ((d4 - d3) >= 0.) & ((d5 - d6) >= 0.), b + w[:, None] * (c - b))
        den = 1. / (va + vb + vc)
        put(np.ones(len(p), bool), a + (vb * den)[:, None] * ab + (vc * den)[:, None] * ac)
    return np.linalg.norm(p - out, axis=1)


def vertical_hits(x, tris, xy):
    """Triangles pierced by the vertical line through each query point.

    Returns (query index, triangle index, z) arrays sorted by query then by z (bottom first).
    """
    from scipy.spatial import cKDTree
    x = np.asarray(x, np.float64)
    tris = np.asarray(tris, np.int64)
    xy = np.asarray(xy, np.float64)
    c2 = x[tris][:, :, :2].mean(1)
    r = np.linalg.norm(x[tris][:, :, :2] - c2[:, None], axis=2).max()
    pairs = cKDTree(xy).sparse_distance_matrix(cKDTree(c2), r * 1.0001, output_type="ndarray")
    qi, ti = pairs["i"].astype(np.int64), pairs["j"].astype(np.int64)
    a, b, c = (x[tris[ti, k]] for k in range(3))
    p = xy[qi]
    v0, v1, v2 = b[:, :2] - a[:, :2], c[:, :2] - a[:, :2], p - a[:, :2]
    den = v0[:, 0] * v1[:, 1] - v0[:, 1] * v1[:, 0]
    ok = np.abs(den) > 1e-18
    den = np.where(ok, den, 1.)
    u = (v2[:, 0] * v1[:, 1] - v2[:, 1] * v1[:, 0]) / den
    v = (v0[:, 0] * v2[:, 1] - v0[:, 1] * v2[:, 0]) / den
    inside = ok & (u >= 0.) & (v >= 0.) & (u + v <= 1.)
    z = a[:, 2] + u * (b[:, 2] - a[:, 2]) + v * (c[:, 2] - a[:, 2])
    qi, ti, z = qi[inside], ti[inside], z[inside]
    order = np.lexsort((z, qi))
    return qi[order], ti[order], z[order]


def layer_order(x, tris, tri_label, xy, expected):
    """Check that along each vertical probe the sequence of triangle labels (bottom to top)
    equals `expected`.  Returns dict(probes, ok, wrong_count, wrong_order, first_bad)."""
    qi, ti, z = vertical_hits(x, tris, xy)
    lab = np.asarray(tri_label)[ti]
    expected = list(expected)
    ok = wrong_count = wrong_order = 0
    first = None
    bounds = np.searchsorted(qi, np.arange(len(xy) + 1))
    for k in range(len(xy)):
        seq = lab[bounds[k]:bounds[k + 1]].tolist()
        if seq == expected:
            ok += 1
        else:
            if len(seq) != len(expected):
                wrong_count += 1
            else:
                wrong_order += 1
            if first is None:
                first = dict(xy=[float(v) for v in xy[k]], labels=seq,
                             z=[float(v) for v in z[bounds[k]:bounds[k + 1]]])
    return dict(probes=len(xy), ok=ok, wrong_count=wrong_count, wrong_order=wrong_order,
                first_bad=first)


def facing_order(x, tris, xy):
    """Side audit for ONE sheet folded on a table: along every vertical probe the hit triangles,
    bottom to top, must alternate up-facing, down-facing, up-facing ... starting with up-facing
    (the sheet starts flat with all normals up).  A pass-through of one layer through another
    breaks the alternation even when no edge currently crosses a triangle.  Independent of where
    the crease sits in the material, so it stays valid when the fold rolls or slides.
    Returns dict(probes, by_hits, layered, ok, violations, first_bad)."""
    qi, ti, z = vertical_hits(x, tris, xy)
    t = np.asarray(tris)[ti]
    nz = np.cross(x[t[:, 1]] - x[t[:, 0]], x[t[:, 2]] - x[t[:, 0]])[:, 2]
    sign = np.where(nz >= 0., 1, -1)
    bounds = np.searchsorted(qi, np.arange(len(xy) + 1))
    by_hits, ok, bad, layered, first = {}, 0, 0, 0, None
    for k in range(len(xy)):
        seq = sign[bounds[k]:bounds[k + 1]].tolist()
        by_hits[len(seq)] = by_hits.get(len(seq), 0) + 1
        if len(seq) < 2:
            continue
        layered += 1
        want = [1 if i % 2 == 0 else -1 for i in range(len(seq))]
        if seq == want:
            ok += 1
        else:
            bad += 1
            if first is None:
                first = dict(xy=[float(v) for v in xy[k]], facing=seq,
                             z=[float(v) for v in z[bounds[k]:bounds[k + 1]]])
    return dict(probes=len(xy), by_hits={str(k): v for k, v in sorted(by_hits.items())},
                layered=layered, ok=ok, violations=bad, first_bad=first)
