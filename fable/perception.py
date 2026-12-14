"""Planning under perception: what the Fable planner does differently when the room description
is an estimate from one depth frame (used by ``fable.sight`` in the camera modes only).

Three independent options, all off by default (``fable.sight`` then hands the bare estimate to
the planner):

``margin``   metres added to every clearance requirement against geometry that comes from the
             estimate (fixed room and article of the planning copy); ``"measured"`` uses the
             per-kind table ``MEASURED`` of estimate errors on the 75 development frames.
``cloud``    the planned motion is also checked against the raw depth frame (``Field``):
             returns that the estimated model does not explain are obstacles, the space behind
             them is not free, and space outside the view is not free next to them. The check
             is part of the planner's clearance query (so the search avoids such geometry) and
             is repeated on the finished program as a veto.
``assume``   controller settings from category assumptions (``assume``): friction and mass are
             never observed, so the squeeze is sized for the slickest and heaviest article of
             the category given its *measured* size.

Nothing here reads the true room. Every quantity comes from the depth frame, the camera
calibration, the robot's own model, or a declared constant.
"""
import inspect
import time

import mujoco as mj
import numpy as np
from scipy import ndimage

from robot.home_layout import DIMS

from . import g7
from .world import GROUND, World

# Estimate errors over the 75 development frames (fxsight02; |error|, mm): article position in
# the plane <= 4.2, support height <= 1.1 (cupboard bar 4.8), width <= 4.5, see notes/sight.md.
UNCERTAINTY = dict(xy=.0042, z=.0011, size=.0045)
# Margin per kind of estimated geometry, the largest error of the quantity that places it on the
# 75 development frames (option ``margin: "measured"``): support and rim heights 1.14 and 0.66 mm,
# neighbour position 5.11 mm, back wall 3.05 mm, everything else the article position 4.21 mm.
MEASURED = dict(support=.0012, neighbor=.0051, wall=.0031, other=.0042)
SUPPORTS = ("surface", "draining_board", "basin", "lip_", "basket_", "tine", "wire")


def margin_of(pair, table):
    """Margin of a room-clearance witness (a pair of geom names) by the kind of estimated geometry."""
    names = [n for n in (pair or ()) if isinstance(n, str)]
    if not names:
        return 0.
    if any(n.startswith("neighbor") for n in names):
        return table["neighbor"]
    if any(n.startswith(SUPPORTS) for n in names):
        return table["support"]
    if "back_wall" in names:
        return table["wall"]
    return table["other"]
# Declared category assumptions for quantities a depth frame cannot give.
SLICK = .25           # lowest pad-to-article friction planned for (glazed, wet or plastic ware)
HEAVY = 1.30          # mass relative to the nominal article scaled by its measured footprint


def assume(d):
    """Estimate with friction and mass replaced by declared worst cases of the category.

    Mass: nominal article mass times the measured footprint scale squared times ``HEAVY``.
    Friction: ``SLICK``. Both only raise the squeeze the planner asks for."""
    k = d["item"]
    nominal = DIMS[k]
    scale = max(1., float(d["dims"][0]) / nominal[0])
    out = dict(d, mu=SLICK, material="assumed-slick")
    out["dims"] = [*d["dims"][:3], nominal[3] * scale * scale * HEAVY]
    return out


def unexplained_near_article(world, camera, image, radius=.12, slack=.005):
    """Number of returns around the estimated article that the planning copy does not explain."""
    m, v = world.m, world.v
    world.set()
    pts = camera.cloud(image)
    centre, _ = world.article_pose()
    d = world.d
    top = d["dims"][2] if not world.furniture else .2
    near = (np.hypot(pts[:, 0] - centre[0], pts[:, 1] - centre[1]) < radius) & (pts[:, 2] > centre[2] + .006) & (
        pts[:, 2] < centre[2] + top + .02)
    pts = pts[near]
    if not len(pts):
        return 0
    depth = (pts - np.asarray(camera.eye)) @ camera.axes[2]
    tolerance = 5. * (.0012 * (.5 + .5 * depth ** 2)) + slack
    return int((distance_to_geoms(m, v, pts, range(m.ngeom)) > tolerance).sum())


def resolve_handle(case_for_planner, d, camera, image):
    """Handle side of the mug from the frame.

    The estimate carries the category's standard article, whose handle is on +X at the measured
    yaw; a different mug can have it on the other side at the same yaw (the changed item of the
    benchmark does). Both sides are compiled and the one that leaves fewer returns unexplained
    around the article is kept. Uses the frame only. Returns the estimate and the two counts."""
    from .world import settings
    counts = []
    rooms = [d, dict(d, yaw=float(d["yaw"] + (np.pi if d["yaw"] <= 0. else -np.pi)))]
    for room in rooms:
        counts.append(unexplained_near_article(World(settings(case_for_planner, room)), camera, image))
    return rooms[int(np.argmin(counts))], counts


# --- distances from points to the primitives of a compiled model -----------------------------
def distance_to_geoms(model, data, points, geoms):
    """Smallest signed distance (m) from each point to the listed geoms (box, cylinder, capsule,
    sphere, ellipsoid as its bounding box, plane)."""
    best = np.full(len(points), np.inf)
    for g in geoms:
        kind = int(model.geom_type[g])
        size = model.geom_size[g]
        local = (points - data.geom_xpos[g]) @ data.geom_xmat[g].reshape(3, 3)
        if kind == int(mj.mjtGeom.mjGEOM_PLANE):
            dist = local[:, 2]
        elif kind == int(mj.mjtGeom.mjGEOM_SPHERE):
            dist = np.linalg.norm(local, axis=1) - size[0]
        elif kind == int(mj.mjtGeom.mjGEOM_CAPSULE):
            axial = np.clip(local[:, 2], -size[1], size[1])
            dist = np.sqrt(local[:, 0] ** 2 + local[:, 1] ** 2 + (local[:, 2] - axial) ** 2) - size[0]
        elif kind == int(mj.mjtGeom.mjGEOM_CYLINDER):
            radial = np.hypot(local[:, 0], local[:, 1]) - size[0]
            axial = np.abs(local[:, 2]) - size[1]
            dist = np.minimum(np.maximum(radial, axial), 0.) + np.hypot(np.maximum(radial, 0.), np.maximum(axial, 0.))
        else:
            q = np.abs(local) - size[:3]
            dist = np.minimum(q.max(axis=1), 0.) + np.linalg.norm(np.maximum(q, 0.), axis=1)
        np.minimum(best, dist, out=best)
    return best


def surface_samples(model, g, spacing):
    """Points on the surface of geom ``g`` in its own frame, about ``spacing`` apart."""
    kind = int(model.geom_type[g])
    size = model.geom_size[g]

    def span(half):
        n = max(2, int(np.ceil(2. * half / spacing)) + 1)
        return np.linspace(-half, half, n)

    if kind == int(mj.mjtGeom.mjGEOM_SPHERE):
        n = max(12, int(4. * np.pi * size[0] ** 2 / spacing ** 2))
        i = np.arange(n) + .5
        phi = np.arccos(1. - 2. * i / n)
        theta = np.pi * (1. + 5. ** .5) * i
        return size[0] * np.c_[np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)]
    if kind in (int(mj.mjtGeom.mjGEOM_CAPSULE), int(mj.mjtGeom.mjGEOM_CYLINDER)):
        r, h = size[0], size[1]
        ring = np.linspace(0., 2. * np.pi, max(6, int(np.ceil(2. * np.pi * r / spacing))), endpoint=False)
        pts = [np.c_[r * np.cos(ring), r * np.sin(ring), np.full(len(ring), z)] for z in span(h)]
        for z in (-h, h):
            if kind == int(mj.mjtGeom.mjGEOM_CAPSULE):
                pts.append(np.array([[0., 0., z + np.sign(z) * r]]))
                pts.append(np.c_[.7 * r * np.cos(ring), .7 * r * np.sin(ring), np.full(len(ring), z + np.sign(z) * .7 * r)])
            else:
                pts.append(np.array([[0., 0., z]]))
                if r > spacing:
                    pts.append(np.c_[.5 * r * np.cos(ring), .5 * r * np.sin(ring), np.full(len(ring), z)])
        return np.concatenate(pts)
    a, b, c = size[:3]
    pts = []
    for axis, (u, v, w) in enumerate(((b, c, a), (a, c, b), (a, b, c))):
        gu, gv = np.meshgrid(span(u), span(v), indexing="ij")
        for sign in (-1., 1.):
            face = np.empty((gu.size, 3))
            others = [i for i in range(3) if i != axis]
            face[:, axis] = sign * w
            face[:, others[0]] = gu.ravel()
            face[:, others[1]] = gv.ravel()
            pts.append(face)
    return np.unique(np.round(np.concatenate(pts), 6), axis=0)


class Field:
    """Obstacle distance field from one depth frame and the estimated planning model.

    Rules (declared; none uses the true room):

    1. A return is *explained* when it lies within ``5 sigma(range) + slack`` of the estimated
       room model (fixed room, article, floor) or of the robot's own model at the pose of the
       frame. The planner's own clearance logic covers explained geometry.
    2. Every other return (in groups of at least ``cluster`` pixels) is an obstacle, and so is
       all space behind it along its ray: an unexplained surface has unknown depth.
    3. The camera is *blind* outside the image and behind the robot's own body (including the
       rays on which the body is nearer than the sensor's minimum range and returns nothing).
       An unexplained surface that runs into a blind
       region is presumed to go on for ``extend`` in its own plane. The rest of the blind
       space is *assumed* free; ``unseen`` reports how much of a motion relies on that.
    4. Space behind returns explained by the estimated room follows that model (the far side
       of the article, the inside of the furniture).
    5. ``clear_no_return``: any other ray without a return is taken as free up to the sensor's
       range, even where the estimated room expected a surface. True of the benchmark's sensor; a
       real sensor needs a confidence channel to tell "far" from "failed". Without the option
       such rays are blind.

    Distances near seen surfaces are measured to the raw returns (minus two sigma of range
    noise); the voxel grid carries only the space behind them and the continued surfaces.
    """

    def __init__(self, camera, image, world, voxel=.010, extend=.50, cluster=4, slack=.005,
                 bounds=((-.45, 1.65), (-1.0, 1.0), (0., 1.85)), max_range=3., clear_no_return=True):
        t0 = time.perf_counter()
        self.voxel = voxel
        self.origin = np.array([b[0] for b in bounds])
        self.shape = tuple(int(round((b[1] - b[0]) / voxel)) for b in bounds)
        m, v = world.m, world.v
        world.set()
        depth = np.asarray(image, dtype=float) * .001
        valid = np.asarray(image) > 0
        height, width = valid.shape
        rays = camera.rays.reshape(height, width, 3)
        eye = np.asarray(camera.eye)
        pts = eye + rays[valid] * depth[valid][:, None]
        tolerance = 5. * (.0012 * (.5 + .5 * depth[valid] ** 2)) + slack
        robot_ids = np.flatnonzero(world.robot)
        by_room = distance_to_geoms(m, v, pts, np.flatnonzero(~world.robot)) <= tolerance
        by_robot = ~by_room & (distance_to_geoms(m, v, pts, robot_ids) <= tolerance)
        odd = np.zeros(valid.shape, bool)
        odd[valid] = ~by_room & ~by_robot
        # Isolated pixels are noise; a real surface covers several.
        odd &= ndimage.uniform_filter(odd.astype(np.float32), 5) * 25. >= cluster - .5
        blind = np.zeros(valid.shape, bool)
        blind[valid] = by_robot
        # Rays without a return: a lone dropout takes its nearest neighbour; for the others the
        # robot's own model and the estimated room say whether a return was due.
        near = ndimage.minimum_filter(np.where(valid, depth, np.inf), 3)
        lone = ~valid & np.isfinite(near)
        rest = ~valid & ~lone
        filled = np.where(valid, depth, np.where(lone, near, 0.))
        if rest.any():
            vec = rays[rest] / np.linalg.norm(rays[rest], axis=1, keepdims=True)
            hit = np.full(len(vec), -1, np.int32)
            far = np.zeros(len(vec))
            extra = (None,) if mj.mj_version() >= 4001000 else ()
            mj.mj_multiRay(m, v, eye, np.ascontiguousarray(vec).ravel(), None, 1, -1, hit, far, *extra, len(vec),
                           max_range + .3)
            # Only the robot's own body can hide a return here: where the estimated room put a
            # surface and the sensor saw none within range, the estimate is wrong, not the sensor.
            due = (hit >= 0) & world.robot[np.maximum(hit, 0)]
            lost = np.zeros(valid.shape, bool)
            lost[rest] = due | (not clear_no_return)
            blind |= lost
            filled[rest & ~lost] = max_range
        blind |= lone & ndimage.maximum_filter(blind, 3)
        self.pixels = int(odd.sum())
        self.blind_px = int(blind.sum())
        grid = np.zeros(self.shape, bool)          # space behind unexplained returns and continued surfaces
        occupied = np.zeros(self.shape, bool)      # voxels that hold an unexplained return
        self.tree = None
        if self.pixels:
            noise = 2. * (.0012 * (.5 + .5 * depth[odd] ** 2))
            ray = rays[odd]
            raw = eye + ray * depth[odd][:, None]
            self._mark(occupied, raw)
            self._mark(occupied, eye + ray * (depth[odd] - noise)[:, None])
            from scipy.spatial import cKDTree
            self.tree = cKDTree(raw)
            self.noise = noise
            # Strictly behind the surface, so that no voxel centre lies in front of it.
            start = depth[odd] + .87 * voxel
            reach = np.linalg.norm(np.array([b[1] - b[0] for b in bounds]))
            for step in np.arange(0., reach, .5 * voxel):
                inside = self._mark(grid, eye + ray * (start + step)[:, None])
                if not inside and step > .3:
                    break
        # Which voxels the camera has seen through (or onto), and which lie on rays that end
        # on geometry the estimated room explains.
        seen = np.zeros(self.shape, bool)
        modelled = np.zeros(self.shape, bool)
        ordinary = (filled > 0.) & ~odd & ~blind
        axes = camera.axes
        ys = self.origin[1] + (np.arange(self.shape[1]) + .5) * voxel
        zs = self.origin[2] + (np.arange(self.shape[2]) + .5) * voxel
        yz = np.stack(np.meshgrid(ys, zs, indexing="ij"), axis=-1).reshape(-1, 2)
        plane = (self.shape[1], self.shape[2])
        for i in range(self.shape[0]):
            x = self.origin[0] + (i + .5) * voxel
            cam = (np.c_[np.full(len(yz), x), yz] - eye) @ axes.T
            z = cam[:, 2]
            ok = z > .28
            safe = np.where(ok, z, 1.)
            u = np.floor(camera.f * cam[:, 0] / safe + .5 * width).astype(int)
            w_ = np.floor(camera.f * cam[:, 1] / safe + .5 * height).astype(int)
            ok &= (u >= 0) & (u < width) & (w_ >= 0) & (w_ < height)
            measured = np.zeros(len(yz))
            measured[ok] = filled[w_[ok], u[ok]]
            sure = np.zeros(len(yz), bool)
            sure[ok] = ~blind[w_[ok], u[ok]]
            known = np.zeros(len(yz), bool)
            known[ok] = ordinary[w_[ok], u[ok]]
            seen[i] = (ok & sure & (measured > 0.) & (z <= measured + .5 * voxel)).reshape(plane)
            modelled[i] = (ok & known).reshape(plane)
        self.seen = seen
        if occupied.any() and extend > 0.:
            more = self._continued(camera, pts, valid, odd, blind, extend) & ~seen & ~modelled
            # The robot stands where it stands: a continued surface cannot pass through it.
            own = np.zeros(self.shape, bool)
            for g in robot_ids:
                self._mark(own, surface_samples(m, g, .8 * voxel) @ v.geom_xmat[g].reshape(3, 3).T + v.geom_xpos[g])
            grid |= more & ~ndimage.binary_dilation(own, iterations=3)
        self.blocked = grid | occupied
        self.voxels = int(self.blocked.sum())
        # ``rough``: every blocked voxel, used to find the samples worth measuring exactly.
        # ``dist``: only the space behind and the continued surfaces (voxel resolution).
        self.rough = self.dist = None
        if self.voxels:
            self.rough = (ndimage.distance_transform_edt(~self.blocked) * voxel).astype(np.float32)
            self.dist = ((ndimage.distance_transform_edt(~grid) * voxel).astype(np.float32) if grid.any()
                         else np.full(self.shape, .25, np.float32))
        self.build_s = round(time.perf_counter() - t0, 2)
        # Robot (and article) surface samples in geom frames, concatenated.
        self.world = world
        owner, local, moving = [], [], []
        for g in range(m.ngeom):
            name = world.names[g]
            if name in GROUND or not (world.robot[g] or world.article[g]) or m.geom_contype[g] == 0:
                continue
            large = name[1:] in ("block", "ballast") or name in ("box", "leftmast", "rightmast", "cross_tie")
            pts = surface_samples(m, g, .030 if large else .016 if name[1:] in ("upper", "fore") else .012)
            owner.append(np.full(len(pts), g))
            local.append(pts)
        self.owner = np.concatenate(owner)
        self.local = np.concatenate(local)
        self.is_robot = world.robot[self.owner]
        self.is_arm = self.is_robot & np.array([world.names[g][:1] in "ab" and world.names[g] != "box"
                                                for g in self.owner])
        self.count = int(self.is_robot.sum())

    def _mark(self, grid, points):
        index = np.floor((points - self.origin) / self.voxel).astype(int)
        ok = np.all((index >= 0) & (index < np.array(self.shape)), axis=1)
        index = index[ok]
        grid[index[:, 0], index[:, 1], index[:, 2]] = True
        return int(ok.sum())

    def _continued(self, camera, pts, valid, odd, blind, extend, band=8):
        """Voxels where an unexplained surface that runs into a blind region would be if it went
        on for ``extend``: every unexplained return within ``band`` pixels of the image edge or
        of blind pixels is extruded in its local tangent plane, in the direction that leads
        into the blind region (straight across the image when the patch has no usable normal)."""
        height, width = valid.shape
        pmap = np.full((height, width, 3), np.nan)
        pmap[valid] = pts
        normal = np.full((height, width, 3), np.nan)
        k = 3
        du = pmap[k:-k, 2 * k:] - pmap[k:-k, :-2 * k]
        dv = pmap[2 * k:, k:-k] - pmap[:-2 * k, k:-k]
        n = np.cross(du, dv)
        size = np.linalg.norm(n, axis=-1, keepdims=True)
        # A baseline across a depth step or a crease gives a meaningless normal.
        mid = pmap[k:-k, k:-k]
        with np.errstate(invalid="ignore", divide="ignore"):
            flat = (np.linalg.norm(du, axis=-1) < .08) & (np.linalg.norm(dv, axis=-1) < .08)
            flat &= np.linalg.norm(pmap[k:-k, 2 * k:] + pmap[k:-k, :-2 * k] - 2. * mid, axis=-1) < .006
            flat &= np.linalg.norm(pmap[2 * k:, k:-k] + pmap[:-2 * k, k:-k] - 2. * mid, axis=-1) < .006
            # Not within two pixels of a patch that fails the test (edges of the article of furniture).
            flat = ndimage.minimum_filter(flat, 5)
            n = np.where(flat[..., None] & (size > 1e-9), n / size, np.nan)
        normal[k:-k, k:-k] = n
        # The normal of an edge pixel is taken a few pixels inside the image.
        rows, cols = np.indices(valid.shape)
        inner = normal[np.clip(rows, 2 * k, height - 2 * k - 1), np.clip(cols, 2 * k, width - 2 * k - 1)]
        out = np.zeros(self.shape, bool)
        steps = np.arange(0., extend + 1e-9, .7 * self.voxel)
        eye = np.asarray(camera.eye)
        # Blind within ``band`` pixels in each of the four image directions (outside the image counts).
        pad = np.pad(blind, band, constant_values=True)
        toward = {}
        for axis, sign in ((1, -1), (1, 1), (0, -1), (0, 1)):
            reach_ = np.zeros_like(blind)
            for n_ in range(1, band + 1):
                dr, dc = (sign * n_, 0) if axis == 1 else (0, sign * n_)
                reach_ |= pad[band + dr:band + dr + height, band + dc:band + dc + width]
            toward[(axis, sign)] = reach_
        def exit_direction(axis, sign, base, nn):
            # Direction in space along which the image coordinate grows fastest (leaves the view),
            # projected into the tangent plane of the patch where that is known.
            cam = (base - eye) @ camera.axes.T
            go = sign * (camera.axes[axis][None, :] * cam[:, [2]] - cam[:, [axis]] * camera.axes[2][None, :])
            go /= np.linalg.norm(go, axis=1, keepdims=True)
            good = np.flatnonzero(np.isfinite(nn).all(axis=1))
            tangent = go[good] - np.sum(go[good] * nn[good], axis=1, keepdims=True) * nn[good]
            length = np.linalg.norm(tangent, axis=1, keepdims=True)
            usable = length[:, 0] > .3
            go[good[usable]] = tangent[usable] / length[usable]
            return go

        for (axis, sign), mask in toward.items():
            pick = mask & odd
            if not pick.any():
                continue
            base = pmap[pick]
            go = exit_direction(axis, float(sign), base, inner[pick])
            for i in range(0, len(base), 2000):
                j = slice(i, i + 2000)
                self._mark(out, (base[j, None, :] + steps[None, :, None] * go[j, None, :]).reshape(-1, 3))
        # Where the view ends in two directions at once (the corner of a visible patch), the
        # surface is continued as a sheet between the two exit directions.
        for vertical in (-1, 1):
            for lateral in (-1, 1):
                pick = toward[(1, vertical)] & toward[(0, lateral)] & odd
                pick &= (rows % 3 == 0) & (cols % 3 == 0) & np.isfinite(inner).all(axis=-1)
                if not pick.any():
                    continue
                base, nn = pmap[pick], inner[pick]
                t1 = exit_direction(1, float(vertical), base, nn)
                t2 = exit_direction(0, float(lateral), base, nn)
                # Both directions must lie in the patch plane, or the sheet would leave the surface.
                flat = (np.abs(np.sum(t1 * nn, axis=1)) < .05) & (np.abs(np.sum(t2 * nn, axis=1)) < .05)
                base, t1, t2 = base[flat], t1[flat], t2[flat]
                coarse = steps[::2]
                ab = np.stack(np.meshgrid(coarse, coarse, indexing="ij"), axis=-1).reshape(-1, 2)
                for i in range(0, len(base), 100):
                    j = slice(i, i + 100)
                    sheet = (base[j, None, :] + ab[None, :, [0]] * t1[j, None, :] + ab[None, :, [1]] * t2[j, None, :])
                    self._mark(out, sheet.reshape(-1, 3))
        # Close the gaps between rays and give the continued surface some thickness.
        return ndimage.binary_dilation(out, iterations=2)

    # --- queries -----------------------------------------------------------------------------
    def lookup(self, points):
        """Distance (m) from points to the nearest blocked voxel, trilinear, capped at 0.25 m."""
        if self.dist is None:
            return np.full(len(points), .25)
        p = (points - self.origin) / self.voxel - .5
        hi = np.array(self.shape) - 1
        p = np.clip(p, 0., hi - 1e-6)
        i0 = np.floor(p).astype(int)
        f = p - i0
        i1 = np.minimum(i0 + 1, hi)
        d = self.dist
        x0, y0, z0 = i0.T
        x1, y1, z1 = i1.T
        fx, fy, fz = f.T
        c00 = d[x0, y0, z0] * (1 - fx) + d[x1, y0, z0] * fx
        c10 = d[x0, y1, z0] * (1 - fx) + d[x1, y1, z0] * fx
        c01 = d[x0, y0, z1] * (1 - fx) + d[x1, y0, z1] * fx
        c11 = d[x0, y1, z1] * (1 - fx) + d[x1, y1, z1] * fx
        return np.minimum((c00 * (1 - fy) + c10 * fy) * (1 - fz) + (c01 * (1 - fy) + c11 * fy) * fz, .25)

    def points(self, mask=None):
        v = self.world.v
        owner = self.owner if mask is None else self.owner[mask]
        local = self.local if mask is None else self.local[mask]
        rot = v.geom_xmat.reshape(-1, 3, 3)[owner]
        return np.einsum("nij,nj->ni", rot, local) + v.geom_xpos[owner], owner

    def exact(self, points):
        """Field distance (m): to the raw unexplained returns less two sigma of range noise, and
        to the voxels behind them or on continued surfaces."""
        out = self.lookup(points)
        if self.tree is not None:
            d, i = self.tree.query(points, distance_upper_bound=.25)
            hit = np.isfinite(d)
            out[hit] = np.minimum(out[hit], d[hit] - self.noise[i[hit]])
        return out

    def clearance(self, carried=False):
        """Smallest field distance of the robot (and a carried article) at the world's current
        configuration, with the name of the nearest robot geom."""
        if self.rough is None:
            return .25, None
        pts, owner = self.points(None if carried else self.is_robot)
        index = np.floor((pts - self.origin) / self.voxel).astype(int)
        np.clip(index, 0, np.array(self.shape) - 1, out=index)
        rough = self.rough[index[:, 0], index[:, 1], index[:, 2]]
        least = float(rough.min())
        if least > .06:
            return min(.25, least - 2. * self.voxel), None
        close = np.flatnonzero(rough < least + 3. * self.voxel)
        fine = self.exact(pts[close])
        best = int(fine.argmin())
        return float(fine[best]), self.world.names[owner[close[best]]]

    def unseen(self):
        """Fraction of the arm and hand surface samples in space the camera did not see."""
        pts, _ = self.points(self.is_arm)
        index = np.floor((pts - self.origin) / self.voxel).astype(int)
        ok = np.all((index >= 0) & (index < np.array(self.shape)), axis=1)
        seen = np.zeros(len(pts), bool)
        seen[ok] = self.seen[index[ok, 0], index[ok, 1], index[ok, 2]]
        return float(1. - seen.mean())

    def summary(self):
        return dict(unexplained_px=self.pixels, blind_px=self.blind_px, blocked_voxels=self.voxels, build_s=self.build_s,
                    samples=self.count, voxel_mm=1000. * self.voxel)


def attach(world, field=None, slack=.004, margin=0.):
    """Wrap ``world.clearance`` so the planner's room clearance also covers the depth field and
    carries the estimate margin. ``slack`` is the resolution allowance of the field (sample
    spacing and voxel size); a field distance d counts as a clearance of d - slack."""
    inner = world.clearance
    names = list(inspect.signature(World.clearance).parameters)[1:]
    calls = dict(n=0, field_s=0.)
    cap = world.margin
    table = None
    if margin == "measured":
        margin = dict(MEASURED)
    if isinstance(margin, dict):
        # Per kind of geometry, chosen by the witness of the smallest room clearance. Approximate:
        # a second pair of a kind with a larger margin can be up to (largest - own) nearer than
        # reported.
        table, margin = margin, max(margin.values())
    if margin:
        # Widen the detection band of the collider so that pairs between the old band and
        # band + margin are seen; the reported values stay capped at the old band.
        m = world.m
        m.geom_margin[world.robot | world.article] += margin
        for body in range(m.nbody):
            own = m.geom_bodyid == body
            m.body_margin[body] = m.geom_margin[own].max() if own.any() else 0.

    def clearance(*args, **kw):
        if margin:
            world.margin = cap + margin
            try:
                out = list(inner(*args, **kw))
            finally:
                world.margin = cap
            out[0] = min(cap, out[0] - (margin if table is None else margin_of(out[-1], table)))
            out[1], out[2] = min(cap, out[1]), min(cap, out[2])
        else:
            out = list(inner(*args, **kw))
        if field is not None and field.rough is not None:
            given = dict(zip(names, args), **kw)
            t0 = time.perf_counter()
            d, name = field.clearance(bool(given.get("carried")) and not given.get("ignore_article"))
            calls["n"] += 1
            calls["field_s"] += time.perf_counter() - t0
            if d - slack < out[0]:
                out[0] = d - slack
                out[-1] = (name, "depth_point")
        return tuple(out)

    world.clearance = clearance
    world.perception = calls
    return world


def audit(prog, world, field, step=.02):
    """Smallest field distance of the finished program, sampled every ``step`` seconds on the
    planning copy, and the largest fraction of the robot outside the seen volume."""
    best = dict(mm=250., robot=None, t=None, phase=None)
    unseen = []
    for t in np.arange(0., prog.duration + 1e-9, step):
        name, q, base, _, closed = prog.at(round(float(t), 7))
        world.set(q[0], q[1], (base, 0., 0.), (prog.gap, prog.gap))
        d, geom = field.clearance(False)
        if 1000. * d < best["mm"]:
            best = dict(mm=1000. * d, robot=geom, t=round(float(t), 2), phase=name)
        if int(round(t / step)) % 10 == 0:
            unseen.append(field.unseen())
    # Share of the arm and hand surface that is in space the camera did not see (mean and peak
    # over the motion): how much of the plan rests on the assumption that blind space is free.
    return dict(best, unseen_mean=round(float(np.mean(unseen)), 3), unseen_peak=round(float(np.max(unseen)), 3))


def plan(case_for_planner, d, options, camera, image, sight):
    """Planner call of the camera modes with the perception options ``sight``.

    Returns ``(skill, program or None, info)`` like ``fable.sight.plan``; ``info['perception']``
    records what was applied and what the depth-field check found."""
    from . import skills
    t0 = time.perf_counter()
    room = assume(d) if sight.get("assume") else d
    note = dict(options={k: v for k, v in sight.items()})
    if sight.get("handle") and room["item"] == "mug":
        room, counts = resolve_handle(case_for_planner, room, camera, image)
        note["handle"] = dict(unexplained=counts, flipped=bool(counts[1] < counts[0]))
    margin = sight.get("margin") or 0.
    use_cloud = bool(sight.get("cloud"))
    slack = float(sight.get("slack", .004))
    veto = float(sight.get("veto", slack + .0025))
    skill = skills.make(case_for_planner, room, **options)
    field = None
    prog = None
    if skill is not None:
        world = getattr(skill, "w", None)
        if world is not None and (use_cloud or margin):
            if use_cloud:
                field = Field(camera, image, world, **(sight.get("field") or {}))
                note["field"] = field.summary()
            attach(world, field, slack, margin)
        prog = skill.plan()
        if prog is not None and field is not None:
            check = audit(prog, world, field)
            note["audit"] = check
            if check["mm"] < 1000. * veto:
                # Geometry missing from the estimate stops the plan.
                note["vetoed"] = True
                prog = None
        if world is not None and getattr(world, "perception", None):
            note["field_calls"] = world.perception["n"]
            note["field_s"] = round(world.perception["field_s"], 2)
    summary = skill.summary() if skill is not None else {}
    info = dict(plan_s=round(time.perf_counter() - t0, 3), checks=getattr(getattr(skill, "p", None), "calls", 0),
                candidates=summary.get("tried", 0), search=summary, perception=g7.plain(note))
    return skill, prog, info
