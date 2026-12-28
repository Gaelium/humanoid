"""Kinematic planning copy of the exact benchmark model with clearance queries.

The copy is compiled from the same MJCF as the dynamic trial, so every robot,
room and article collision primitive is the scored one. Clearance is measured
by MuJoCo's own narrowphase with an enlarged detection margin on the planning
copy only; the dynamic model is never touched.
"""
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from robot import home_room, home_motion as motion, home_domain as domain
from robot.home_layout import FURNITURE

from . import exact, hardware, kin

GROUND = ("caster", "lefttire", "righttire")
TIP = ("pad", "strip", "nose")
GRASP = .002          # non-contact parts of a holding hand against its article
GRAZE = .0002         # finger tips of a holding hand above a support they work on
ENTER = .0008         # open pads of a holding hand beside the surface they will pinch


def stub_plan(gap=.092):
    """Minimal object accepted by ``home_room.build`` for the invariant stow reset."""
    rows = np.array([[0., 0., *motion.stowed().ravel()]])
    return SimpleNamespace(path=SimpleNamespace(values=rows[:, 1:], t=[0.]), gap=gap)


def settings(case, room):
    """Machine and model options of the frozen G7 integrated robot for one request."""
    z = domain.program(case, room)
    z.update(neutral=True, dt=case.get("dt", .00025), swing=True, design=case.get("design", "outboard155"),
             short_end="ab", low_return=True)
    for key in ("load_audit", "camera_mount", "variant", "tied", "closing", "wrist_case"):
        if case.get(key):
            z[key] = case[key]
    return z


class World:
    def __init__(self, c, margin=.012):
        self.c = c
        self.d = d = c["room"]
        b, m, v, xml, _ = hardware.build(c, stub_plan())
        self.b, self.m, self.v, self.xml = b, m, v, xml
        self.kind = d["item"]
        self.furniture = self.kind in FURNITURE
        self.margin = margin
        name = [m.geom(i).name for i in range(m.ngeom)]
        self.names = name
        root = m.body_rootid[m.geom_bodyid]
        base = m.body("base").id
        self.robot = root == base
        self.article = root == m.body("article").id
        self.floor = m.geom("floor").id
        self.ground = np.array([n in GROUND for n in name])
        self.static = ~self.robot & ~self.article
        self.static[self.floor] = False
        self.handle = self.article.copy()
        if self.furniture:
            # The carcass is fixed; only the bar may be gripped.
            self.handle[:] = False
            self.handle[m.geom("bar").id] = True
        if self.kind == "palmbrush":
            self.handle[:] = False
            self.handle[m.geom("grip").id] = True
        self.tip = {t: np.array([n[:1] == t and n[1:2] in "lr" and n[2:] in TIP for n in name]) for t in "ab"}
        self.finger = {t: np.array([n[:1] == t and n[1:2] in "lr" and n[2:] in (*TIP, "stem") for n in name])
                       for t in "ab"}
        hand_parts = ("palm", "carrier", "guide", "spindle")
        self.hand = {t: self.finger[t] | np.array([n[:1] == t and n[1:] in hand_parts for n in name])
                     for t in "ab"}
        d0 = b.d
        lo, hi = [], []
        self.q = {}
        for t in "ab":
            ids = [m.joint(t + a).id for a in kin.AXES]
            self.q[t] = m.jnt_qposadr[ids]
            lo.append(m.jnt_range[ids, 0].copy())
            hi.append(m.jnt_range[ids, 1].copy())
        self.arms = {t: kin.Arm(s, d0.link, d0.shoulder, d0.x0, d0.offset, lo[i], hi[i])
                     for i, (t, s) in enumerate((("a", 1), ("b", -1)))}
        self.pad_q = {t: m.jnt_qposadr[[m.joint(t + s).id for s in "lr"]] for t in "ab"}
        self.weight_q = {t: m.joint(t + "weight").qposadr[0] for t in "ab"}
        self.rotor_q = {t: m.joint(t + "input").qposadr[0] for t in "ab"}
        self.weight_len = 1.44 if b.low_return else 1.63
        self.base_q = m.joint("chassis").qposadr[0]
        self.base_z = float(v.qpos[self.base_q + 2])
        if self.furniture:
            self.open_q = m.joint("opening").qposadr[0]
            self.obj_q = None
        else:
            self.open_q = None
            self.obj_q = m.joint("object").qposadr[0]
            self.obj_home = v.qpos[self.obj_q:self.obj_q + 7].copy()
        self.home = v.qpos.copy()
        self.stow = {t: v.qpos[self.q[t]].copy() for t in "ab"}
        # Hardware hypothesis "shared lift carriage" (``tied``): see ``set``. ``rest`` is the
        # pose of an arm that is not working; a skill may replace it by another parked pose.
        self.tied = bool(c.get("tied"))
        self.rest = {t: self.stow[t].copy() for t in "ab"}
        # Detection band on the planning copy only.
        m.geom_margin[:] = 0.
        m.geom_margin[self.robot] = margin
        m.geom_margin[self.article] = margin
        # The broadphase prunes body pairs with the per-body maximum margin, which the
        # compiler stored while every margin was still zero. Without this line a pair whose
        # bounding boxes do not overlap is never tested, however small the gap between
        # them (found on a wrist yoke passing 0.57 mm from a wall-unit face).
        for body in range(m.nbody):
            own = m.geom_bodyid == body
            m.body_margin[body] = m.geom_margin[own].max() if own.any() else 0.
        from robot.bridge import Sweep
        self.sweep = Sweep(b, m, v) if b.sweep else None
        # Box pairs are measured exactly (``fable.exact``): MuJoCo's box-box routine returns
        # wrong distances for separated boxes inside the margin (half, double, negative or
        # none; see fable/tests/test_world.py). Same pair filter as the collider: both
        # collide, different weld bodies, no parent-child pair, not both fixed.
        self.isbox = (m.geom_type == int(mj.mjtGeom.mjGEOM_BOX)) & (m.geom_contype > 0)
        weld = m.body_weldid[m.geom_bodyid]
        up = m.body_weldid[m.body_parentid[weld]]
        first, second = [], []
        boxes = np.flatnonzero(self.isbox)
        for n, g1 in enumerate(boxes):
            for g2 in boxes[n + 1:]:
                if self.static[g1] and self.static[g2]:
                    continue
                w1, w2 = weld[g1], weld[g2]
                if w1 == w2 or (w1 and w2 and (up[g1] == w2 or up[g2] == w1)):
                    continue
                first.append(g1)
                second.append(g2)
        self.box_a, self.box_b = np.array(first, dtype=int), np.array(second, dtype=int)
        self.boxes = boxes
        self.box_size = m.geom_size[boxes].copy()
        index = np.full(m.ngeom, -1)
        index[boxes] = np.arange(len(boxes))
        self.box_i, self.box_j = index[self.box_a], index[self.box_b]
        mj.mj_kinematics(m, v)
        # Pairs inside the detection band at the reset pose are construction
        # neighbours (for example a sliding carriage and its mast). Record their
        # reset clearance instead of discarding them.
        self.builtin = {}
        for g1, g2, dist in self.contacts():
            if self.robot[g1] and self.robot[g2]:
                key = (min(g1, g2), max(g1, g2))
                self.builtin[key] = min(self.builtin.get(key, 1.), float(dist))
        self.checks = 0

    def contacts(self):
        """Every geom pair inside the detection band at the current configuration as
        ``(geom1, geom2, distance)``: collider contacts for all primitive pairs except
        box against box, which is measured exactly."""
        m, v = self.m, self.v
        mj.mj_collision(m, v)
        out = []
        if v.ncon:
            geoms = v.contact.geom
            keep = ~(self.isbox[geoms[:, 0]] & self.isbox[geoms[:, 1]])
            if keep.any():
                out = list(zip(geoms[keep, 0].tolist(), geoms[keep, 1].tolist(), v.contact.dist[keep].tolist()))
        # World bounding boxes of all boxes first: only pairs whose bounding boxes come
        # within the margin are measured exactly.
        pos = v.geom_xpos[self.boxes]
        rot = v.geom_xmat[self.boxes].reshape(-1, 3, 3)
        half = (np.abs(rot) @ self.box_size[:, :, None])[:, :, 0]
        i, j = self.box_i, self.box_j
        near = np.flatnonzero((np.abs(pos[i] - pos[j]) - half[i] - half[j]).max(axis=1) < self.margin)
        if near.size:
            i, j = i[near], j[near]
            dist = exact.boxes(pos[i], rot[i], self.box_size[i], pos[j], rot[j], self.box_size[j], limit=self.margin)
            inside = np.flatnonzero(dist < self.margin)
            if inside.size:
                pick = near[inside]
                out.extend(zip(self.box_a[pick].tolist(), self.box_b[pick].tolist(), dist[inside].tolist()))
        return out

    # --- state -----------------------------------------------------------
    def set(self, qa=None, qb=None, base=(0., 0., 0.), gaps=(.092, .092), article=None, opening=None):
        """Write a kinematic configuration. ``article`` is a 7-vector free pose or None for home."""
        m, v = self.m, self.v
        q = v.qpos
        i = self.base_q
        q[i:i + 3] = base[0], base[1], self.base_z
        q[i + 3:i + 7] = np.cos(.5 * base[2]), 0., 0., np.sin(.5 * base[2])
        qa = self.rest["a"] if qa is None else qa
        qb = self.rest["b"] if qb is None else qb
        if self.tied:
            # One carriage carries both shoulders: an arm parked at its rest pose rides at the
            # lift of the arm that is working.
            parked = np.array_equal(qa, self.rest["a"]), np.array_equal(qb, self.rest["b"])
            if parked[0] and not parked[1]:
                qa = np.r_[qb[0], qa[1:]]
            elif parked[1] and not parked[0]:
                qb = np.r_[qa[0], qb[1:]]
        for t, value, gap in (("a", qa, gaps[0]), ("b", qb, gaps[1])):
            q[self.q[t]] = value
            q[self.weight_q[t]] = self.weight_len - value[0]
            q[self.pad_q[t]] = .5 * gap
        if self.obj_q is not None:
            q[self.obj_q:self.obj_q + 7] = self.obj_home if article is None else article
        else:
            # Closed unless stated: a query must not inherit the opening of the previous one.
            q[self.open_q] = 0. if opening is None else opening
        mj.mj_kinematics(m, v)

    def article_pose(self):
        """Current article body position and rotation matrix (world)."""
        body = self.v.body("article")
        return body.xpos.copy(), body.xmat.reshape(3, 3).copy()

    def tcp(self, tag):
        site = self.v.site(tag + "tcp")
        return site.xpos.copy(), site.xmat.reshape(3, 3).copy()

    # --- queries ---------------------------------------------------------
    def clearance(self, held="", touching=(), ignore_article=False, carried=False, closed=False, graze=()):
        """Smallest clearances of the current configuration by category.

        ``held``      arms ("", "a", "b", "ab") whose finger tips may touch the handle.
        ``touching``  names of static geoms the article may rest on (support at pick or place).
        ``carried``   the article moves with a hand, so its own clearance to the room counts.
        ``closed``    the holding fingers are shut on the handle, so tip contact is expected.
                      With open fingers the tips must also keep the grasp clearance.
        ``graze``     names of support geoms that the fingers of a holding hand may approach to
                      ``GRAZE`` (thin articles are pinched with the tips just above the support).
                      Such distances are reported in the grasp category, rescaled so that the
                      grasp requirement of 2 mm corresponds to the graze gap.
        Returns ``(room, self, grasp, witness)`` in metres, each capped at the margin:

        * ``room``  robot or carried article against the fixed room, and robot parts
          other than a holding hand against the article,
        * ``self``  robot against robot (excluding the opposed fingers of one hand),
        * ``grasp`` non-tip parts of a holding hand against the article.
        The witness is the geom-name pair of the smallest ``room`` clearance.
        """
        self.checks += 1
        room = own = grasp = self.margin
        pair = None
        self.grasp_pair = self.own_pair = None
        for g1, g2, dist in self.contacts():
            r1, r2 = self.robot[g1], self.robot[g2]
            if r1 and r2:
                n1, n2 = self.names[g1], self.names[g2]
                if n1[:1] == n2[:1] and n1[1:2] in "lr" and n2[1:2] in "lr" and n1[1:2] != n2[1:2]:
                    continue  # opposed fingers of one hand
                if (g1, g2) in self.builtin or (g2, g1) in self.builtin:
                    continue
                if dist < own:
                    own, self.own_pair = dist, (n1, n2)
                continue
            if not (r1 or r2):
                # Article against the room matters only while it is carried.
                if not carried or ignore_article:
                    continue
                other = g2 if self.article[g1] else g1
                if other == self.floor or self.names[other] in touching:
                    continue
            else:
                g, o = (g1, g2) if r1 else (g2, g1)
                if o == self.floor and self.ground[g]:
                    continue
                if graze and self.names[o] in graze:
                    tag = self.names[g][:1]
                    if tag in held and self.finger[tag][g]:
                        if dist + GRASP - GRAZE < grasp:
                            grasp, self.grasp_pair = dist + GRASP - GRAZE, (self.names[g], self.names[o])
                        continue
                if self.article[o]:
                    if ignore_article:
                        continue
                    tag = self.names[g][:1]
                    if tag in held and self.hand[tag][g]:
                        if self.tip[tag][g] and self.handle[o]:
                            if not closed and dist + GRASP - ENTER < grasp:
                                grasp, self.grasp_pair = dist + GRASP - ENTER, (self.names[g], self.names[o])
                        elif dist < grasp:
                            grasp, self.grasp_pair = dist, (self.names[g], self.names[o])
                        continue
            if dist < room:
                room, pair = dist, (self.names[g1], self.names[g2])
        return room, own, grasp, pair

    def housing(self):
        """Conservative gap (m) between each forearm housing and its own hand, as scored."""
        if self.sweep is None:
            return 1.
        return self.sweep.observe(0.)
