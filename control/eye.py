"""See the article once more with a small depth camera on the hand, over the last centimetres: option ``eye``, hand "eyed".

The part is an Orbbec Gemini 305, a stereo depth camera made for wrists. Maker's page (orbbec.com/gemini-305, read 23 December 2026): depth image
88 x 65 degrees, works from 4 cm (at 848 x 530) to 1 m, best from 7 to 50 cm, error up to 1 % at 50 cm, 42 x 42 x 23 mm, 68 g, lenses 18 mm
apart, 60 pictures a second. End-to-end latency "as low as 60 ms" (linuxgizmos.com). 229 dollars each in the maker's shop, from a search of the same
day, before tax and shipping. Nobody has bought or tried one here. One on each hand.

It sits on the wide side of the hand, on the frame that carries the jaws, PLACE from the TCP to the middle of its front glass, and looks TILT towards
the fingertips, between the open fingers. The hand "eyed" carries its box and its weight in the planner and in the simulated robot alike, so that the
planner keeps the camera away from the room and a camera that hits something is a collision like any other. A cable is not simulated.

``Finder`` looks for the article in one picture. It reads the picture, the encoders of that moment and what the robot believes: shape, size and place of
the article and the height of its support. It never asks the simulator. ``Eye`` adds up what the pictures say and corrects the hand like control.look.
The world side, with noise, holes and delay, is plant/camera.py.

In a hand-over the first hand drops its correction before the second one comes, which knows nothing of it. {"eye": {"early": true}} looks and corrects
on the way to the article too, without stopping. It was tried on a few requests only and is in no list.
"""
from dataclasses import dataclass
from functools import cached_property

import mujoco as mj
import numpy as np

from fable import hardware, kin
from robot.home_layout import FURNITURE

from .look import ROUND, Look, Settings as LookSettings

PLACE, TILT = (-.050, 0., .048), 30.    # m in the frame of the TCP (approach, closing, across) and degrees
HOUSING = .0115, .021, .021             # m, half depth along the line of sight, half width along the closing direction, half height
WEIGHT = .090                           # kg: 68 g for the camera, 22 g assumed for a bracket and screws
GROUP = 2                               # of its box: the simulated camera must not see its own housing from inside
WRIST = .155                            # m from the wrist body's origin to the TCP


@dataclass(frozen=True)
class Optics:
    """What the controller knows of the camera: its nominal calibration. Every sixth to seventh pixel of 848 x 530 is used."""
    width: int = 128
    height: int = 84
    across: float = 88.                 # degrees, along the closing direction. Up and down it is 65
    near: float = .04                   # m
    far: float = .60                    # m, nothing beyond is sent
    apart: float = .018                 # m between the two lenses, along the closing direction
    unit: float = 1e-4                  # m per count of the picture. 0 is a hole
    place: tuple = PLACE
    tilt: float = TILT

    @cached_property
    def axes(self):
        """Rows: right, down and forward in the picture, in the frame of the TCP."""
        a = np.radians(self.tilt)
        right, ahead = np.array([0., 1., 0.]), np.array([np.cos(a), 0., -np.sin(a)])
        return np.array([right, np.cross(ahead, right), ahead])

    @cached_property
    def rays(self):
        """Per pixel the way for one metre of depth, in the picture's frame."""
        f = .5 * self.width / np.tan(np.radians(.5 * self.across))
        v, u = np.indices((self.height, self.width))
        return np.c_[(u.ravel() + .5 - .5 * self.width) / f, (v.ravel() + .5 - .5 * self.height) / f, np.ones(u.size)]

    @cached_property
    def lens(self):
        """The left lens, from which depth is counted, in the frame of the TCP."""
        return np.asarray(self.place) - .5 * self.apart * self.axes[0]


OPTICS = Optics()
NET = .001 * np.array(sorted(((x, y) for x in range(-12, 13, 4) for y in range(-12, 13, 4)), key=lambda p: p[0] ** 2 + p[1] ** 2))  # m, nearest first


# --- the hand that carries it ----------------------------------------------------------------------------
def carry(doc, optics=OPTICS):
    """Model edit: the camera as a box with weight on both hands."""
    from xml.etree import ElementTree as ET

    from robot import shield
    from robot.shoe_joint import unpack
    ahead, right = optics.axes[2], optics.axes[0]
    at = np.asarray(optics.place) - HOUSING[0] * ahead + (WRIST, 0., 0.)
    R = np.array([ahead, right, np.cross(ahead, right)]).T
    q = np.empty(4)
    mj.mju_mat2Quat(q, np.ascontiguousarray(R).ravel())
    a, b, c = 2e3 * np.array(HOUSING)
    own = R @ np.diag([b * b + c * c, a * a + c * c, a * a + b * b]) @ R.T * 1e3 * WEIGHT / 12.
    text = lambda x: " ".join(f"{y:.9g}" for y in x)
    for tag in "ab":
        wrist = doc.find(f".//body[@name='{tag}wrist']")
        shield.change(wrist, [unpack(wrist), (1e3 * WEIGHT, 1e3 * at, own)])
        palm = wrist.find(f"geom[@name='{tag}palm']")
        ET.SubElement(wrist, "geom", {**{k: v for k, v in palm.attrib.items() if k not in ("name", "type", "size", "pos", "quat", "mass")},
                                      "name": f"{tag}eye", "group": str(GROUP), "type": "box", "size": text(HOUSING), "pos": text(at), "quat": text(q)})


def install():
    """Register the hand variant "eyed". Safe to call again."""
    hardware.VARIANTS.setdefault("eyed", (carry,))
    return "eyed"


# --- finding the article in a picture ----------------------------------------------------------------------
class Shape:
    """The article as the robot believes it: distance of points, in its own frame, to its surface. Negative inside."""

    def __init__(self, m, v, geoms, body):
        p0, R0 = v.xpos[body], v.xmat[body].reshape(3, 3)
        self.at = (v.geom_xpos[geoms] - p0) @ R0
        self.turn = np.einsum("ji,njk->nik", R0, v.geom_xmat[geoms].reshape(-1, 3, 3))
        self.size, self.kind = m.geom_size[geoms].copy(), m.geom_type[geoms].copy()
        reach = np.linalg.norm(self.at[:, :2], axis=1) + m.geom_rbound[geoms]
        self.reach = float(reach.max())
        self.tall = self.top()

    def top(self):
        z = np.linspace(0., .5, 501)                # highest level with a point of a coarse grid inside
        xy = np.stack(np.meshgrid(*[np.linspace(-self.reach, self.reach, 41)] * 2), -1).reshape(-1, 2)
        for h in z[::-4]:
            if self(np.c_[xy, np.full(len(xy), h)]).min() < 0.:
                return float(h)
        return .01

    def __call__(self, p):
        return self.all(p).min(axis=1)

    def all(self, p):
        """points x parts"""
        x = np.matmul(p[None] - self.at[:, None], self.turn)            # parts x points x 3
        return np.stack([_far(k, s, y) for k, s, y in zip(self.kind, self.size, x)], axis=1)

    def one(self, p, part):
        """Distance of every point to the part named beside it."""
        d = np.empty(len(p))
        for g in np.unique(part):
            k = part == g
            d[k] = _far(self.kind[g], self.size[g], (p[k] - self.at[g]) @ self.turn[g])
        return d


def _far(kind, s, x):
    """Distance of points x, in its own frame, to the surface of a simple body."""
    if kind == mj.mjtGeom.mjGEOM_BOX:
        e = np.abs(x) - s
    elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
        e = np.c_[np.sqrt(x[:, 0] ** 2 + x[:, 1] ** 2) - s[0], np.abs(x[:, 2]) - s[1]]
    elif kind == mj.mjtGeom.mjGEOM_CAPSULE:
        return np.sqrt(x[:, 0] ** 2 + x[:, 1] ** 2 + np.maximum(np.abs(x[:, 2]) - s[1], 0.) ** 2) - s[0]
    elif kind == mj.mjtGeom.mjGEOM_ELLIPSOID:
        n = np.sqrt(((x / s) ** 2).sum(axis=1))
        return n * (n - 1.) / np.maximum(np.sqrt(((x / s ** 2) ** 2).sum(axis=1)), 1e-9)
    else:
        raise ValueError("The article has a part of another kind")
    out = np.maximum(e, 0.)
    return np.sqrt((out * out).sum(axis=1)) + np.minimum(e.max(axis=1), 0.)


def shape(c):
    """-> Shape of the article in the room that the program ``c`` believes in."""
    from fable.world import World
    w = World(c)
    return Shape(w.m, w.v, np.flatnonzero(w.article), w.m.body("article").id)


@dataclass(frozen=True)
class Found:
    ok: bool
    why: str = ""
    pixels: int = 0                     # that lie on the article
    error: np.ndarray = None            # x, y, z (m) and heading (rad) of the article against the believed place
    weight: np.ndarray = None           # 4 x 4, what this picture alone says about it (inverse of a covariance)


class Finder:
    """Fits the known shape to one depth picture. All figures are choices, none was measured on a real camera."""
    LEAST = 60                          # pixels on the article, below that a picture does not count
    ALIKE = 25.                         # neighbouring pixels err together: so many count as one
    WIDE = np.array([.012, .012, .008, .12])        # m and rad, how far the belief may be off (one sigma)
    LEVEL = .0015                       # m, how well the height of the support is known once it is seen
    WORST = .003                        # m, sideways uncertainty above which a picture does not count

    def __init__(self, shape_, home, turns, optics=OPTICS):
        self.shape, self.home, self.o = shape_, np.asarray(home, dtype=float), optics
        self.free = np.array([True, True, True, bool(turns)])
        self.ray = optics.rays @ optics.axes        # in the frame of the TCP
        self.low = max(.0015, min(.004, .35 * shape_.tall))

    def place(self, x, e):
        """Points of the room in the frame of an article that is ``e`` away from its believed place."""
        a = self.home[3] + e[3]
        c, s = np.cos(a), np.sin(a)
        d = x - self.home[:3] - e[:3]
        return np.c_[c * d[:, 0] + s * d[:, 1], c * d[:, 1] - s * d[:, 0], d[:, 2]]

    def __call__(self, image, p, R, gap, guess=None):
        """``image``: counts of depth. ``p``, ``R``: TCP of the hand as the encoders have it, ``gap``: its measured opening."""
        z = image.ravel() * self.o.unit
        k = np.flatnonzero(z)
        if len(k) < self.LEAST:
            return Found(False, "the picture is empty")
        eye = p + R @ self.o.lens
        own = self.o.lens + self.ray[k] * z[k, None]
        k = k[~((np.abs(own[:, 1]) > .5 * gap - .004) & (own[:, 0] < .033) | (own[:, 0] < -.030))]      # its own fingers and jaw carrier
        x = eye + (self.ray[k] * z[k, None]) @ R.T
        e = np.zeros(4) if guess is None else np.array(guess, dtype=float)
        own = self.place(x, e)
        near = np.hypot(own[:, 0], own[:, 1]) < self.shape.reach + .06
        x, own, z = x[near], own[near], z[k][near]
        d = self.shape(own) if len(own) else np.empty(0)
        # The support: the level near the believed one that most points share.
        flat = (np.abs(own[:, 2]) < .020) & (d > .010)
        sigma, seen = self.WIDE.copy(), flat.sum() >= self.LEAST
        if seen:
            h = np.sort(own[flat, 2])
            n = np.searchsorted(h, h + .004) - np.arange(len(h))
            i = int(n.argmax())
            e[2] += float(np.median(h[i:i + n[i]]))
            sigma[2] = self.LEVEL
        level = e[2]
        up = self.home[2] + level + self.low
        body, ground = x[x[:, 2] > up], x[(x[:, 2] <= up) & (d < .040)]
        far, many = z[x[:, 2] > up], len(body)
        if len(body) < self.LEAST:
            return Found(False, "too little stands above the support", len(body))
        far, body, ground = far[::max(1, len(body) // 300)], body[::max(1, len(body) // 300)], ground[::max(1, len(ground) // 120)]
        share = many / len(body)
        # A pixel on the support was seen past the article: two points of its line of sight must be outside of it.
        rise = np.maximum(eye[2] - ground[:, 2], .01)
        past = [ground + (eye - ground) * (a * self.shape.tall / rise)[:, None] for a in (.35, .8)]
        # And what is right in front of a pixel on the article is air, or the far side of a thin wall would do as well as the near one.
        front = body[::max(1, len(body) // 120)]
        past = np.concatenate([*past, front + .0025 * (eye - front) / np.linalg.norm(eye - front, axis=1, keepdims=True)])
        # Start where a coarse net of places fits best: from 8 mm away the fit alone can settle on the wrong side of a thin wall.
        few, clear = body[::max(1, len(body) // 80)], past[::max(1, len(past) // 90)]
        net = np.c_[NET, np.zeros((len(NET), 2))]
        some = np.concatenate([few, clear])
        d = self.shape(np.concatenate([self.place(some, e + n) for n in net])).reshape(len(net), -1)
        cost = np.minimum(np.abs(d[:, :len(few)]), .010).mean(axis=1) + (np.minimum(np.maximum(-d[:, len(few):], 0.), .010).mean(axis=1) if len(clear) else 0.)
        e = e + net[np.argmin(cost + 1e-6 * np.arange(len(net)))]
        prior = np.where(self.free, sigma, 1e-6) ** -2.
        mean = np.array([0., 0., level if seen else 0., 0.])
        step = np.array([2e-4, 2e-4, 2e-4, 2e-3])
        rough = .0008 + .006 * far                  # m, what one pixel is trusted with
        for gate in (.025, .025, .020, .016, .012, .009, .007, .007):
            loose = max(.002, .3 * gate)            # a far start must not hold on to the few points that fit already
            every = np.concatenate([body, past])
            d = self.shape.all(self.place(every, e))
            part = d.argmin(axis=1)
            r = d[np.arange(len(d)), part]
            r, f = r[:len(body)], np.minimum(r[len(body):], 0.)
            w = (np.abs(r) < gate) / (rough ** 2 * (1. + (r / loose) ** 2))
            wf = np.full(len(f), 1. / .003 ** 2) / (1. + (f / .004) ** 2)
            J, Jf = np.zeros((len(r), 4)), np.zeros((len(f), 4))
            for i in np.flatnonzero(self.free):
                a = self.shape.one(self.place(every, e + step * (np.arange(4) == i)), part)
                J[:, i], Jf[:, i] = (a[:len(body)] - r) / step[i], (np.minimum(a[len(body):], 0.) - f) / step[i]
            H = share * ((J.T * w) @ J + (Jf.T * wf) @ Jf) / self.ALIKE
            g = share * ((J.T * w) @ r + (Jf.T * wf) @ f) / self.ALIKE + prior * (e - mean)
            move = -np.linalg.solve(H + np.diag(prior), g)
            e = e + np.clip(move, -np.array([.01, .01, .01, .1]), np.array([.01, .01, .01, .1]))
        on = int(round(share * (np.abs(r) < .004).sum()))
        if on < self.LEAST:
            return Found(False, "too little of the article is seen", on)
        if seen:
            H = H + np.diag([0., 0., self.LEVEL ** -2., 0.])
        spread = np.linalg.eigvalsh(np.linalg.inv(H + np.diag(np.where(self.free, self.WIDE, 1e-6) ** -2.))[:2, :2])
        if spread[0] > self.WORST ** 2:             # in its best direction. Where a long spoon lies along itself, nobody needs to know
            return Found(False, "the view does not say where it stands", on)
        return Found(True, "", on, e, H)


# --- the part of the controller ------------------------------------------------------------------------------
@dataclass(frozen=True)
class Settings(LookSettings):
    frames: int = 4
    patience: float = 1.6
    fill: bool = True
    model: str = "pictures"             # what the simulated camera sends: "pictures", or "rays" for finished places (plant.camera.Rays)
    early: bool = False                 # True looks and corrects on the way to the article too, without stopping
    spread: float = .004                # m: the sideways place must be known this well before it moves the hand on the way


class Eye(Look):
    """As control.look, with pictures: Reading.look.image is one, ``tag`` says of which hand. A robot whose camera sends finished places instead
    (plant.camera.Rays) is served as well."""

    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl, settings)
        self.log = ctl.log["eye"] = ctl.log.pop("look")
        d = ctl.prog.c["room"]
        self.on = d["item"] not in FURNITURE
        self.find = Finder(shape(ctl.prog.c), self.home, self.use[3]) if self.on else None
        self.past, self.why, self.sum = {}, {}, {}

    def take(self):
        r, c = self.ctl.reading, self.ctl.plain
        self.past[round(r.t - r.age, 4)] = r.q, r.base, r.jaw
        while len(self.past) > 60:
            del self.past[next(iter(self.past))]
        look = r.look
        if look is None or look.image is None:
            return super().take()
        if not look.valid or look.t <= self.newest or look.tag not in self.seen:
            return
        self.newest = look.t
        t = min(self.past, key=lambda t: abs(t - look.t))
        if abs(t - look.t) > .0051:                 # the encoders of that moment never arrived
            return
        q, base, jaw = self.past[t]
        k = look.tag
        p, R = self.ctl.kin[k].fk(q[k], base[0])
        found = self.find(look.image, p, R, jaw[k], self.guess(k))
        if not found.ok:
            self.why[found.why] = self.why.get(found.why, 0) + 1
            self.log["not_counted"] = dict(self.why)
            return
        e = found.error.copy()
        e[0] -= base[0] - c.base[0]
        self.seen[k].append(e)
        H, s = self.sum.get((k, self.ctl.attempt), (np.zeros((4, 4)), np.zeros(4)))
        self.sum[k, self.ctl.attempt] = H + found.weight, s + found.weight @ e
        self.log.setdefault("pixels", {})[k] = found.pixels

    def during(self, name, u):
        if self.on and self.s.early and name == "Reach":
            self.take()
            step = self.s.rate * self.ctl.step_s
            for k in self.seen:
                H, _ = self.sum.get((k, self.ctl.attempt), (None, None))
                g = None if H is None or self.unsure(H) > self.s.spread else self.goal(k)
                if g is not None:
                    d = g - self.ctl.trim[k]
                    d[3] = 0.                       # the heading waits for a closer look
                    self.ctl.trim[k] += d * min(1., step / max(np.linalg.norm(d[:3]), 1e-9))
                    self.log.setdefault("early_mm", {})[k] = np.round(1e3 * self.ctl.trim[k], 2).tolist()
        super().during(name, u)
        if self.on and name in ("Present", "Ready"):    # the hand that takes the article over knows nothing of the correction of the first: the article,
            k = self.ctl.arms[0]                        # which sits in that hand as planned, is carried to the planned meeting point without it
            d = self.ctl.trim[k]
            self.ctl.trim[k] = d * max(0., 1. - self.s.rate * self.ctl.step_s / max(np.linalg.norm(d[:3]) + .1 * abs(d[3]), 1e-9))
            self.log["met_mm"] = np.round(1e3 * self.ctl.trim[k], 2).tolist()

    def unsure(self, H):
        return float(np.sqrt(np.linalg.eigvalsh(np.linalg.inv(H + np.diag(np.where(self.find.free, Finder.WIDE, 1e-6) ** -2.))[:2, :2])[-1]))

    def guess(self, k):
        H, s = self.sum.get((k, self.ctl.attempt), (None, None))
        return None if H is None else self.fused(H, s)

    def fused(self, H, s):
        return np.linalg.solve(H + np.diag(np.where(self.find.free, Finder.WIDE, 1e-6) ** -2.), s)

    def goal(self, k):
        if (k, self.ctl.attempt) not in self.sum:
            return super().goal(k)
        d = self.fused(*self.sum[k, self.ctl.attempt])
        if np.linalg.norm(d[:3]) > self.s.most[0]:
            return None
        d[3] = np.clip(d[3], -self.s.most[1], self.s.most[1])
        return d * self.use
