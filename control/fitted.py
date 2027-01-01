"""The second form of what control/sight.py makes of a frame: option ``sight``, setting ``second``, off by default (study 18, 31 December 2026). Everything it was found on is simulated.
OUT by its one trial on 40 fresh requests (plant/plan9.json, plant/jobs/r9/second.json): the hands stand better, except on plates, but there was one delivery too few
(37 of 40 on the robot as drawn without injected errors, where candidate 7 has 38), and there were four presses above 10 N too many (17 delivered runs of 360, where 13 were allowed). No candidate has it on.
WHAT IS WRONG IN IT (plant/aside9.py, why): ``told`` reckons the play at the grip from the program, which doesn't know the way of the hand that feels for the table beside a dish; and it reckons with none for a hand that still rests.
THE THIRD FORM (study 22, setting ``sent`` of the option sight, off by default) is this one with that reckoned once more, ``anew``, from how the joints stand to the last command that was really sent and from what the robot itself is about to send.
It met its bar on the one half of used requests on which it was counted and would have missed it on the other (study22/lists.py): it wins articles in tight furniture, and on bowls and plates better hands win nothing. OUT TOO, by its one trial on 54 fresh requests, for one article in one hand and for hand-overs alone (plant/plan10.json, plant/jobs/r10/look.json): in tight furniture 225 to 234 of 270 runs delivered (turned camera 71 to 76 of 90), elsewhere 215 to 215 of 216,
but 8 to 14 delivered runs above 10 N (turned camera 3 to 5), where 4 more were allowed. ``anew`` won and lost no delivery in the 87 runs in which it reckoned. On tasks of one hand, 423 of the 486 runs, and ``anew`` reckoned in 24 of these, that trial is a second look at the second form above, which its own trial in round 9 put out; it doesn't undo that result. No candidate has it on, and there is no fourth form.

The first form lays a stiff hand at the joints as commanded over the points near it and moves it until it fits. Laid open one by one, its wrong looks had four causes, and each has its answer here:

  a hand of which only a corner stands at the border of the picture fits as well one step further on   several starts are followed to their end, and a place counts as worse for every pixel at which the arm should
                                                                                                        stand and the camera sees something far behind it (``through``)
  the hand isn't where the commands say, and not turned as they say                                    the arm is laid down at the joints and jaws as READ, all of it that moves with the joints, each joint with the
                                                                                                        freedom that its reading may err by
  a camera that is turned sees a hand that is nearer less far off than the article                     the turn of the camera is one of the unknowns, and what is told is what is off at the place of the grip
  the play of the joints lies on the other side when the hand grips                                    the readings show the play, and the program says to which side each joint is driven last: what is told is what will
                                                                                                        be off then (``ahead``)

What a look says of camera, mount and joint zeros is kept, with how well it is known, for both hands and for the next look (``Memory``). A hand that isn't seen gets what both share.

It uses what a controller has: nominal calibration, frame, readings, its own program and commands, the shape of the robot as the planner knows it, the believed room. WHAT IT CAN'T SEE: that the base has turned on its way in, because camera and
hand ride on it: up to 6 mrad, 4 to 5 mm at the hand, the largest part of what is left (study 18).
"""
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import minimum_filter
from scipy.spatial.transform import Rotation

BLIND = .30             # m, the camera shows nothing that is nearer than .28
NEAR, OWN = .030, .012  # m, as in control/sight.py: points of the arm lie so close to where it is expected, and farther than this from everything else
PLAY = .003             # rad. Readings that differ from the command by less, in the middle of the joints, show no play worth reckoning with
BOX, CAPSULE, CYLINDER, BALL = 6, 3, 5, 2


@dataclass(frozen=True)
class Settings:
    camera: tuple = (.010, .010, .008)          # m, one sigma: how far camera and arms may stand apart from where they are believed
    turn: float = .004                          # rad, one sigma about each axis: the camera
    zero: tuple = (.001, *(.004,) * 5)          # m and rad, one sigma: what the reading of a joint may err by
    noise: float = .0015                        # m, of a point
    alike: int = 200                            # that many points say something of their own, however many there are: neighbours err together
    loose: float = .0025                        # m, points farther off than this lose their weight, in the end
    tight: float = .0015                        # this much sooner
    cap: float = .008                           # m, a point can't count for more
    starts: int = 5                             # of the 27 that are followed
    drift: tuple = (.001, .001, .0005)          # m, one sigma, between two looks
    # believed only with all of these
    std: float = .002           # m, how well the place of the hand is known in the direction in which it is known worst
    rest: float = .0007         # m, the middle of the distances
    through: float = .10        # share of the arm that the camera looks through
    margin: float = .04         # by which the next best place, more than 5 mm off, has to be worse (0: as good, 1: nothing fits there)
    most: float = .025          # m, a larger correction is not believed
    change: float = .008        # m, nor a look that differs more from what the ones before let expect


class Shapes:
    """Boxes, capsules, cylinders and balls: distances and rays, all at once"""

    def __init__(self, kind, place, turn, size):
        self.kind, self.p, self.R, self.s = np.asarray(kind), np.asarray(place, dtype=float), np.asarray(turn, dtype=float).reshape(-1, 3, 3), np.asarray(size, dtype=float)
        self.box = self.kind == BOX
        self.half = np.where(self.kind == CAPSULE, self.s[:, 1], 0.)
        flat = np.stack([self.s[:, 0], self.s[:, 0], np.where(self.kind == BALL, self.s[:, 0], np.where(self.kind == CAPSULE, self.s[:, 0] + self.s[:, 1], self.s[:, 1]))], axis=1)
        self.reach = np.einsum("mij,mj->mi", np.abs(self.R), np.where(self.box[:, None], self.s, flat))        # half the size of the upright box round each

    def __len__(self):
        return len(self.kind)

    def some(self, which):
        return Shapes(self.kind[which], self.p[which], self.R[which], self.s[which])

    def moved(self, dp, w):
        return Shapes(self.kind, self.p + dp, Rotation.from_rotvec(w).as_matrix() @ self.R, self.s)

    def close(self, low, high):
        """those that come into the upright box"""
        return self.some(((self.p + self.reach >= low) & (self.p - self.reach <= high)).all(axis=1))

    def _apart(self, x, kind, s, half):
        """signed distance of local points x of shape kind"""
        out = np.empty(x.shape[:-1])
        b = np.broadcast_to(kind == BOX, out.shape)
        if b.any():
            q = np.abs(x[b]) - np.broadcast_to(s, x.shape)[b]
            v = np.maximum(q, 0.)
            out[b] = np.sqrt((v * v).sum(axis=1)) + np.minimum(q.max(axis=1), 0.)
        c = np.broadcast_to(kind == CYLINDER, out.shape)
        if c.any():
            y, z = x[c], np.broadcast_to(s, x.shape)[c]
            a, h = np.hypot(y[:, 0], y[:, 1]) - z[:, 0], np.abs(y[:, 2]) - z[:, 1]
            out[c] = np.hypot(np.maximum(a, 0.), np.maximum(h, 0.)) + np.minimum(np.maximum(a, h), 0.)
        r = ~(b | c)
        if r.any():
            y, h = x[r].copy(), np.broadcast_to(half, out.shape)[r]
            y[:, 2] -= np.clip(y[:, 2], -h, h)
            out[r] = np.sqrt((y * y).sum(axis=1)) - np.broadcast_to(s, x.shape)[r][:, 0]
        return out

    def least(self, X):
        """(distance to the nearest, which one, its local point)"""
        x = np.einsum("mni,mij->mnj", X[None] - self.p[:, None], self.R)
        d = self._apart(x, self.kind[:, None], self.s[:, None], self.half[:, None])
        who, n = d.argmin(axis=0), np.arange(len(X))
        return d[who, n], who, x[who, n]

    def look(self, X):
        """(distance to the nearest, which one, the way out of it)"""
        d, who, x = self.least(X)
        kind, s, half, out = self.kind[who], self.s[who], self.half[who], np.zeros_like(x)
        sign = np.where(x < 0., -1., 1.)
        b = np.flatnonzero(kind == BOX)
        if len(b):
            q = np.abs(x[b]) - s[b]
            v = np.maximum(q, 0.)
            l = np.sqrt((v * v).sum(axis=1))
            o = l > 0.
            out[b[o]] = sign[b[o]] * v[o] / l[o, None]
            a = q[~o].argmax(axis=1)
            out[b[~o], a] = sign[b[~o], a]
        c = np.flatnonzero(kind == CYLINDER)
        if len(c):
            rho = np.hypot(x[c, 0], x[c, 1]) + 1e-12
            a, h = rho - s[c, 0], np.abs(x[c, 2]) - s[c, 1]
            pa, ph = np.maximum(a, 0.), np.maximum(h, 0.)
            l = np.hypot(pa, ph)
            o = l > 0.
            pa, ph = np.where(o, pa / np.where(o, l, 1.), a > h), np.where(o, ph / np.where(o, l, 1.), a <= h)
            out[c, :2], out[c, 2] = x[c, :2] / rho[:, None] * pa[:, None], sign[c, 2] * ph
        r = np.flatnonzero((kind != BOX) & (kind != CYLINDER))
        if len(r):
            y = x[r].copy()
            y[:, 2] -= np.clip(y[:, 2], -half[r], half[r])
            out[r] = y / (np.sqrt((y * y).sum(axis=1)) + 1e-12)[:, None]
        return d, who, np.einsum("nj,nij->ni", out, self.R[who])

    def rays(self, eye, d):
        """(way along each d to the first shape, which one); inf: none. A ray that begins inside of a shape doesn't meet it"""
        o, D = np.einsum("mi,mij->mj", eye - self.p, self.R)[:, None], np.einsum("ni,mij->mnj", d, self.R)
        t = np.full(D.shape[:2], np.inf)
        with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
            b = self.box
            if b.any():
                s = self.s[b][:, None]
                one, two = (-s - o[b]) / D[b], (s - o[b]) / D[b]
                near, far = np.minimum(one, two).max(axis=2), np.maximum(one, two).min(axis=2)
                t[b] = np.where((far >= near) & (near > 0.), near, np.inf)
            for i in np.flatnonzero(~b):
                q, e, r, h = D[i], o[i, 0], self.s[i, 0], self.half[i] if self.kind[i] != CYLINDER else self.s[i, 1]
                if self.kind[i] != BALL:
                    a, m, c = (q[:, :2] ** 2).sum(axis=1), q[:, :2] @ e[:2], e[:2] @ e[:2] - r * r
                    x = (-m - np.sqrt(m * m - a * c)) / a
                    t[i] = np.where((x > 0.) & (np.abs(e[2] + x * q[:, 2]) <= h), x, np.inf)
                for end in (-h, h):
                    if self.kind[i] == CYLINDER:
                        x = (end - e[2]) / q[:, 2]
                        ok = ((e[:2] + x[:, None] * q[:, :2]) ** 2).sum(axis=1) <= r * r
                    else:
                        f = e - (0., 0., end)
                        a, m, c = (q ** 2).sum(axis=1), q @ f, f @ f - r * r
                        x = (-m - np.sqrt(m * m - a * c)) / a
                        ok = np.sign(end) * (e[2] + x * q[:, 2]) >= h - 1e-12 if h else True
                    t[i] = np.where((x > 0.) & ok & (x < t[i]), x, t[i])
        who = t.argmin(axis=0)
        return t[who, np.arange(len(d))], who


class Robot:
    """The model of the planner at the joints and jaws as read, and how everything on it moves with every joint. ``q``: {hand: joints as read}, ``base``: m, ``jaw``: {hand: m}, ``unseen``: what the camera can't see, its own housing"""

    def __init__(self, world, q, base, jaw, hand, unseen=(), step=1e-3):
        m, v = world.m, world.v

        def at(dq):
            world.set(q["a"] + dq, q["b"] + dq, base=(base, 0., 0.), gaps=(jaw["a"], jaw["b"]))
            return v.geom_xpos.copy(), v.geom_xmat.reshape(-1, 3, 3).copy(), {k: world.tcp(k)[0] for k in "ab"}
        self.base, self.names, self.kind, self.size, self.hand = base, list(world.names), m.geom_type.copy(), m.geom_size.copy(), hand
        moves = [at(step * e) for e in np.eye(6)]
        self.p, self.R, self.tcp = at(np.zeros(6))
        self.dp = np.array([(p - self.p) / step for p, _, _ in moves])
        self.dw = np.array([Rotation.from_matrix(R @ self.R.transpose(0, 2, 1)).as_rotvec() / step for _, R, _ in moves])
        self.dt = {k: np.array([(t[k] - self.tcp[k]) / step for *_, t in moves]).T for k in "ab"}          # 3 x 6
        # what an arm carries: it follows the lift upwards or turns or goes along with another joint. The weight on the other end of the belt goes down
        solid = np.isin(self.kind, (BOX, CAPSULE, CYLINDER, BALL))
        carried = solid & ((np.abs(self.dp[1:]).max(axis=(0, 2)) > 1e-6) | (np.abs(self.dw[1:]).max(axis=(0, 2)) > 1e-6) | (self.dp[0, :, 2] > .5))
        self.of = {k: np.array([bool(c and n and n[0] == k) for c, n in zip(carried, self.names)]) for k in "ab"}
        self.others = solid & [bool(n) and n not in unseen for n in self.names]

    def shapes(self, which):
        return Shapes(self.kind[which], self.p[which], self.R[which], self.size[which])


class Arm:
    """One arm of a Robot: its shapes, and where they go"""

    def __init__(self, robot, k, bulk=0.):
        i = np.flatnonzero(robot.of[k])
        self.hand = np.array([robot.names[n][1:] in robot.hand for n in i])
        self.shapes = robot.shapes(i)
        if bulk:
            s = self.shapes.s
            self.shapes = Shapes(self.shapes.kind, self.shapes.p, self.shapes.R, np.where(self.hand[:, None] & (s > 0.), np.maximum(s + bulk, .0005), s))
        self.dp, self.dw = robot.dp[:, i], robot.dw[:, i]
        self.tcp, self.dt = robot.tcp[k], robot.dt[k]

    def at(self, y):
        return self.shapes.moved(np.tensordot(y, self.dp, 1), np.tensordot(y, self.dw, 1)) if y.any() else self.shapes


class View:
    """What of a frame can show this arm, and what of the arm it should show"""

    def __init__(self, image, camera, robot, k, arm, other, points=1200, rays=5000):
        self.eye, self.camera = np.asarray(camera.eye) + (robot.base, 0., 0.), camera
        self.X, self.each, self.S = np.zeros((0, 3)), 1, np.zeros((0, 3))
        s, a = arm.shapes, camera.axes
        corners = (s.p[:, None] + s.reach[:, None] * np.array([[i, j, l] for i in (-1, 1) for j in (-1, 1) for l in (-1, 1)])).reshape(-1, 3)
        z = (corners - self.eye) @ a.T
        z = z[z[:, 2] > .15]
        if not len(z):
            return
        h, w = image.shape
        u, v = self.pixel(z)
        u0, u1, v0, v1 = max(0., u.min() - 16), min(w - 1., u.max() + 16), max(0., v.min() - 16), min(h - 1., v.max() + 16)
        if u0 >= u1 or v0 >= v1:
            return
        depth = image * 1e-3
        self.low = minimum_filter(np.where(depth > 0., depth, np.inf), 3)           # the nearest of nine pixels: one at an edge is no hole
        step = max(1, int(np.sqrt((u1 - u0 + 1) * (v1 - v0 + 1) / 12000)))
        V, U = (x.ravel() for x in np.mgrid[int(v0):int(v1) + 1:step, int(u0):int(u1) + 1:step])
        d = depth[V, U]
        V, U, d = V[d > 0.], U[d > 0.], d[d > 0.]
        X = self.eye + camera.rays[V * w + U] * d[:, None]
        X = X[((X > (s.p - s.reach).min(axis=0) - NEAR) & (X < (s.p + s.reach).max(axis=0) + NEAR)).all(axis=1)]
        if len(X):
            X = X[s.least(X)[0] < NEAR]
        if len(X) and len(other):
            some = other.close(X.min(axis=0) - OWN, X.max(axis=0) + OWN)
            if len(some):
                X = X[some.least(X)[0] > OWN]
        self.pixels = len(X) * step * step
        few = max(1, -(-len(X) // points))
        self.X, self.each = X[::few], step * step * few
        step = max(2, int(np.ceil(np.sqrt((u1 - u0 + 1) * (v1 - v0 + 1) / rays))))
        V, U = (x.ravel() for x in np.mgrid[int(v0):int(v1) + 1:step, int(u0):int(u1) + 1:step])
        way = camera.rays[V * w + U]
        far, who = s.rays(self.eye, way)
        g = np.isfinite(far) & (far > BLIND)
        far, who, way = far[g], who[g], way[g]
        if len(far) and len(other):
            place = self.eye + way * far[:, None]
            some = other.close(np.minimum(place.min(axis=0), self.eye), np.maximum(place.max(axis=0), self.eye))
            if len(some):
                g = some.rays(self.eye, way)[0] > far
                far, who, way = far[g], who[g], way[g]
        self.S, self.who, self.share = self.eye + way * far[:, None], who, step * step

    def pixel(self, z):
        return z[:, 0] / z[:, 2] * self.camera.f + self.camera.width / 2 - .5, z[:, 1] / z[:, 2] * self.camera.f + self.camera.height / 2 - .5

    def through(self, arm, t, y, w, deep=.008):
        """(pixels at which the arm should stand and the camera saw something behind it, pixels at which it should stand and the camera saw anything)"""
        S = self.S
        if not len(S):
            return 0, 0
        if y.any():
            S = S + np.tensordot(y, arm.dp, 1)[self.who] + np.cross(np.tensordot(y, arm.dw, 1)[self.who], S - arm.shapes.p[self.who])
        S = S + t
        if w.any():
            S = S + np.cross(w, S - self.eye)
        z = (S - self.eye) @ self.camera.axes.T
        u, v = (np.rint(x).astype(int) for x in self.pixel(z))
        g = (u >= 0) & (u < self.camera.width) & (v >= 0) & (v < self.camera.height)
        d = self.low[v[g], u[g]]
        seen = np.isfinite(d)
        return int((d[seen] > z[g, 2][seen] + deep).sum()) * self.share, int(seen.sum()) * self.share


def solve(X, eye, arm, x, s, loose, trials, prior):
    """Gauss and Newton on x = (t, w, y): the camera stands t off and is turned by w, the readings err by y -> (x, information)"""
    for _ in range(trials):
        t, w, y = x[:3], x[3:6], x[6:]
        Y = X - t - np.cross(w, X - eye)
        d, who, out = arm.at(y).look(Y)
        J = np.empty((len(X), 12))
        J[:, :3], J[:, 3:6] = -out, np.cross(out, X - eye)
        r = Y - arm.shapes.p[who] - np.tensordot(y, arm.dp, 1)[who]
        J[:, 6:] = -np.einsum("ni,jni->nj", out, arm.dp[:, who] + np.cross(arm.dw[:, who], r))
        weight = 1. / np.sqrt(1. + (d / loose) ** 2) if loose > .002 else 1. / (1. + (d / loose) ** 2) ** 2
        weight *= min(1., s.alike / len(X)) / s.noise ** 2
        A = (J * weight[:, None]).T @ J + np.diag(prior)
        step = -np.linalg.solve(A, (J * weight[:, None]).T @ d + prior * x)
        large = np.abs(step[:3]).max()
        x = x + step * min(1., .006 / max(large, 1e-9))
        if large < 2e-5:
            break
    return x, A


def fit(image, camera, robot, k, s=Settings(), bulk=0.):
    """Lay the arm k of the robot over the frame -> dict(x: (t, w, y), A and b: what the points alone say of it, A x = b, seen: m, where the camera sees the tips less where the readings put them, std, rest, through, margin, points) or None"""
    arm = Arm(robot, k, bulk)
    prior = 1 / np.square(np.r_[s.camera, np.full(3, s.turn), s.zero])
    view = View(image, camera, robot, k, arm, robot.shapes(np.flatnonzero(robot.others & ~robot.of[k])))
    if len(view.X) < 30:
        return None
    few, none = view.X[::max(1, len(view.X) // 300)], np.zeros(3)
    lever = np.hstack([np.eye(3), np.array([np.cross(e, arm.tcp - view.eye) for e in np.eye(3)]).T, arm.dt])

    def cost(x, X, each):
        d = np.abs(arm.at(x[6:]).least(X - x[:3] - np.cross(x[3:6], X - view.eye))[0])
        hole, seen = view.through(arm, x[:3], x[6:], x[3:6])
        return (np.minimum(d, s.cap).sum() / s.cap * each + hole) / max(1, len(X) * each + seen), hole / max(1, seen), d
    each, begin = view.each * len(view.X) / len(few), []
    for a in (0., .010, -.010):
        for b in (0., .010, -.010):
            for c in (0., .007, -.007):
                x = np.r_[a, b, c, np.zeros(9)]
                begin.append((cost(x, few, each)[0], len(begin), x))
    ends = []
    for _, i, x in sorted(begin)[:s.starts]:
        x, _ = solve(few, view.eye, arm, x, s, s.loose, 10, prior)
        ends.append((cost(x, few, each)[0], i, x))
    ends.sort()
    best, _, x = ends[0]
    other = [e for e, _, z in ends[1:] if np.linalg.norm(lever @ (z - x)) > .005]
    x, _ = solve(view.X, view.eye, arm, x, s, s.loose, 10, prior)
    x, A = solve(view.X, view.eye, arm, x, s, s.tight, 6, prior)
    _, hole, d = cost(x, view.X, view.each)
    C = lever @ np.linalg.inv(A) @ lever.T
    return dict(x=x, A=A - np.diag(prior), b=A @ x, seen=lever @ x, std=float(np.sqrt(np.linalg.eigvalsh(C)[-1])), rest=float(np.median(d)), through=hole, margin=float(min(other) - best) if other else 1., points=int(view.pixels))


def believed(f, s):
    return f is not None and f["std"] <= s.std and f["rest"] <= s.rest and f["through"] <= s.through and f["margin"] >= s.margin


class Memory:
    """What the looks of one run have said: how the camera stands off and is turned, which both hands share, and by how much the reading of every joint errs. x = (t, w, y of a, y of b)"""

    def __init__(self, s=Settings()):
        self.s, self.x, self.P = s, np.zeros(18), np.diag(np.r_[np.square(s.camera), np.full(3, s.turn ** 2), np.square(s.zero), np.square(s.zero)])
        self.looks = 0

    def part(self, k):
        return np.r_[np.arange(6), (6 if k == "a" else 12) + np.arange(6)]

    def lever(self, k, arm_dt, r):
        """what every unknown does at a place r from the camera that moves with the joints of k by arm_dt"""
        out = np.zeros((3, 18))
        out[:, :3], out[:, 3:6], out[:, self.part(k)[6:]] = np.eye(3), np.array([np.cross(e, r) for e in np.eye(3)]).T, arm_dt
        return out

    def add(self, fits):
        """{hand: fit} of one look"""
        if not fits:
            return
        if self.looks:
            self.P[:3, :3] += np.diag(np.square(self.s.drift))
        A = np.linalg.inv(self.P)
        b = A @ self.x
        for k, f in fits.items():
            i = self.part(k)
            A[np.ix_(i, i)] += f["A"]
            b[i] += f["b"]
        self.x, self.P = np.linalg.solve(A, b), np.linalg.inv(A)
        self.looks += 1


def jacobian(kin, q, h=1e-4):
    p = kin.fk(q)[0]
    return np.array([(kin.fk(q + h * e)[0] - p) / h for e in np.eye(6)]).T


def ahead(kin, path, q, off):
    """How the joints will stand off from their command at the end of ``path`` (joint goals one after the other), when they stand ``off`` from the command ``q`` now: the play lies on the side to which each was driven last"""
    half = float(np.median(np.abs(off[1:])))
    if half < PLAY:
        return None
    room, state = np.r_[0., np.full(5, half)], q + off
    for goal in path:
        state = np.clip(state, goal - room, goal + room)
    return state - goal


class Second:
    """The second form for one run. ``prog``, ``kin``: the program and the kinematics of the controller, ``world``: the model of its planner, ``hand``: names of the parts of a hand, ``unseen``: of the housing of the camera"""

    def __init__(self, prog, kin, world, camera, hand, unseen, s=Settings(), bulk=0.):
        self.prog, self.kin, self.world, self.camera, self.hand, self.unseen, self.s, self.bulk = prog, kin, world, camera, hand, unseen, s, bulk
        self.memory = Memory(s)
        self.grips = {k: next(x for x in prog.segments if k in x.grip) for k in "ab" if any(k in x.grip for x in prog.segments)}

    def __call__(self, image, arms, t, base, q, read, jaw, trim, aside={}):
        """image: the frame. t: s of the program at which the robot stands. q: joints as sent, read: as read, trim: m, the correction that is already in q, each {hand: }. ``aside``: {hand: (s of the program, [joint goals])}, a way of its own that
        it will take there (the third form)
        -> ({hand: m, what will be off at the grip}, {hand: fit or None})"""
        s, robot = self.s, Robot(self.world, read, base, jaw, self.hand, self.unseen)
        fits = {k: fit(image, self.camera, robot, k, s, self.bulk) for k in arms}
        good = {}
        for k, f in fits.items():
            if f is None:
                continue
            f["offset"] = robot.tcp[k] + f["seen"] - self.kin[k].fk(q[k])[0] - (base, 0., 0.)
            f["used"] = believed(f, s) and np.linalg.norm(f["offset"]) <= s.most
            if f["used"] and self.memory.looks:
                f["news"] = float(np.linalg.norm(f["seen"] - self.memory.lever(k, robot.dt[k], robot.tcp[k] - np.asarray(self.camera.eye) - (base, 0., 0.)) @ self.memory.x))
                f["used"] = f["news"] <= s.change
            if f["used"]:
                good[k] = f
        self.memory.add(good)
        return ({k: self.told(k, robot, t, q[k], read[k], trim[k], aside=aside.get(k)) for k in arms} if good else {}), fits

    def anew(self, k, t, base, q, read, trim, touched):
        """The third form: ``told`` once more without a look, when this hand has gone a way that the program doesn't know, or stands after it has rested at the last look. q, read: joints as sent last and as read, trim: m, all that is added to
        the program now. ``touched``: its height comes from a touch of the table, so it goes on at that height"""
        here = SimpleNamespace(base=base, tcp={k: self.kin[k].fk(read)[0] + (base, 0., 0.)})
        return self.told(k, here, t, q, read, trim, high=trim[2] if touched else None)

    def told(self, k, robot, t, q, read, trim, dt=.05, high=None, aside=None):
        """What will be off when this hand grips, by all that the looks have said. ``high``: m, the height that it keeps over the program whatever they say. ``aside``: see __call__"""
        kin, i, off, here = self.kin[k], "ab".index(k), read - q, robot.tcp[k] - (robot.base, 0., 0.)
        x = self.memory.x[self.memory.part(k)]
        eye = np.asarray(self.camera.eye)
        now = x[:3] + np.cross(x[3:6], here - eye) + jacobian(kin, q) @ (off + x[6:])
        if k not in self.grips or self.grips[k].t0 <= t:
            return now
        end, to = self.grips[k].t0, now if high is None else np.append(now[:2], -high)
        times = np.append(np.arange(t, end, dt), end)
        there = [self.prog.at(round(float(z), 7)) for z in times]
        if aside is not None:
            n = int(np.searchsorted(times, aside[0] + 1e-6))
            there[n:n] = [(None, {i: goal}) for goal in aside[1]]
        path = [kin.nudge(np.array(there[0][1][i], dtype=float), trim * (1 - u) - to * u)[0] for u in np.linspace(0., 1., 9)[1:]] + [kin.nudge(np.array(z[1][i], dtype=float), -to)[0] for z in there]
        last = ahead(kin, path, q, off)
        goal = path[-1]
        return x[:3] + np.cross(x[3:6], kin.fk(goal)[0] - eye) + jacobian(kin, goal) @ ((off if last is None else last) + x[6:])
