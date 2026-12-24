"""The camera on the hand, world side. Three of them, and only the last two may be quoted.

Camera   option ``look``. NOT HONEST, kept so that the lists p3a-*, p3b-* and pkg3-* with look can be run again. No image is made: it knows where the
         article is relative to the hand that carries it and adds noise, a fixed mounting error, delay and lost frames. It has no place on the
         hand, no field of view and no occlusion: it sees through the hand, the table and the neighbours up to 15 cm from the article's edge. Its
         noise is new in every frame, so averaging removes it, and it knows the height as well as the sideways place. It never mistakes anything.
Pictures option ``eye``, hand "eyed" (control/eye.py says which part, where it sits and where its figures come from). Every shot is a small depth
         picture of the real scene, made with one ray per pixel (mj_multiRay) from the true place of the camera. The controller gets the picture and
         has to find the article in it. Hand, fingers, table, neighbours and the article itself hide what is behind them.
Rays     option ``eye`` with {"model": "rays"}. The same rays, but only to count what is seen. The place it sends is the truth with an error of the
         size that control.eye.Finder makes on such pictures (plant/views.py compares the two).

All of them report the article in the start frame of the base AS THE ENCODERS OF THAT ARM SEE IT. Joint zero and play are therefore corrected like a
wrong map.

What Pictures and Rays assume. Nobody has measured any of it; only the first line is from the maker:
  88 x 65 degrees, blind below 4 cm, error up to 1 % of the distance at 50 cm.
  Noise of a pixel, new in every picture: .02 / m x distance squared (that is the 1 % at 50 cm, .45 mm at 15 cm), divided by the cosine of the slant
      (at most four times), shared by pixels that touch.
  Error that stays for the whole run and that no averaging removes: a scale of .7 % (one sigma) and a smooth bend of the picture of .4 %, both growing with the
      slant (one and a half times at 45 degrees); the camera stands 1 mm (each axis) and .3 degrees (each axis) from where its calibration says.
  Holes: 5 % of the pixels at random, 6 % in blobs, what only one of the two lenses sees, and surfaces that are seen at more than 60 to 80 degrees.
  80 ms from exposure to the controller: 60 ms of the camera and 20 ms to find the article. One picture every 50 ms; two hands take turns. 15 % of
      the pictures never arrive.
What is left out, and makes the simulated camera kinder than a real one: glossy, black, clear and plain white surfaces, on which stereo fails (the article,
      the hands and the table all have enough texture here); sunlight; motion blur; dirt; wrong time stamps; an article whose shape differs from
      what the robot believes. The room's description has the exact size of the article, except for the camera controller, which estimates it.
"""
from collections import deque
import copy
from dataclasses import dataclass

import mujoco as mj
import numpy as np

from control.eye import GROUP, OPTICS, Finder
from control.look import HandLook
from fable import kin


@dataclass(frozen=True)
class Lens:
    """Reading model of one wrist camera. Assumed figures, not measurements. Not honest, see above."""
    honest = False
    noise: float = .0015        # m, one sigma per axis and frame
    turn: float = .02           # rad, one sigma of the heading
    mount: float = .0007        # m, one sigma per axis of an error that stays for the whole run
    delay: float = .050         # s from exposure to the controller
    every: float = .050         # s between frames; two hands take turns
    loss: float = .15           # chance that a frame never arrives
    far: float = .15            # m from the TCP to the edge of the article, beyond that nothing is seen


class Camera:
    def __init__(self, lens, tags, seed):
        self.z, self.tags = lens, tags
        self.rng = np.random.default_rng([seed, 5050])
        self.mount = {k: self.rng.normal(0., lens.mount, 3) for k in "ab"}
        self.late = deque()
        self.n = 0

    def frame(self, robot, reading):
        z = self.z
        if reading.t + 1e-9 >= self.n * z.every:
            tag = self.tags[self.n % len(self.tags)]
            self.n += 1
            noise, turn, lost = self.rng.normal(size=3), self.rng.normal(), self.rng.random() < z.loss
            self.late.append((reading.t + z.delay, None if lost else self.shot(robot, reading.t, tag, noise, turn)))
        if self.late and self.late[0][0] <= reading.t + 1e-9:
            return self.late.popleft()[1]
        return None

    def shot(self, robot, t, tag, noise, turn):
        v, d = robot.v, robot.task.d
        i = "ab".index(tag)
        article, hand = v.body("article"), v.site(tag + "tcp")
        gap = article.xpos - hand.xpos
        if np.linalg.norm(gap) - .5 * max(d["dims"][:2]) > self.z.far or robot.servo.gap().reshape(2, 2)[i].sum() < .02:
            return HandLook(t=t, valid=False, tag=tag)
        enc, _ = robot.servo.sensor.position()
        pose = kin.forward(robot.kin[tag].arm, enc[6 * i:6 * i + 6], (robot.servo.sensor.odometry()[0], 0., 0.))
        turned = kin.hand_axes(pose) @ hand.xmat.reshape(3, 3).T    # what the encoders believe against the truth
        at = pose[:3] + turned @ (gap + self.mount[tag] + self.z.noise * noise)
        axis = turned @ article.xmat.reshape(3, 3)[:, 0]
        return HandLook(t=t, valid=True, pose=np.r_[at, np.arctan2(axis[1], axis[0]) + self.z.turn * turn],
                        sigma=np.array([self.z.noise] * 3 + [self.z.turn]), tag=tag)


@dataclass(frozen=True)
class Glass:
    """Figures of Pictures and Rays. Assumed, see above."""
    honest = True
    grain: float = .02          # 1/m: noise of a pixel over the square of its distance
    scale: float = .007         # share of the distance, for the whole run
    bend: float = .004          # the same, but smooth over the picture
    lean: float = .5            # how much more of these two per unit of the tangent of the slant
    shift: float = .001         # m, one sigma per axis: the camera is not quite where its calibration says
    swing: float = .0052        # rad, one sigma per axis
    drop: float = .05           # share of pixels without depth, single ones
    blobs: float = .06          # and in blobs
    steep: tuple = (60., 80.)   # degrees of slant over which depth is lost
    delay: float = .080         # s
    every: float = .050         # s
    loss: float = .15
    # Rays alone: error of the place it sends, share of the distance. Set from plant/views.py (batches pkg3-view10 and pkg3-view11, dev150 requests 0 to 29) so that
    # over all tasks it is not kinder than the finder on the pictures. The finder errs most down the picture, where long articles run out of it.
    side: tuple = (.013, .012)  # across the picture: for the whole run, and new in every frame
    down: tuple = (.036, .036)  # down the picture
    deep: tuple = (.013, .013)  # along the line of sight, times one plus the tangent of the slant
    blind: float = .15          # chance that the finder gives up on a picture that shows enough
    turn: tuple = (.05, .03)    # rad


class Pictures:
    """Depth pictures of the true scene. ``tags``: hands that hold the article, one after the other."""

    def __init__(self, glass, tags, seed, optics=OPTICS):
        self.z, self.tags, self.o = glass, tags, optics
        self.rng = r = np.random.default_rng([seed, 5051])
        self.off = {k: (r.normal(0., glass.shift, 3), r.normal(0., glass.swing, 3), r.normal(0., glass.scale), r.normal(0., glass.bend, (4, 5)),
                        r.normal(size=4)) for k in "ab"}
        self.late, self.n, self.shots, self.world = deque(), 0, 0, None
        h, w = optics.height, optics.width
        self.coarse = _smooth(4, h), _smooth(5, w)

    on = "Look", "Enter"

    def awake(self, robot):
        """The controller has the camera on only in these phases. It costs nothing but computing here to leave it on."""
        phase = robot.sent.phase if hasattr(robot, "sent") else ""
        return phase.lstrip("+") in self.on

    def frame(self, robot, reading):
        z = self.z
        due = reading.t + 1e-9 >= self.n * z.every
        self.n += due
        if due and self.awake(robot):
            tag = self.tags[(self.n - 1) % len(self.tags)]
            shape = self.o.height, self.o.width     # the same number of draws for every picture, taken or not
            draws = self.rng.normal(size=shape), self.rng.random(shape), self.rng.random((shape[0] // 7, shape[1] // 8)), self.rng.normal(size=4), self.rng.random()
            self.late.append((reading.t + z.delay, None if draws[4] < z.loss else self.shot(robot, reading.t, tag, draws)))
        if self.late and self.late[0][0] <= reading.t + 1e-9:
            return self.late.popleft()[1]
        return None

    def look(self, robot, tag):
        """-> (depth in m, nan without return; geom of each pixel; tangent of the slant; the pixels that both lenses see)."""
        m, v, o = robot.m, robot.v, self.o
        shift, swing, *_ = self.off[tag]
        hand = v.site(tag + "tcp")
        R = hand.xmat.reshape(3, 3)
        A = o.axes + np.cross(swing, o.axes)        # the camera as it really sits, rows in the frame of the hand
        A /= np.linalg.norm(A, axis=1, keepdims=True)
        eye = hand.xpos + R @ (np.asarray(o.lens) + shift + 1e-4 * A[2])
        way = o.rays @ A @ R.T
        far = np.linalg.norm(way, axis=1)
        if self.world is None:
            self.world = unbound(m)
        dist, geom = cast(self.world, v, eye, way / far[:, None], 1.2 * o.far)
        depth = np.where(geom >= 0, dist / far, np.nan)
        hit = np.flatnonzero(geom >= 0)
        other = eye + o.apart * (A[0] @ R.T)
        back = eye + way[hit] * depth[hit, None] - other
        length = np.linalg.norm(back, axis=1)
        seen = np.zeros(len(way), bool)
        seen[hit] = cast(self.world, v, other, back / length[:, None], 1.2 * o.far)[0] > length - .0015
        x = (o.rays * depth[:, None]).reshape(o.height, o.width, 3)
        n = np.cross(np.gradient(x, axis=1), np.gradient(x, axis=0)).reshape(-1, 3)
        cos = np.abs((n * o.rays).sum(axis=1)) / np.maximum(np.linalg.norm(n, axis=1) * far, 1e-12)
        slant = np.sqrt(np.maximum(1. / np.maximum(np.nan_to_num(cos), .05) ** 2 - 1., 0.))
        return depth, geom, slant, seen

    def shot(self, robot, t, tag, draws):
        z, o = self.z, self.o
        noise, single, blob, *_ = draws
        depth, geom, slant, seen = self.look(robot, tag)
        *_, scale, bend, _ = self.off[tag]
        noise = (noise + np.roll(noise, 1, 0) + np.roll(noise, 1, 1) + np.roll(noise, (1, 1), (0, 1))).ravel() / 2.
        sigma = z.grain * depth ** 2 * np.minimum(np.sqrt(1. + slant ** 2), 4.)
        stays = depth * (scale + (self.coarse[0] @ bend @ self.coarse[1].T).ravel()) * (1. + z.lean * np.minimum(slant, 2.))
        out = depth + stays + sigma * noise
        a, b = np.tan(np.radians(z.steep))
        holes = single.ravel() < z.drop + np.clip((slant - a) / (b - a), 0., 1.)
        h, w = o.height, o.width
        holes |= blob[np.minimum(np.arange(h) // 7, h // 7 - 1)][:, np.minimum(np.arange(w) // 8, w // 8 - 1)].ravel() < z.blobs
        with np.errstate(invalid="ignore"):
            good = seen & ~holes & (out > o.near) & (out < o.far)
        image = np.zeros(len(out), np.uint16)
        image[good] = np.rint(out[good] / o.unit)
        self.shots += 1
        return HandLook(t=t, valid=True, tag=tag, image=image.reshape(h, w))


class Rays(Pictures):
    """Sends a place in place of a picture. A frame counts when enough of the article is seen."""
    SHARE = .15                 # of what would be seen of the article alone. A bowl or plate this near is mostly out of the picture

    def __init__(self, glass, tags, seed, optics=OPTICS):
        super().__init__(glass, tags, seed, optics)
        self.alone = None

    def shot(self, robot, t, tag, draws):
        z, v = self.z, robot.v
        depth, geom, slant, seen = self.look(robot, tag)
        article = np.isin(geom, list(robot.task.object))
        with np.errstate(invalid="ignore"):
            on = article & seen & (depth > self.o.near) & (depth < self.o.far) & (slant < np.tan(np.radians(np.mean(z.steep))))
        if self.alone is None:
            self.alone = alone(robot.m, robot.task.object, v)
        if draws[2][0, 0] < z.blind or on.sum() < Finder.LEAST / (1. - z.drop - z.blobs) or on.sum() < self.SHARE * self.whole(robot, tag):
            return HandLook(t=t, valid=False, tag=tag)
        far, lean = float(np.median(depth[on])), 1. + min(2., float(np.median(slant[on])))
        stays, new = self.off[tag][4], draws[3]
        e = far * np.array([z.side[0] * stays[0] + z.side[1] * new[0], z.down[0] * stays[1] + z.down[1] * new[1], lean * (z.deep[0] * stays[2] + z.deep[1] * new[2])])
        i = "ab".index(tag)
        article, hand = v.body("article"), v.site(tag + "tcp")
        enc, _ = robot.servo.sensor.position()
        pose = kin.forward(robot.kin[tag].arm, enc[6 * i:6 * i + 6], (robot.servo.sensor.odometry()[0], 0., 0.))
        R, H = kin.hand_axes(pose), hand.xmat.reshape(3, 3)
        at = pose[:3] + R @ (H.T @ (article.xpos - hand.xpos) + e @ self.o.axes)
        axis = R @ H.T @ article.xmat.reshape(3, 3)[:, 0]
        return HandLook(t=t, valid=True, tag=tag, sigma=SIGMA(z), pose=np.r_[at, np.arctan2(axis[1], axis[0]) + z.turn[0] * stays[3] + z.turn[1] * new[3]])

    def whole(self, robot, tag):
        """Pixels that the article would fill with nothing in the way."""
        m, v = self.alone
        hand, body = robot.v.site(tag + "tcp"), robot.v.body("article")
        B = body.xmat.reshape(3, 3)
        turned = hand.xmat.reshape(3, 3).T @ B      # article to hand
        eye = B.T @ (hand.xpos + hand.xmat.reshape(3, 3) @ self.o.lens - body.xpos)
        way = self.o.rays @ self.o.axes @ turned
        return int((cast(m, v, eye, way / np.linalg.norm(way, axis=1, keepdims=True), self.o.far)[1] >= 0).sum())


GROUPS = np.array([g != GROUP for g in range(6)], np.uint8)       # all but the housings of the two cameras


def SIGMA(glass):
    """What Rays says of its own error: always the same numbers, the new part at 15 cm. It tells nothing about the frame."""
    return .15 * np.array([glass.down[1], glass.down[1], glass.deep[1], 0.]) + (0., 0., 0., glass.turn[1])


def unbound(m):
    """A copy of the model for ``cast``. mj_multiRay of MuJoCo 3.3.7 leaves out geoms by a bound on the angles under which their boxes are seen, and that
    bound is wrong for some things close to the eye: at a bin up to one ray in ten went through a wall or the hand. With open boxes nothing is left
    out, and the answers are those of mj_ray."""
    m = copy.copy(m)
    m.geom_aabb[:, :3], m.geom_aabb[:, 3:] = 0., 1e3
    return m


def cast(m, v, eye, way, far):
    """First return along unit vectors -> (distance, geom or -1). ``m``: from ``unbound``."""
    n = len(way)
    dist, geom = np.empty(n), np.empty(n, np.int32)
    mj.mj_multiRay(m, v, eye, np.ascontiguousarray(way).ravel(), GROUPS, 1, -1, geom, dist, n, far)
    return dist, geom


def alone(m, geoms, v):
    """A model that holds nothing but the article, standing at the origin."""
    body = v.body("article")
    B, spec = body.xmat.reshape(3, 3), mj.MjSpec()
    for g in sorted(geoms):
        q = np.empty(4)
        mj.mju_mat2Quat(q, np.ascontiguousarray(B.T @ v.geom_xmat[g].reshape(3, 3)).ravel())
        spec.worldbody.add_geom(type=mj.mjtGeom(m.geom_type[g]), size=m.geom_size[g], pos=B.T @ (v.geom_xpos[g] - body.xpos), quat=q)
    m = unbound(spec.compile())
    v = mj.MjData(m)
    mj.mj_forward(m, v)
    return m, v


def _smooth(k, n):
    """n x k: linear interpolation of k values over n pixels."""
    x = np.linspace(0., k - 1., n)
    return np.maximum(0., 1. - np.abs(x[:, None] - np.arange(k)))
