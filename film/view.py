"""Where the camera stands: a fixed rule per task, no choice by looks.

The rule: from the task's preferred direction (those of robot/home.py), and from the other directions in a fixed order, look at the
points that matter at fixed moments of the run. Count how many can be seen, by rays through the model, so that a wall, a cabinet or
the arm in the way counts against a direction. Take the best; one within CLOSE of the best that is nearer to the preferred
direction wins. The distance is the smallest that keeps every point inside the picture. The camera then stands still.
"""
import mujoco as mj
import numpy as np

PREFERRED = dict(sink=(60, -50), rack=(60, -50), shelf=(49, -12), handoff=(76, -14), plate=(49, -26), bowl=(49, -26), drawer=(38, -14), cupboard=(38, -14))
TURNS = (0, 20, -20, 40, -40, -100, -120, -80, -140)       # degrees from the preferred direction; the last four look from the robot's left
TILTS = (0, -15, -30, 10)
CLOSE = .03
FOVY = 45.
EDGE = .86              # points stay inside this part of the picture


def axes(azimuth, elevation):
    """-> forward, right, up of a MuJoCo free camera"""
    a, e = np.radians([azimuth, elevation])
    f = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    r = np.array([np.sin(a), -np.cos(a), 0.])
    return f, r, np.cross(r, f)


def fit(points, direction, aspect, least, low=0., fovy=FOVY):
    """-> (look at, distance) so that all points are in the picture. low: share of the picture that stays free at the lower edge."""
    f, r, u = axes(*direction)
    p, tan = np.asarray(points, dtype=float), np.tan(np.radians(fovy) / 2) * EDGE
    middle = lambda v: .5 * ((p @ v).min() + (p @ v).max())
    at = middle(f) * f + middle(r) * r + middle(u) * u
    d = p - at
    need = np.maximum(np.abs(d @ r) / (tan * aspect), np.abs(d @ u) / (tan * (1. - low / EDGE))) - d @ f
    distance = max(least, float(need.max()))
    return at - low * distance * np.tan(np.radians(fovy) / 2) * u, distance


def camera(at, distance, direction):
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:], cam.distance, (cam.azimuth, cam.elevation) = at, distance, direction
    return cam


def eye(at, distance, direction):
    return np.asarray(at) - distance * axes(*direction)[0]


def project(point, cam, width, height, fovy=FOVY):
    """-> pixel of a point, or None when it is behind the camera"""
    f, r, u = axes(cam.azimuth, cam.elevation)
    d = np.asarray(point) - eye(cam.lookat, cam.distance, (cam.azimuth, cam.elevation))
    depth = d @ f
    if depth <= 0:
        return None
    scale = .5 * height / np.tan(np.radians(fovy) / 2) / depth
    return .5 * width + scale * (d @ r), .5 * height - scale * (d @ u)


def sights(take, wide):
    """[(moment, point, what)] that must stay visible. what: "article", "goal" or a hand's letter."""
    m, about = take.m, take["about"]
    t0, t1 = 0. if wide else max(0., take.grip - 1.5), take.t[-1]
    out, box, corners = [], [m.geom(n).id for n in about["article"]], []
    some = box[::max(1, len(box) // 5)]                 # a few of its parts, spread over it
    ring = np.array(about["goal"]) + .045 * np.array([[1., 0., .1], [0., 1., .1], [-1., 0., .1], [0., -1., .1]])
    for t in (*np.linspace(t0, t1, 12), t1, t1, t1):   # the end state counts four times: it shows the verdict
        v = take.at(t)
        out += [(t, v.geom_xpos[g].copy(), "article") for g in some]
        corners += [v.geom_xpos[g] + s * min(.15, m.geom_rbound[g]) * e for g in box for s in (-1, 1) for e in np.eye(3)]
        out += [(t, v.site(h + "tcp").xpos.copy(), h) for h in about["hands"] if wide or t >= take.grip > 0.]
        if not about["furniture"]:
            out += [(t, p, "goal") for p in ring]
        if wide:
            corners += [v.body("base").xpos + d for d in ([-.2, -.3, 0.], [-.2, .3, 0.], [0., 0., 1.45])]
            corners += [v.site(h + "tcp").xpos.copy() for h in "ab"]
    return out, np.array(corners + [p for _, p, _ in out])


def seen(take, looks, at, distance, direction):
    """Share of the points that can be seen from there. The hand that holds the article may cover it: that counts half."""
    m, v, score, who = take.m, None, 0., np.zeros(1, dtype=np.int32)
    frm, last = eye(at, distance, direction), None
    root = m.body_rootid[m.geom_bodyid]
    robot, article = m.body("base").id, {m.geom(n).id for n in take["about"]["article"]}
    for t, p, what in looks:
        if t != last:
            v, last = take.at(t), t
        ray = p - frm
        far = mj.mj_ray(m, v, frm, ray, None, 1, -1, who)       # as a share of the way to the point
        g = int(who[0])
        if g < 0 or far >= 1. - .015 / np.linalg.norm(ray) or what == "article" and g in article:
            score += 1.
        elif root[g] == robot:
            name = m.body(m.geom_bodyid[g]).name
            score += 1. if name[:1] == what else .5
        elif g in article:
            score += .7
    return score / len(looks)


def choose(takes, aspect, wide=False, least=.75, low=0.):
    """One still camera for one or more takes of the same request. -> (camera, share of points seen, candidates tried)"""
    task = takes[0]["record"]["request"]["task"]
    turn, tilt = (57, -18) if wide else PREFERRED.get(task, (49, -34))
    looks = [sights(z, wide) for z in takes]
    points, tried = np.concatenate([c for _, c in looks]), []
    for n, (dt, de) in enumerate((a, e) for e in TILTS for a in TURNS):
        direction = turn + dt, max(-75, min(-6, tilt + de))
        at, distance = fit(points, direction, aspect, least, low)
        tried.append((np.mean([seen(z, k, at, distance, direction) for z, (k, _) in zip(takes, looks)]), -n, camera(at, distance, direction)))
        if tried[-1][0] > .995:
            break
    best = max(s for s, _, _ in tried)
    share, _, cam = max((z for z in tried if z[0] >= best - CLOSE), key=lambda z: z[1])
    return cam, float(share), len(tried)
