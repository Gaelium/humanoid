"""Take a spoon at the far end of its handle and out from under a cabinet on a slant, where one arm finds no plan.

The usual grasps hold the handle at most a fifth of the spoon's length from its middle, and lift straight up. Over a spoon the hand stands 335 mm high. Under a cabinet that hangs little higher
(or that the camera can't rule out: control/see.py) every millimetre of lift is missing, and every centimetre nearer to the robot helps. So here the handle may be held up to a third of the
length from its middle, square across as always, and the first move goes 60 or 100 mm towards the robot while the spoon rises by 7 or 9. The last 4 mm at the goal are steep.

Asked last, so no request that plans today changes. The gaps are the usual ones. Off by default (the planner switch handle, score/controllers.py).
"""
from math import cos, pi, sin

import numpy as np

from fable import kin, skills

from . import upward, wide

DRAWS, REFINED = 16000, 24000
ALONG = -.32, .20               # of the spoon's length, from its middle to the end of the handle and to the bowl. The handle ends at -0.40, and half a pad is 16 mm
FIRM = 15.                      # N per jaw instead of 5: so far out the bowl turned a spoon by 19 degrees between the pads (once03 49 with the exact room, mid)
OUT, RISES = (.06, .10), (.0066, .009)          # m towards the robot and up, both in the first move. The usual gap of a carried article is 6 mm
STEEP = .006, .0042            # m, the same for the very end, the other way round: a spoon that goes farther than 10 mm to the side in the last 3 mm above the table is pushed, not set down (score/way.py)
BACKS = (.13, .18, .24, .32, .40, .48, .08)     # m, as in fable/skills.py
FREE = .0035                    # m that a carried article keeps more than the hand at the grip


class Search(wide.Search):
    def draw(self):
        return dict(super().draw(), pitch=float(self.rng.uniform(.8, pi / 2)), along=float(self.rng.uniform(*ALONG)))

    def near(self, z, s):
        return dict(super().near(z, s), pitch=float(np.clip(z["pitch"] + s * self.rng.normal(0, .2), .8, pi / 2)), along=float(np.clip(z["along"] + s * self.rng.normal(0, .08), *ALONG)))

    def grasp(self, z):
        d = self.d
        a, b = d["dims"][:2]
        pose = skills.inclined(self.origin + z["along"] * a * np.array([cos(d["yaw"]), sin(d["yaw"]), 0.]), .0034, wide.STEM, z["pitch"], d["yaw"] + pi * (z["face"] % 2))
        pose[3] = kin.wrap(pose[3])
        return pose, .60 * b

    @staticmethod
    def kind(z):
        return z["tag"], z["branch"], round(z["shift"] / .05), z["face"] % 2, round(z["pitch"] / .25), round(z["turn"] / .4), round(z["along"] / .15)

    def value(self, z):
        """As in control/wide.py, and at both ends once more after the slanted move. A pose that has no room for that move counts for a little less than the planner asks for."""
        v, least = super().value(z), self.s.near
        if v < least:
            return v
        w, i = self.w, "ab".index(z["tag"])
        tcp, width = self.grasp(z)
        goal, theta = self.goal + [z["gx"], z["gy"], 0.], self.theta + z["turn"]
        base, gap, best = (self.d["drive"] + z["shift"], 0., 0.), min(.104, width + .026), -1.
        ends = np.stack([tcp, skills.moved_grasp(tcp, self.origin, goal, theta)])

        def moved(k, out, up):                  # k: 0 at the spoon's place, 1 at its goal
            q, margin = kin.inverse(w.arms[z["tag"]], ends[k:k + 1] + np.array([-out, 0., up, 0., 0., 0.]), base, z["branch"])
            if margin.min() < 0.:
                return -1.
            pair = [w.stow["a"], w.stow["b"]]
            pair[i] = q[0]
            w.set(pair[0], pair[1], base, (gap, .092) if i == 0 else (.092, gap), skills.article_pose_at(w, goal, theta) if k else None)
            self.checks += 1
            return min(.012, w.clearance(held=z["tag"], graze=self.thin)[0] - FREE)
        last = moved(1, *STEEP)
        for out in OUT if last >= least else ():
            best = max(best, min(last, moved(0, out, RISES[0]), moved(1, out, STEEP[1])))
            if best >= least:
                break
        return float(min(v, best)) if best >= least else least - .001


def ways(skill, rng):
    """The slanted carries before those of the skill, and more ways in and out."""
    usual = skill.carries

    def carries(grip, put, lip, rise):
        for out in OUT:
            for up in RISES:
                for back in BACKS:
                    f = skills.shifted(put, (-STEEP[0], 0., STEEP[1]))
                    a, e = skills.shifted(grip, (-out, 0., up)), skills.shifted(put, (-out, 0., STEEP[1]))      # e as low as f: a cabinet of steps gets lower towards the wall
                    b, d = skills.shifted(a, (-back, 0., 0.)), np.array(e)
                    d[0] = min(b[0], e[0])
                    c = .5 * (b + d)
                    c[3], c[2] = b[3], max(grip[2], put[2]) + skills.APEX
                    yield up, [a, b, c, d, e, f]
        yield from usual(grip, put, lip, rise)
    skill.carries = carries
    wide.ways(skill, rng)


def firmer(prog):
    prog.effort = max(prog.effort, FIRM)
    return prog


def plan(case, room, prepare=None, left=np.inf, **options):
    """-> (program or None, note). As control.upward.plan."""
    if room["item"] != "spoon":
        return None, dict(tried=0, why="a spoon only")
    return upward.pick(case, room, prepare, left, lambda skill: Search(skill, case["seed"], stem=True), lambda skill: ways(skill, np.random.default_rng([case["seed"], 9000])),
                       (DRAWS, REFINED), "end", firmer, **options)
