"""Two hands that unfold in the open and then drive in, where they find no way out of the folded pose at the stop.

fable.skills_bimanual drives to the stop with folded arms and unfolds there. Beside a side counter whose top the picture doesn't show, and which therefore counts as 1.65 m high, the elbows
find no way out: that refused 7 of the 17 requests of once01 that the camera controller refused. One arm has always been able to unfold farther back (fable/skills.py, Advance). Here two hands
can as well: where the usual way out fails, the same action is asked for once more with the arms unfolding up to 0.56 m farther back, or at the start of the run, and the robot drives
in with the hands above the rim. Every place of the drive is checked in the same believed room with the usual gaps, so nothing unseen becomes free. An action that unfolds at the stop stays as it was.

The drive is new, and with it what stands beside it: on a development set one bin ran into a canister with 95 N as a first build. So a drive in should stay free of the canisters also when they stand ASIDE
nearer to either side. Where that fails the hands drive in higher and come down at the stop, and where that fails too the search goes on for a while and takes the first way in that passes, or else
the roomiest that it found.

From study_seen/unfold.py on the local branch int-study8 (7e5c57c), where the skill was patched from outside.
"""
import numpy as np

from fable import kin, skills
from fable.plan import Context
from fable.skills_bimanual import FLOOR, Bimanual, shifted_pose

ITEMS = "bowl", "plate", "bin"
BACK = .08, .16, .24, .32, .40, .48, .56        # m farther back than the stop, tried in this order, then the start of the run
SLIDE = .010                                    # m between two places of the drive that are checked
ASIDE = .014                                    # m that a canister may stand nearer than believed: 10 of a first build, 4 of the arms (control/ample.py, FAR)
UP = .03, .06, .09, .12                         # m higher, tried in this order where the usual height leaves too little beside a canister
MORE = 8000                                     # checks that the search goes on for after the first way in that does not leave so much


class Unfold(Bimanual):
    def __init__(self, *given, **options):
        super().__init__(*given, **options)
        self.seen_in = dict(asked=0, found=0, higher=0, narrow=0)
        self.enough = None                      # checks after which nothing more is looked at
        self.branches = None                    # elbows of the present action
        self.beside = None                      # m, what is left beside the canisters on the drive of the present action

    def transit(self, free, q_pre):
        path = super().transit(free, q_pre)
        if path is not None:
            return path
        p, w, goal = self.p, self.w, np.array(q_pre)
        stow = np.stack([w.stow["a"], w.stow["b"]])
        self.seen_in["asked"] += 1
        for need in (p.need, FLOOR):
            if not p.ok(free, goal, need):
                continue
            for place in [*(free.base - b for b in BACK if free.base - b > .02), 0.]:
                there = free.moved(base=float(place))
                if not p.slide(there, goal, place, free.base, need, SLIDE)[0]:
                    break                       # farther back passes the same places
                if not p.slide(there, stow, 0., place, FLOOR, SLIDE)[0]:
                    continue
                path = self.reach(there, stow, goal, need)
                if path is None:
                    continue
                self.seen_in["found"] += 1
                self.place, self.over, self.beside = float(place), None, self.aside(there, goal, free.base)
                return path if self.beside >= 0. else self.higher(free, there, stow, goal, need) or path
        return None

    def reach(self, there, stow, goal, need):
        return self.p.connect(there, stow, goal, tags="ab", budget=1500, need=need) or self.one_by_one(there, stow, goal, need)

    def higher(self, free, there, stow, goal, need):
        """The same way in with the hands UP higher, down to ``goal`` at the stop. None if that leaves no more beside the canisters."""
        p, at = self.p, (free.base, 0., 0.)
        low = [kin.forward(self.w.arms[t], goal[i], at) for i, t in enumerate("ab")]
        for up in UP:
            frames, _ = self.frames([shifted_pose(x, (0., 0., up)) for x in low], low, self.branches, free.base)
            if frames is None:
                return None                     # the arms don't go up so far
            high = np.array(frames[0])
            if not self.sweep(free, frames, need)[0] or not p.slide(there, high, there.base, free.base, need, SLIDE)[0]:
                continue
            beside = self.aside(there, high, free.base)
            if beside < 0.:
                continue
            path = self.reach(there, stow, high, need)
            if path is not None:
                self.over, self.beside = low, beside
                self.seen_in["higher"] += 1
                return path
        return None

    def one_by_one(self, there, stow, goal, need):
        for first in (0, 1):
            half = stow.copy()
            half[first] = goal[first]
            one = self.p.connect(there, stow, half, tags="ab"[first], budget=1000, need=need)
            two = one and self.p.connect(there, half, goal, tags="ab"[1 - first], budget=1000, need=need)
            if two:
                return one + two[1:]
        return None

    def aside(self, there, q, stop):
        """The smallest gap of the drive in when the canisters stand ASIDE nearer on either side, m. Nothing is changed for good."""
        m = self.p.w.m
        cans = [i for i, n in enumerate(self.p.w.names) if n.startswith("neighbor")]
        at, least = m.geom_pos[cans].copy(), self.p.w.margin
        try:
            for y in (ASIDE, -ASIDE) if cans else ():
                m.geom_pos[cans] = at + (0., y, 0.)
                least = min(least, self.p.slide(there, q, there.base, stop, 0., SLIDE)[1])
        finally:
            m.geom_pos[cans] = at
        return least

    def reject(self, stage, why=None):
        if stage == "reference":                # the way in that was found can't be played
            self.enough = None
        return super().reject(stage, why)

    def candidate(self, shift, label, ha, hb, branches):
        if self.enough is not None and self.p.calls > self.enough:
            return self.reject("transit", "enough")
        self.branches = branches
        c, parts = super().candidate(shift, label, ha, hb, branches)
        if c is None or self.place is None:
            return c, parts
        base = self.room["drive"] + shift
        drive = self.p.slide(Context(base=base, gaps=(self.gap, self.gap)), parts["path"][-1], self.place, base, FLOOR, SLIDE)[1]
        parts["beside"] = self.beside
        if self.beside < 0.:                    # it plans, but the search goes on: fable.skills_bimanual takes at once only what keeps ``need``
            self.seen_in["narrow"] += 1
            self.enough = self.enough or self.p.calls + MORE
            return float(min(c, drive, FLOOR + self.beside)), parts
        return float(min(c, drive)), parts


    def program(self, best):
        prog = super().program(best)
        if "beside" in best[1]:
            prog.notes["beside_mm"] = round(1e3 * best[1]["beside"], 1)     # below 0: a canister that stands ASIDE nearer would be hit
        return prog


def make(case, room, **options):
    """As fable.skills.make."""
    return Unfold(case, room, seed=case["seed"], **options) if room["item"] in ITEMS else skills.make(case, room, **options)
