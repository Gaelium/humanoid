"""After closing, confirm that the article is held; after a miss back off, look and feel again, and try once more
with a different grasp. Nothing has been lifted at that point, so a second try costs time but drops nothing.

Reused from fable.recover: the limits on the jaw opening and the order back out, look, try. Its executor plans again
for each try; here the same plan is entered again with the hand moved along its own pad, which needs no planner.
How a second attempt is scored stands in plant/attempts.py.
"""
from dataclasses import dataclass

import numpy as np

from fable.plan import Context, Planner
from fable.skills_bimanual import SUPPORTS, ExactWorld

from .core import Part

ROOM = .004                     # m, clearance asked of the moved grasp
SETUP, CHECK = 1., .001         # s of robot time that the search for another grasp takes: once, and per collision check
                                # (90,000 checks of a full plan take 75 s on this laptop)


@dataclass(frozen=True)
class Settings:
    tries: int = 1              # new attempts after the first
    narrow: float = .0015       # m under the expected opening, or
    share: float = .02          # this share of it: closed on nothing or on an edge (a spoon held by its edge read
                                # 1.8 mm under; recover allows 4 mm and 7 % because it does not know the size)
    wide: float = .005          # m over it, as in recover: something else is between the jaws. Twice this for a dish
                                # in two hands: flat pads across the curved 8 mm wall close to 12.2 to 12.5 mm
    load: float = 0.            # least jaw load, as a share of what the commanded force should give. Off here: the
                                # rack of the simulated hand holds by friction and its motor shows no load (0.003)
    along: tuple = (.012, -.012, .008, -.008)   # m along the pad for the next grasp, first that is clear


class Retry(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s = settings
        segs = ctl.prog.segments
        i = [s.name for s in segs].index("Grip")
        self.next = segs[i + 1]
        self.enter = segs[i - 1]
        self.width = getattr(ctl.prog, "width", None)
        self.on = self.width is not None and self.enter.name == "Enter"
        self.last = []
        why = None if self.on else "the program does not carry the expected jaw opening (prog.width)" if self.width is None \
            else "the program has no entry to repeat"
        self.log = ctl.log["retry"] = dict(on=self.on, why=why, checks=[])

    def during(self, name, u):
        if name == "Grip":
            self.last = (self.last if u else [])[-23:] + [self.ctl.reading]

    def held(self):
        """(verdict, numbers) from the jaws alone: how far they closed and how hard they press."""
        out, ok = {}, True
        for k in self.ctl.arms:
            gap = float(np.median([r.jaw[k] for r in self.last]))
            load = float(np.mean([abs(r.jaw_load[k]) for r in self.last]))
            want = self.ctl.prog.effort / self.ctl.spec.jaws[k].max_force
            low = self.width - max(self.s.narrow, self.s.share * self.width)
            why = "narrow" if gap < low else "wide" if gap > self.width + len(self.ctl.arms) * self.s.wide else \
                "loose" if load < self.s.load * want else "held"
            ok &= why == "held"
            out[k] = dict(verdict=why, gap_mm=round(1e3 * gap, 2), load=round(load, 3))
        return ok, out

    def before(self, name):
        ctl = self.ctl
        if not self.on or ctl.segment() is not self.next:
            return
        ok, seen = self.held()
        self.log["checks"].append(dict(attempt=ctl.attempt, held=ok, width_mm=round(1e3 * self.width, 2), **seen))
        if ok:
            return
        yield from self.leave()
        if ctl.attempt > self.s.tries:
            self.log["gave_up"] = True
            ctl.k = ctl.ticks                       # nothing to carry: stop here, hands free
            return
        ctl.attempt += 1
        ctl.redo = True
        move, checks = self.other()
        self.log.update(along_mm=1e3 * move, search_s=SETUP + CHECK * checks)
        for _ in range(round((SETUP + CHECK * checks) / ctl.step_s)):
            yield ctl.wait("Back off")              # thinking takes time: the robot stands still meanwhile
        for u in np.linspace(0., 1., 101)[1:]:
            for k in ctl.arms:
                ctl.shift[k][2] = move * u ** 3 * (10 - 15 * u + 6 * u * u)
            yield ctl.wait("Back off")
        ctl.back_to("Enter")

    def leave(self):
        """Open, go back the way the hand came in, and forget the corrections but the height."""
        ctl = self.ctl
        for _ in range(round(2.5 / ctl.step_s)):
            yield ctl.wait("Back off")
            if min(ctl.reading.jaw[k] for k in ctl.arms) > .9 * ctl.prog.gap:
                break
        for t in np.arange(self.enter.t1, self.enter.t0 - 1e-9, -ctl.step_s):
            goals = ctl.prog.at(max(self.enter.t0, round(float(t), 7)))[1]
            ctl.plain.q.update({k: goals["ab".index(k)].copy() for k in ctl.arms})
            yield ctl.wait("Back off")
        yield from ctl.glide("Back off", {k: np.array([0., 0., ctl.trim[k][2], 0.]) for k in ctl.arms})

    def other(self):
        """First move along the pads that keeps the planned way clear in the believed room, else no move, and the number
        of collision checks it took."""
        ctl, prog = self.ctl, self.ctl.prog
        w = ExactWorld(prog.c)
        p = Planner(w)
        release = next(s.t0 for s in prog.segments if s.name == "Release")
        for move in self.s.along:
            shift = np.array([0., 0., move])
            for t in np.r_[np.linspace(self.enter.t0, self.enter.t1, 6), np.linspace(self.next.t0, release, 14)]:
                _, q, base, _, _ = prog.at(round(float(t), 7))
                q = np.array(q)
                good = True
                for k in ctl.arms:
                    q["ab".index(k)], ok = ctl.moved(k, q["ab".index(k)], np.zeros(4), shift)
                    good &= ok
                still = t <= self.enter.t1
                ctx = Context(base=base, gaps=(prog.gap,) * 2, held=ctl.arms, graze=SUPPORTS, ignore_article=not still)
                room, _, fixed = p.clearance(ctx, q)
                if not (good and fixed and room >= ROOM):
                    break
            else:
                return move, p.calls
        return 0., p.calls
