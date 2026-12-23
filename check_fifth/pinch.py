"""Fifth check: the fingers of the idle hand close on each other just before the run ends. More than 10 N on one pair of parts, and is it counted?

    entry check_fifth.pinch:search      {"index": 19}
    python -m check_fifth.pinch BATCH

score/grazes.py puts a contact of two parts of the robot down as (a, b) or (b, a), as the simulator happens to name them. A finger is made of three
shapes that count as one, so both orders come up at the same step and the force of the one pair is shared by two rows.
"""
import json
import sys
from unittest.mock import patch

from . import raw
from .rows import rows

CONTROL = '''
from rig import api
from rig.play import HookPlayer


class Pinch(HookPlayer):
    def __init__(self, prog, spec, kin, start, force=30., more=0.):
        super().__init__(prog, spec, kin)
        self.start, self.force, self.more = start, force, more       # more: both jaws open that much wider from 0.5 s before, to move the contact by less than a tick

    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        if c.t >= self.start - .5:
            c.jaw = {k: api.Grip(g.open_m + self.more, g.force_N) for k, g in c.jaw.items()}
        if c.t >= self.start - 1e-6:                # both jaws share one opening, so only a force closes this hand alone. After the release that is allowed
            c.jaw = dict(c.jaw, b=api.Grip(c.jaw["b"].open_m, self.force))
        return c


def make(prog, spec, kin, **options):
    return Pinch(prog, spec, kin, **options)
'''


def once(index, start, force=30., more=0.):
    from rig import g7
    from score import grazes, run, tricks
    made = []

    class Kept(grazes.Grazes):
        def __init__(self):
            super().__init__()
            made.append(self)
    raw.MADE.clear()
    with patch.dict(g7.STEPPERS, c=raw.Both), patch.object(run, "Grazes", Kept), tricks.package(CONTROL):
        r, = run.one(dict(set="dev150", index=index, controller="known", conditions=["none"], options=dict(start=start, force=force, more=more)))["runs"]
    mine, his = [z for z in raw.MADE if z.steps][-1], [g for g in made if g.robot is not None][-1]
    return dict(start=start, force=force, more=more, end_s=r["metrics"].get("end_s"), hits=r["metrics"].get("hits"), **{k: r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause", "events")},
                mine=[(z["pair"], round(z["start"], 5), round(z["end"], 5), z["steps"], round(z["peak"], 2)) for z in mine.seen], his=[(z["part"], z["thing"], z["start"], z["end"], z["peak_N"]) for z in his.all()])


def search(p):
    first = once(p["index"], p["start"])
    tried = [first]
    if not any(set(z[0]) == {"blpad", "brpad"} for z in first["mine"]):
        return dict(tried=tried)
    at = next(z[1] for z in first["mine"] if set(z[0]) == {"blpad", "brpad"})
    for lag in p.get("lags", (.003, .006, .009, .012, .015, .018)):
        tried.append(once(p["index"], round(.005 * round((first["start"] + first["end_s"] - lag - at) / .005), 3)))
    return dict(tried=tried)


def forces(p):
    """Softer and softer: is there a pinch above 10 N by the sum over the pair that the record does not hold?"""
    tried = []
    for f in p["forces"]:
        first = once(p["index"], p["start"], f)
        tried.append(first)
        at = next((z[1] for z in first["mine"] if set(z[0]) == {"blpad", "brpad"}), None)
        if at:
            tried += [once(p["index"], round(.005 * round((first["start"] + first["end_s"] - lag - at) / .005), 3), f) for lag in p["lags"]]
    return dict(tried=tried)


def last(p):
    """The contact begins a few steps of 0.25 ms before the run ends, so its force is still rising."""
    tried = [once(p["index"], p["start"])]
    at, end = tried[0]["mine"][0][1], tried[0]["end_s"]
    more = p.get("more", 0.)
    for _ in range(p.get("times", 10)):
        k = int((end - .00025 * p["steps"] - at) / .005)            # whole ticks, and the rest by a wider opening
        rest = end - .00025 * p["steps"] - at - .005 * k
        r = once(p["index"], round(p["start"] + .005 * k, 3), 30., round(more + .029 * rest, 7))
        tried.append(r)
        z = next((z for z in r["mine"] if set(z[0]) == {"blpad", "brpad"}), None)
        if z is None:
            more -= .0000075
        elif z[4] > 10. and not r["hits"]:
            break
        else:
            more += .0000075 * (1 if z[4] > 10. else -1)
    return dict(tried=tried)


def fine(p):
    """The given openings one after the other, until a pinch above 10 N is in no list of the record."""
    tried = []
    for more in p["more"]:
        tried.append(once(p["index"], p["start"], 30., more))
        if any(z[4] > 10. for z in tried[-1]["mine"]) and not tried[-1]["hits"]:
            break
    return dict(tried=tried)


if __name__ == "__main__":
    for x in rows(sys.argv[1]).values():
        print(x["params"], x["error"][-800:] if x["status"] != "done" else "")
        for r in x["record"]["tried"] if x["status"] == "done" else ():
            print(f"  force {r.get('force')} wider {1e3 * r.get('more', 0.):.4f} mm start {r['start']} end {r['end_s']} touch {r['delivered_with_touch']} delivered {r['delivered']} strict {r['strict']} {r['cause']} {r['events']} | mine {r['mine']} | his rows {r['his']} | hits in the record {len(r['hits'] or ())}")
