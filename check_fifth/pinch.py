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
    def __init__(self, prog, spec, kin, start):
        super().__init__(prog, spec, kin)
        self.start = start

    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        if c.t >= 1.:                               # nearly shut by position all the time, and pressed only from ``start`` on
            c.jaw = dict(c.jaw, b=api.Grip(.004, self.prog.effort if c.t >= self.start - 1e-6 else None))
        return c


def make(prog, spec, kin, **options):
    return Pinch(prog, spec, kin, **options)
'''


def once(index, start):
    from rig import g7
    from score import grazes, run, tricks
    made = []

    class Kept(grazes.Grazes):
        def __init__(self):
            super().__init__()
            made.append(self)
    raw.MADE.clear()
    with patch.dict(g7.STEPPERS, c=raw.Both), patch.object(run, "Grazes", Kept), tricks.package(CONTROL):
        r, = run.one(dict(set="dev150", index=index, controller="known", conditions=["none"], options=dict(start=start)))["runs"]
    mine, his = [z for z in raw.MADE if z.steps][-1], [g for g in made if g.robot is not None][-1]
    return dict(start=start, end_s=r["metrics"].get("end_s"), hits=r["metrics"].get("hits"), **{k: r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause", "events")},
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


if __name__ == "__main__":
    for x in rows(sys.argv[1]).values():
        print(x["params"], x["error"][-800:] if x["status"] != "done" else "")
        for r in x["record"]["tried"] if x["status"] == "done" else ():
            print(f"  start {r['start']} end {r['end_s']} touch {r['delivered_with_touch']} delivered {r['delivered']} strict {r['strict']} {r['cause']} {r['events']} | mine {r['mine']} | his rows {r['his']} | hits in the record {len(r['hits'] or ())}")
