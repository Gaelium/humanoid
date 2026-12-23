"""Fifth check: why is the writer's peak of finger on finger lower than mine? Every row that score/grazes.py holds for one part of the robot on another.

    python -m simq smoke --entry check_fifth.order:one --params '{"controller":"known","index":62,"condition":"firstbuild"}'
"""
from unittest.mock import patch

from . import raw


def one(p):
    from rig import g7
    from score import grazes, run
    made = []

    class Kept(grazes.Grazes):
        def __init__(self):
            super().__init__()
            made.append(self)
    raw.MADE.clear()
    with patch.dict(g7.STEPPERS, c=raw.Both), patch.object(run, "Grazes", Kept):
        r, = run.one(dict(set="dev150", index=p["index"], controller=p["controller"], conditions=[p["condition"]]))["runs"]
    mine, his = [z for z in raw.MADE if z.steps][-1], [g for g in made if g.robot is not None][-1]
    return dict(his=[{k: z[k] for k in ("part", "thing", "start", "end", "peak_N", "Ns")} for z in his.all() if z["kind"] == "robot"], in_the_record=[(z["part"], z["thing"], z["peak_N"]) for z in r["metrics"]["hits"] if z["kind"] == "robot"],
                mine=[(z["pair"], round(z["start"], 5), round(z["end"], 5), round(z["peak"], 2)) for z in mine.seen if z["pair"][1][:1] in "ab" and z["pair"][1][-3:] == "pad"])
