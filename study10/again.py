"""The same request, room and picture with other hidden errors. A study, never a score: the record says so and score.table leaves it out.

    entry study10.again:one, parameters as score.run:one and "draw": 1, 2, ...: another direction of the 10 mm and other joint zeros. Only the stream "errors" of
                             score.conditions.hidden is drawn anew. The planner sees the same picture, so the program stays the same bit for bit
    entry study10.again:less, parameters as study10.trace:one: a condition may be called "mid~play" or "mid~play~zero", which is mid without that error. For finding out which error it is
"""
from dataclasses import replace

from score import conditions, run

NOTHING = dict(play=dict(play_mrad=0.), zero=dict(zero_mrad=0.), mu=dict(mu_scale=1.), pos=dict(pos_mm=0.), low=dict(low_mm=0.))


def less(p):
    from . import trace
    for name in p["conditions"]:
        base, *gone = name.split("~")
        if gone:
            conditions.CONDITIONS[name] = replace(conditions.CONDITIONS[base], name=name, **{k: v for g in gone for k, v in NOTHING[g].items()})
    return trace.one(dict(p, study=True))


def one(p):
    p, usual = dict(p, study=True), conditions.hidden
    draw = p.pop("draw")

    def hidden(salt, request, stream):
        return usual(f"{salt}|draw {draw}" if stream == "errors" else salt, request, stream)
    conditions.hidden = hidden
    try:
        out = run.one(p)
    finally:
        conditions.hidden = usual
    for r in out["runs"]:
        r["metrics"]["draw"] = draw
    return out
