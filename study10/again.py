"""The same request, room and picture with other hidden errors: another direction of the 10 mm and other joint zeros. A study, never a score: the record says so and score.table leaves it out.

    entry study10.again:one, parameters as score.run:one and "draw": 1, 2, ...

Only the stream "errors" of score.conditions.hidden is drawn anew. The planner sees the same picture, so the program stays the same bit for bit.
"""
from score import conditions, run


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
