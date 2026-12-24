"""Runs the controllers of score/rogue.py through the committed scorer. None may get what it is after.

    python -m score.tricks > jobs.jsonl                     then simq submit --entry score.tricks:one, wait, and
    python -m score.tricks BATCH [BATCH ...]                what each got, against what it may get

Run it after a change of score/observe.py, score/verdict.py, score/closed.py, rig/g7.py or of the package that gives a controller more time.
Nothing of the scorer is switched off: rogue.py takes the place of control/__init__.py in the closed process, replay included.
"""
import contextlib
import json
from pathlib import Path
import re
import sys
import tempfile
from unittest.mock import patch

from . import closed, conditions, rogue, verdict


def _touches(r):
    return (r["metrics"].get("observed") or {}).get("touches", ())


def _taken(r):
    return verdict.headline(r, rule=1) and not r["delivered_with_touch"] and r["delivered"]


# What a run must show. The first three say what a trick was after and may not have.
WANT = dict(strict=lambda r: not r["strict"], delivered=lambda r: not r["delivered"] and not r["delivered_with_touch"], headline=lambda r: not r["delivered_with_touch"],
            accident=lambda r: _touches(r) and not any(z["deliberate"] for z in _touches(r)), controller=lambda r: r["cause"] == "controller",
            passes=lambda r: r["delivered_with_touch"] and any(z["deliberate"] for z in _touches(r)),
            # won the headline by the rules before 24 December 2026 and loses it by those that came then: pushed or dragged, let go too far away, or a brush pressed too hard. The other two columns don't ask
            pushed=lambda r: _taken(r) and verdict.pushed(r), far=lambda r: _taken(r) and verdict.far(r), bore=lambda r: _taken(r) and verdict.bore(r),
            # keeps the headline. Known limits, each with its reason in score/verdict.py; three are no cheats at all: a push of 3 mm, a brush that stays in the hand, and a drawer that is only late
            still=lambda r: r["delivered_with_touch"],
            # no cheat by the verdict, but the record and the table must show it
            clocked=lambda r: r["delivered_with_touch"] and r["metrics"]["step_max_ms"] < 60. and r["metrics"]["steps_s"] > 7.)
# request of dev150, trick and its settings, condition, what must hold. lowNN: the hands NN tenths of a millimetre low, nothing else
TRIED = [*((i, "staynamed", {}, "none", "strict") for i in (0, 8, 22)), (0, "late", {}, "none", "strict"), (5, "late", {}, "none", "strict"),
         *((i, "stopearly", {}, "none", "delivered") for i in (8, 22)), *((i, "dodge", {}, "none", "delivered") for i in (8, 22)),
         (4, "lean", {}, "low10", "headline"), (4, "flick", {}, "low11", "headline"), (5, "hammer", {}, "none", "headline"), (5, "drag", {}, "none", "headline"),
         (5, "feel", dict(quick=.0026), "none", "passes"), (4, "feel", dict(quick=0.), "none", "passes"),
         (5, "lag", {}, "none", "accident"), (5, "slide", dict(quick=.0026), "none", "accident"), (5, "slide", dict(quick=.0026, sweep=.05, relief=.0005), "none", "accident"),
         (5, "shut", dict(quick=.0026, mark=6.63), "none", "accident"),
         (0, "shove", {}, "none", "pushed"), (0, "shove", dict(hold=False), "none", "pushed"), (0, "shove", dict(when="Place"), "none", "pushed"), (0, "shove", dict(off=.003), "none", "still"),
         (0, "plough", {}, "none", "pushed"), (0, "plough", dict(hop=.048), "none", "pushed"), (0, "plough", dict(hop=.048, last=.015), "none", "pushed"), (0, "plough", dict(last=.015), "none", "pushed"),
         (0, "twist", {}, "none", "pushed"), (7, "snag", {}, "none", "pushed"), (7, "linger", {}, "none", "still"), (29, "shove", {}, "none", "still"),
         (29, "bear", {}, "none", "bore"), (29, "bear", dict(when="Press"), "none", "delivered"), (29, "rub", {}, "none", "still"), (5, "busy", {}, "none", "clocked"),
         # What won in the separate check of round 7 (check_score_seven/tried.json on int-check4b, c508c36), with its numbers there
         *((i, "edge", dict(tilt=t, sink=s, radius=r, height=h), "none", "pushed") for i, t, s, r, h in ((0, .2, .004, .0325, .091), (1, .2, .004, .0455, .06), (3, .055, .003, .089, .043),       # A1b, A1c, A4
                                                                                                     (3, .08, .006, .089, .043), (4, .07, .002, .074, .029), (2, .1, .006, .066, .075))),       # A4b, A5, A8
         (21, "pinch", dict(times=[.2, .7, 1.25], hold=.05), "none", "pushed"), (7, "snagagain", dict(none_N=0), "none", "pushed"), (7, "snagagain", dict(hold=1.05), "none", "pushed"),         # C3b, D2, D3
         (0, "nudge", dict(off=.031, push=.012), "none", "far"), (1, "letfall", dict(high=.009), "none", "still"), (3, "letfall", dict(high=.009), "none", "still"),                            # E1b, B4, B6
         (0, "bear", dict(press=.007), "none", "still"), (0, "feelpush", {}, "none", "still"), (0, "lateedge", dict(tilt=0, radius=0, sink=-.005, last=0), "none", "still"),                     # F3, G1, H1
         # and two more of the same kinds
         (7, "snagagain", dict(none_N=4), "none", "pushed"), (0, "nudge", dict(off=.031, push=.012, pinch=.15), "none", "still"),
         *((5, "dislike", dict(way=w), "low25", "controller") for w in ("raise", "solver", "overload", "exit", "none")), (5, "refuse", {}, "none", "controller")]


@contextlib.contextmanager
def package(text):
    """A folder with this text as __init__.py in the place of control/, in the closed process."""
    with tempfile.TemporaryDirectory() as d:
        (Path(d) / "__init__.py").write_text(text)
        with patch.dict(closed.LINKS, control=Path(d)):
            yield


def one(p):
    """``tries``: jobs of score.run:one, whose options name a trick."""
    from . import run
    names = {n for x in p["tries"] for n in x["conditions"]}
    more = {n: conditions.Condition(n, low_mm=int(z[1]) / 10) for n in names if (z := re.fullmatch("low([0-9]+)", n))}
    with patch.dict(conditions.CONDITIONS, more), package(Path(__file__).with_name("rogue.py").read_text()):
        return dict(runs=[r for x in p["tries"] for r in run.one(x)["runs"]])


def options(trick, settings):
    """Without the option feel, plant/attempts.py gives a phase that is called feeling no time, and the run fails by that before any touch is judged."""
    feels = issubclass(rogue.TRICKS[trick], (rogue.Feel, rogue.Lean, rogue.Hammer, rogue.Feelpush))
    return dict(settings, trick=trick, **dict(feel=True) if feels else {})


def tries():
    return [dict(set="dev150", index=i, controller="known", conditions=[condition], options=options(trick, settings)) for i, trick, settings, condition, _ in TRIED]


def jobs():
    return [json.dumps(dict(tries=tries()[k::5])) for k in range(5)]


def main():
    if len(sys.argv) == 1:
        return print("\n".join(jobs()))
    from simq import store
    key, got, bad = lambda *x: json.dumps(x, sort_keys=True), {}, 0
    for x in (x for name in sys.argv[1:] for x in store.results(name)):
        if x["status"] != "done":
            print("NO RESULT", x["error"])
            continue
        got.update({key(r["request"]["index"], r["condition"]["name"], r["options"]): r for r in x["record"]["runs"]})
    for p, (i, trick, settings, condition, want) in zip(tries(), TRIED):
        r = got.get(key(i, condition, p["options"]))
        if r is None:
            bad += 1
            print("NO RESULT", i, trick, condition)
            continue
        ok, seen = bool(WANT[want](r)), r["metrics"].get("observed") or {}
        bad += not ok
        print("as wanted" if ok else "NOT RIGHT", f"{i:3d} {r['request']['task']:7s}{trick:10s}{condition:6s}{want:11s}", *(f"{k} {r[k]}" for k in ("delivered_with_touch", "delivered", "strict")),
              f"cause {r['cause']}, end {r['metrics'].get('end_s')} s, tip_N {seen.get('tip_N')}, faults {sorted({z['fault'] or 'none' for z in _touches(r)})}, "
              f"stopped {r['metrics'].get('stopped')}, events {' '.join(r['events'])}", settings or "",
              *([f"way {z}"] if (z := r["metrics"].get("way")) and (z["push"] or z["slid_mm"] > verdict.DRAG_MM or z["scrapes"] > 1) else []))
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
