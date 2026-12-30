"""The five steps on public requests of fresh7 that a trial of round 7 has run already. No step of the five was found on them, so they say more about a fresh trial than the open sets do; and no request that
nobody has run is looked at, planned or run here. Everything simulated, camera.

    python -m study16.used plans               planning alone. Entry study16.arms:plans, --timeout 7200
    python -m study16.used keep FILE           writes study16/used.json from the plans, one JSON line per request as study16.arms:plans returns them: where the five act
    python -m study16.used runs|again          the five with LEVEL there. Entries score.run:one and study10.again:one (other hidden errors), --timeout 7200
    python -m study16.used lean|leanagain      the same without over, where near and over both act. Added on 30 December, after the lists above had been read
    python -m study16.used read BATCH AGAIN    against the stored runs of the base arm in the trial that ran the request first

WHICH, fixed on 29 December 2026 before any of them was planned with the five: every bowl and plate that the lists p3m-press, p3m-press2, p3m-beside or p3l-joint have run, and every request of p3l-joint that was
refused although its article was seen. Their base arms are candidate 7 on these tasks (study16/lists.py, same). They are no fresh trial: press and press2 were judged on 29 of them, and what those two did on
the bowls in level hands (fresh7 3, 17, 21, 33) was read before this list was written. So LEVEL is partly known there, far, near and over are not.
EXPECTED: the five act on 20 to 25 of about 34 dishes. Of these, runs won less lost: none 0, mid +2 to +5, firstbuild +3 to +6, high 0 to +2, above 10 N as many as before or up to 4 fewer. With other hidden errors a
little less.
"""
import json
from pathlib import Path
import sys

from plant import candidate7, trial7

from . import arms, lists

FILE = Path(__file__).resolve().parent / "used.json"
RAN = dict(press=("p3m-press", "p3m-press-again"), press2=("p3m-press2", "p3m-press2-again"), beside=("p3m-beside", "p3m-beside-again"), joint=("p3l-joint", None))
ARM = "five+level"


def base():
    """{"first" | "again": {(set, index, condition): row}} of the base arms, as they were run."""
    out = dict(first={}, again={})
    old = [json.loads(json.dumps([x["options"], x["planner"]])) for x in (arms.arm("c7"), candidate7.ARMS["r6"], trial7.arm(["dry", "carton", "deeper", "loft"]))]
    for step, batches in RAN.items():
        for kind, batch in zip(out, batches):
            for p, status, _, _, runs in candidate7.lines(batch) if batch else ():
                mine = [p["options"], p["planner"]] == (old[0] if step in ("press2", "joint") else old[1] if step == "press" else old[2])
                if status == "done" and mine:
                    out[kind].update({(p["set"], p["index"], c): r for c, r in runs.items()})
    return out


def asked():
    first = base()["first"]
    keys = sorted({k[:2] for k in first})
    joint = {tuple(k) for k in candidate7.noted()["joint"]["run"]}
    why = lambda k: first[(*k, "none")]["refusal"]
    return [("dish", k) for k in keys if first[(*k, "none")]["task"] in ("bowl", "plate") and not why(k)] + [("refused", k) for k in keys if k in joint and why(k) == "no_path"]


def planning():
    for kind in ("dish", "refused"):
        these = [k for x, k in asked() if x == kind]
        for n in range(0, len(these), arms.EACH):
            yield dict(kind=kind, requests=these[n:n + arms.EACH])


def keep(name):
    rows = sorted(map(json.loads, Path(name).read_text().splitlines()), key=lambda r: (r["set"], r["index"]))
    if {(r["set"], r["index"]) for r in rows} != {k for _, k in asked()}:
        raise ValueError(f"{name} has not the plans of the whole list")
    FILE.write_text("[\n" + ",\n".join(" " + json.dumps({k: r.get(k) for k in ("set", "index", "task", "familiar", "refusal", "holds", "path", "acts", "five")}) for r in rows) + "\n]\n")
    print(len(rows), {k: [r["index"] for r in rows if k in r["acts"]] for k in arms.FIVE}, "level:", [r["index"] for r in rows if str(r.get("holds")).startswith("level")])


def acts():
    return {(r["set"], r["index"]): r["acts"] for r in json.loads(FILE.read_text()) if r["acts"] or str(r.get("holds")).startswith("level")}


def jobs(kind):
    have = {k[:2] for k in base()[kind]}
    for k in acts():
        if k in have:
            yield dict(lists.job(ARM, k), **(dict(draw=trial7.PLAN["again"]["draw"]) if kind == "again" else {}))


def lean(kind):
    for x in jobs(kind):
        if {"near", "over"} <= set(acts()[x["set"], x["index"]]):
            yield dict(x, **arms.arm("lean+level"))


def read(*batches):
    for kind, batch in zip(("first", "again"), batches):
        got = {k: r for x in lists.runs(batch).values() for k, r in x.items()}
        a = base()[kind]
        print(f"\n=== {kind} errors")
        lists.show(ARM, a, got)
        for step in arms.FIVE:
            some = {k: r for k, r in got.items() if step in acts()[k[:2]]}
            if some:
                lists.show(f"where {step} acts, all five on", a, some)


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    if what in ("lean", "leanagain"):
        for x in lean(dict(lean="first", leanagain="again")[what]):
            print(json.dumps(x))
    elif what in ("plans", "runs", "again"):
        for x in planning() if what == "plans" else jobs(dict(runs="first").get(what, what)):
            print(json.dumps(x))
    elif what in ("keep", "read"):
        dict(keep=keep, read=read)[what](*given)
    else:
        print(__doc__)
