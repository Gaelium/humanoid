"""The job lists of study 12, chosen by a rule that asks for no result, and how they are read. Everything simulated, camera, body outboard155, open development sets.

    python -m study12.lists after > FILE            the steps together, on COUNT requests of each task that they can change, all four sets, four conditions
    python -m study12.lists cell before|after > FILE     the first of these requests with the honest load cell, without and with the steps
    python -m study12.lists read BATCH [...]        against the stored runs of round 6 (or, for the honest cell, against its own list "before")

A press comes and goes with every small change of a run: whoever tries a step only on requests that pressed sees fewer presses whatever the step does. So the requests are drawn by a hash of their number.
"""
import hashlib
import json
import sys

from plant import candidate, candidate6

SETS = "dev150", "once01", "once02", "once03"
COUNT = dict(bowl=16, plate=16, bin=16, mug=8)
LEVEL = ("once01", 47), ("once01", 137), ("once03", 2), ("once03", 137)      # the bowls in level hands that the draw left out: with these all 9 of the 600 requests are there
CELL = dict(bowl=3, plate=3, bin=2)
STEPS = dict(stand=8., fade=.6, level=.016, each=.005, pinch=.015)
PACE = {"bin": dict(Land=.6), "bowl": dict(Grip=.7, Place=.8, Land=.6), "bowl level": dict(Lower=1., Land=.6), "plate": dict(Grip=.7, Place=.8, Land=.6), "mug": dict(Enter=2.)}
STORED = "p3j-r6", "once02-r6", "once03-r6"


def drawn(count):
    from robot.home_layout import FULL
    for task, n in count.items():
        pool = [(name, i) for name in SETS for i in range(150) if FULL[i % 15] == task]
        yield from sorted(pool, key=lambda x: hashlib.sha256(f"study12|{x[0]}|{x[1]}".encode()).hexdigest())[:n]


def job(name, index, steps, **more):
    p = dict(set=name, index=index, controller="camera", conditions=candidate.CONDITIONS, contacts="all", options=candidate.OPTIONS, planner=candidate6.PLANNER["camera"])
    if steps:
        p.update(options=dict(candidate.OPTIONS, gentle=dict(STEPS)), planner=dict(p["planner"], pace=PACE))
    return dict(p, watch=["Enter", "Grip", "Lift", "Lower", "Tare", "Place", "Land", "Release", "Clear", "Withdraw"], short=True, **more)


def runs(names):
    """{(set, index, condition): run} of the camera's jobs with the planner of round 6. Line by line: the files are large."""
    from simq import store
    out = {}
    for name in names:
        with open(store.HOME / "results" / f"{name}.jsonl") as f:
            for x in map(json.loads, f):
                p = x["params"]
                if p["controller"] != "camera" or not (p.get("planner") or {}).get("force"):
                    continue
                for r in (x.get("record") or {}).get("runs", ()):
                    m = r["metrics"]
                    out[p["set"], p["index"], r["condition"]["name"]] = dict({k: r.get(k) for k in ("delivered_with_touch", "cause", "request")}, trace=r.get("trace"),
                                                                              metrics={k: m.get(k) for k in ("press", "end_s")}, final=(r.get("hashes") or {}).get("final"))
    return out


def read(batch, before=STORED):
    a, b = runs(before), runs([batch])
    peak = lambda r: (r["metrics"].get("press") or {}).get("peak_N") or 0.
    net = lambda r: max((x[1] for x in ((r.get("trace") or {}).get("most") or {}).values()), default=0.)
    for c in candidate.CONDITIONS:
        for task in (*COUNT, None):
            keys = [k for k in b if k[2] == c and k in a and task in (None, b[k]["request"]["task"])]
            if not keys:
                continue
            won, lost = ([k[:2] for k in keys if x[k]["delivered_with_touch"] and not y[k]["delivered_with_touch"]] for x, y in ((b, a), (a, b)))
            hard = [[k[:2] for k in keys if x[k]["delivered_with_touch"] and peak(x[k]) > 10.] for x in (a, b)]
            both = [k for k in keys if a[k]["delivered_with_touch"] and b[k]["delivered_with_touch"]]
            late = sum(b[k]["metrics"]["end_s"] - a[k]["metrics"]["end_s"] for k in both) / max(1, len(both))
            print(f"{c:16s}{task or 'all':6s} of {len(keys)}: with touch {sum(a[k]['delivered_with_touch'] for k in keys)} -> {sum(b[k]['delivered_with_touch'] for k in keys)}, of these above 10 N "
                  f"{len(hard[0])} -> {len(hard[1])} (net force of the support above 10 N after: {sum(b[k]['delivered_with_touch'] and net(b[k]) > 10. for k in keys)}), {late:+.1f} s; won {won or '-'}, lost {lost or '-'}")
            if task is None:
                for k in keys:
                    if b[k]["delivered_with_touch"] and peak(b[k]) > 10. or (k[:2] in won + lost):
                        p = b[k]["metrics"].get("press") or {}
                        print("      ", *k[:2], b[k]["request"]["task"], b[k]["cause"], "press", peak(a[k]), "->", p.get("peak_N"), p.get("phase"), p.get("over_ms"), "ms, net", net(b[k]))


if __name__ == "__main__":
    what, *given = sys.argv[1:]
    if what == "read":
        read(given[0], tuple(given[1:]) or STORED)
    else:
        todo = [job(*x, True) for x in (*drawn(COUNT), *LEVEL)] if what == "after" else [job(*x, given[0] == "after", wrist=dict(cell="honest")) for x in drawn(CELL)]
        for x in todo:
            print(json.dumps(x))
