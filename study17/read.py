"""Reads the lists of study 17 beside the stored runs of the same requests, simulated, camera, delivered with touch.

    python -m study17.read p3o-s17-lost23 ...        every list by itself, what is there so far
"""
import json
import sys

import numpy as np

from plant import candidate7
from score import verdict
from simq import store

TRIALS = "p3m-press", "p3m-press2", "p3l-joint", "p3l-r7"


def before():
    """{side: {(set, index, condition): row}}: r6 and r7 as they were run, also where a trial ran them beside something else."""
    text = lambda x: json.dumps(x, sort_keys=True)
    out = dict(r6=candidate7.stored(), r7={})
    for batch in TRIALS:
        for p, status, _, _, runs in candidate7.lines(batch):
            for side, arm in candidate7.ARMS.items():
                if status == "done" and not p.get("body") and text(p["options"]) == text(arm["options"]) and text(p["planner"]) == text(arm["planner"]):
                    for c, r in runs.items():
                        out[side].setdefault((p["set"], p["index"], c), r)
    return out


def sights(batch):
    """[(request, condition, place, hand, used, found - true and true in mm, longest step in ms)] of every look."""
    out = []
    with open(store.HOME / "results" / f"{batch}.jsonl") as f:
        for text in f:
            x = json.loads(text)
            for r in x["record"]["runs"] if x["status"] == "done" else ():
                looks, true, t = ((r["metrics"].get("controller") or {}).get("sight") or {}).get("looks") or [], r.get("sight") or r["metrics"].get("sight") or [], -1
                was = None
                for k in looks:
                    if k["at"] != was:
                        t, was = t + 1, k["at"]
                    if t < len(true):
                        out.append((f"{x['params']['set']} {x['params']['index']}", r["condition"]["name"], k["at"], k["hand"], k["used"], np.subtract(k["off_mm"], true[t]["true_mm"][k["hand"]]), np.array(true[t]["true_mm"][k["hand"]])))
    return out


if __name__ == "__main__":
    was = before()
    for batch in sys.argv[1:]:
        new = {(p["set"], p["index"], c): r for p, status, _, _, runs in candidate7.lines(batch) for c, r in runs.items() if status == "done"}
        odd = [(p["set"], p["index"], status) for p, status, *_ in candidate7.lines(batch) if status != "done"]
        print(f"\n######## {batch}: {len({k[:2] for k in new})} requests; without a result {odd}")
        for side, a in was.items():
            there = {k: r for k, r in new.items() if k in a}
            if there:
                print(f"\n--- first number: {side}")
                candidate7.compare(a, there, candidate7.CONDITIONS)
                candidate7.rest(a, there)
        hard = [f"{r['task']} {k[0]} {k[1]} {k[2]} {r['press']:.0f} N" for k, r in sorted(new.items()) if candidate7.hard(r)]
        print(f"delivered above {verdict.PRESS_N:g} N: {len(hard)} of {sum(r['ok'] for r in new.values())} delivered runs. " + "; ".join(hard))
        if looks := sights(batch):
            for c in candidate7.CONDITIONS:
                for at in ("Reach", "Enter"):
                    e = np.abs([x[5] for x in looks if x[1] == c and x[2] == at and x[4]])
                    if len(e):
                        t = np.abs([x[6] for x in looks if x[1] == c and x[2] == at and x[4]])
                        print(f"sight {c} {at}: {len(e)} of {sum(x[1] == c and x[2] == at for x in looks)} looks used; true error median {np.median(t, 0).round(1)}, left after it median {np.median(e, 0).round(1)}, nine in ten below {np.percentile(e, 90, 0).round(1)} mm (forward, sideways, height)")
