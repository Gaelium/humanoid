"""Plan-only reach screen of a body on public G7 requests. Nothing here runs dynamics or measures success.

    python -m simq submit --batch p6-screen-a --track pkg6 --entry bodies.screen:one --jobs jobs.jsonl
    python -m bodies.screen jobs --blocks 0 --per-job 30 > jobs.jsonl        one line per body and slice
    python -m simq results p6-screen-a | python -m bodies.screen table       planned / asked per body and task
      table --hand-kg 0.29     the same with a hand of another weight and the same centre of mass
    ... | python -m bodies.screen save --hand-kg 0.325       both tables and every row into data/screen.json and screen.csv

One job plans a slice of requests on one body and returns one row per request: planned, or a refusal with a reason.
``both`` compares the compiled planner with the plain one instead; ``python -m rig.planning report BATCH`` reads it.
"""
import argparse
import csv
import json
import sys
import time
from collections import Counter, defaultdict

import bodies
from rig.record import REFUSALS, clean

from .model import DATA

TASKS = ("cup", "mug", "bowl", "plate", "spoon", "block", "scrubber", "drawer", "cupboard", "shelf", "handoff", "bin",
         "sink", "rack", "palmbrush")


def order(blocks):
    """Requests of the public G7 set, dealt so that every run of 15 holds each task once."""
    from fable import g7
    piles = defaultdict(list)
    for case in g7.requests(blocks=blocks):
        piles[case["task"]].append(case)
    for pile in piles.values():                 # turn the four cells over, so a short slice still mixes rooms
        cells = defaultdict(list)
        for case in pile:
            cells[case["cell"]].append(case)
        pile[:] = [c for group in zip(*cells.values()) for c in group]
    return [case for group in zip(*(piles[t] for t in TASKS)) for case in group]


def one(p):
    """simq entry. p: body, hand, blocks, start, count, and change: other values for guessed fields of the descriptor."""
    from robot import home_domain as domain
    from . import model, planner
    rows = []
    cases = order(p["blocks"])[p["start"]:p["start"] + p["count"]]
    extra = bodies.settings(p["body"], p.get("hand", "broad"))
    with model.changed(p["body"], p.get("change", {})), bodies.using(p["body"], p.get("hand", "broad")):
        for case in cases:
            case = dict(case, mode="M", **extra)
            t0 = time.perf_counter()
            prog, refusal, detail = planner.plan_case(case, domain.conditions(case))
            assert refusal is None or refusal in REFUSALS
            rows.append(dict(block=case["block"], index=case["index"], task=case["task"], cell=case["cell"],
                             planned=prog is not None, refusal=refusal, plan_s=round(time.perf_counter() - t0, 2),
                             motion_s=None if prog is None else prog.duration, detail=detail))
    return clean(dict(kind="reach-screen/1", body=p["body"], hand=p.get("hand", "broad"), change=p.get("change", {}), rows=rows,
                      planned=sum(r["planned"] for r in rows), asked=len(rows)))


def both(p):
    """simq entry: plain against compiled planner on one body, whole outcome and seconds, as rig.planning.both. p: body, requests."""
    from rig import planning
    own = planning.request
    planning.request = lambda r: dict(own(r), **bodies.settings(p["body"]))
    try:
        with bodies.using(p["body"]):
            return dict(planning.both(p), body=p["body"])
    finally:
        planning.request = own


def seen(p):
    """simq entry: how often the fixed estimate of package 2's camera controller finds the article in one frame from this body's
    camera. p: body, count, set, and mount: another post of outboard155. Its rules were fitted to frames from the right post."""
    from score import controllers, sets
    rows = []
    with bodies.using(p["body"]):
        from cxsense import optics, rim
        from fable import sight
        from robot.depth_pose import Unseen
        for index in range(p["count"]):
            r = sets.request(p.get("set", "dev150"), index)
            case = dict(controllers.brief(r, bodies.settings(p["body"])), camera_mount=p.get("mount", controllers.MOUNT))
            calibration, image = controllers.picture(case, r["room"], index)
            why = None
            try:
                if case["task"] == "mug":
                    frame, note = optics.Frame(calibration, image), {}
                    rim.direct(frame, rim.body(frame, note), note)
                else:
                    sight.estimate(case["task"], calibration, image, sides=True)
            except Unseen as unseen:
                why = str(unseen)
            rows.append(dict(index=index, task=r["task"], familiar=r["familiar"], unseen=why))
    return clean(dict(kind="seen/1", body=p["body"], rows=rows, asked=len(rows), seen=sum(r["unseen"] is None for r in rows),
                      familiar=[sum(r["unseen"] is None for r in rows if r["familiar"]), sum(r["familiar"] for r in rows)]))


def answers(lines):
    """{(body/hand/changed guesses, block, index): row}. A failed job has no record and adds nothing."""
    seen = {}
    for line in lines:
        row = json.loads(line)
        answer = row.get("record", row) or {}
        if answer.get("kind") != "reach-screen/1":
            continue
        for r in answer["rows"]:
            name = "/".join([answer["body"], answer["hand"], *(f"{k}={v}" for k, v in sorted(answer.get("change", {}).items()))])
            seen[name, r["block"], r["index"]] = r
    return seen


def table(lines, hand_kg=None):
    """Per body and task: planned / asked, refusal counts, and the tasks with no plan at all."""
    out = {}
    for (name, _, _), r in answers(lines).items():
        b = out.setdefault(name, dict(planned=0, asked=0, kinematic=0, familiar=[0, 0], new_room=[0, 0],
                                      tasks={}, refusals=Counter(), hand_max_kg=[]))
        t = b["tasks"].setdefault(r["task"], dict(planned=0, kinematic=0, asked=0, refusals=Counter()))
        kinematic = r["planned"] or r["refusal"] == "payload_over_limit"
        if kinematic and hand_kg is not None:
            holds = r["detail"]["load"]["hand_max_kg"] >= hand_kg
            r = dict(r, planned=holds, refusal=None if holds else "payload_over_limit")
        group = b["familiar" if r["cell"] in ("same", "item") else "new_room"]
        group[0] += r["planned"]
        group[1] += 1
        for x in (b, t):
            x["planned"] += r["planned"]
            x["kinematic"] += kinematic
            x["asked"] += 1
            if r["refusal"]:
                x["refusals"][r["refusal"]] += 1
        if kinematic:
            b["hand_max_kg"].append(r["detail"]["load"]["hand_max_kg"])
    for b in out.values():
        b["cannot"] = sorted(t for t, x in b["tasks"].items() if not x["planned"])
        b["cannot_even_without_weight"] = sorted(t for t, x in b["tasks"].items() if not x["kinematic"])
        b["hand_max_kg"] = min(b["hand_max_kg"], default=None)
    return clean(out)


def save(lines, hand_kg=None, where=DATA):
    """data/screen.json for bodies.table and data/screen.csv with one line per request."""
    batches = {}
    for row in map(json.loads, lines):
        b = batches.setdefault(row["batch"], dict(commit=row["commit"], jobs=0, done=0))
        b["jobs"] += 1
        b["done"] += row["status"] == "done"
    doc = dict(v=1, about="Plan-only reach screen on public G7 requests, known room. A plan is not a success. torque_ratio in screen.csv counts "
               "against the torque the model allows; limit_over_rated is that torque against the rating, 1.8 on xlerobot.", batches=batches,
               bodies=table(lines))
    if hand_kg is not None:
        doc["other_hand"] = dict(hand_kg=hand_kg, bodies=table(lines, hand_kg))
    (where / "screen.json").write_text(json.dumps(doc, indent=1) + "\n")
    with open(where / "screen.csv", "w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow("body block index task cell planned refusal torque_ratio limit_over_rated hand_max_kg motion_s plan_s".split())
        for (name, block, index), r in sorted(answers(lines).items()):
            load = r["detail"].get("load", {})
            out.writerow([name, block, index, r["task"], r["cell"], int(r["planned"]), r["refusal"] or "", load.get("ratio", ""),
                          load.get("limit_over_rated", ""), load.get("hand_max_kg", ""), r["motion_s"] or "", r["plan_s"]])
    return doc


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("jobs", "table", "save"))
    ap.add_argument("--blocks", default="0")
    ap.add_argument("--bodies", default=",".join(bodies.ROBOTS))
    ap.add_argument("--hand", default="broad")
    ap.add_argument("--hand-kg", type=float)
    ap.add_argument("--requests", type=int, default=300)
    ap.add_argument("--per-job", type=int, default=30)
    a = ap.parse_args()
    if a.what == "table":
        print(json.dumps(table(sys.stdin, a.hand_kg), indent=1))
        return
    if a.what == "save":
        save(sys.stdin.readlines(), a.hand_kg)
        return
    for start in range(0, a.requests, a.per_job):
        for body in a.bodies.split(","):
            print(json.dumps(dict(body=body, hand=a.hand, blocks=[int(b) for b in a.blocks.split(",")], start=start,
                                  count=min(a.per_job, a.requests - start))))


if __name__ == "__main__":
    main()
