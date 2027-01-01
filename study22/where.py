"""Where does a better hand decide a delivery? The two halves of study 22 (study22/lists.py) read together with the stored gate of candidate 8. Simulated, camera controller, used requests. This is scoring: it reads what was true.

    python -m study22.where bar s22-check                  the bar of study22/lists.py, and its second reading without bowls and plates
    python -m study22.where looks s22-find s22-check       won and lost runs by what the looks of candidate 8 were like in the same run, and hands more than 4 mm off sideways
    python -m study22.where hands s22-find s22-check       the worst hand at the grip in won, lost and other runs, without bowls and plates. For candidate 8 AN ESTIMATE: what was left at its last look and how far
                                                          the play carried that hand from there to the grip in the run of the third form
    python -m study22.where press s22-find s22-check       delivered runs that press above 10 N: pushed by the hands (they push above 10 N as well at the peak), or a tap of the article with the hands pushing less
    python -m study22.where gate s22-find s22-check        what the 600 requests of the gate would come to. AN ESTIMATE and no count: every request of loses was run, of those that candidate 8 delivers in all six conditions 45 of 490

Candidate 8 is measured at its last look (what was true there and the correction that it then had), the third form as its jaws begin to close: the true offset at the grip was not stored for the gate. So the two counts of hands are not quite alike.
"""
from collections import Counter, defaultdict
import contextlib
import io
import json
import sys

import numpy as np

from simq import store

from . import lists, loop

DISH = "bowl", "plate"
CAMERA = dict(none=["none"], moved=["mid", "firstbuild", "firstbuild-high"], turned=["mid-turned", "firstbuild-turned"])
WRONG = 4.              # mm


def every(*batches):
    with contextlib.redirect_stdout(io.StringIO()):
        return [x for x in loop.read(*batches) if x["first"]]


def above(rows):
    return sum(bool(x["ok"]) and (x["press"] or 0) > loop.PRESS for x in rows)


def bar(*batches):
    runs = every(*batches)
    for title, some in ("all requests", runs), ("without bowls and plates", [x for x in runs if x["task"] not in DISH]), ("bowls and plates", [x for x in runs if x["task"] in DISH]):
        print(f"{title}: {len({(x['set'], x['index']) for x in some})} requests")
        met, erring = [], []
        for cam, cs in CAMERA.items():
            z = [x for x in some if x["condition"] in cs]
            was, now = sum(x["first"]["ok"] for x in z), sum(x["ok"] for x in z)
            won, lost = (sum(x["ok"] == good and x["first"]["ok"] != good for x in z) for good in (True, False))
            print(f"  {cam:7} delivered {was:3} -> {now:3} of {len(z):3}, won {won:2}, lost {lost:2}, above {loop.PRESS:g} N {above([x['first'] for x in z]):2} -> {above(z):2}")
            if cam != "none":
                met.append(now >= was)
                erring.append((won, lost))
        won, lost = map(sum, zip(*erring))
        press = above([x["first"] for x in some]), above(some)
        print(f"  with errors won {won}, lost {lost}; no camera with fewer: {all(met)}; above {loop.PRESS:g} N {press[0]} -> {press[1]}. " + ("MET" if won > lost and all(met) and press[1] <= press[0] else "MISSED"))


def first(keys):
    """{(set, index, condition): (log of sight, true offsets at its looks)} of candidate 8, one job after the other"""
    out = {}
    for batch in lists.STORED:
        with open(store.HOME / "results" / f"{batch}.jsonl") as f:
            for x in map(json.loads, f):
                k = x["params"]["set"], x["params"]["index"]
                if x["status"] == "done" and k in keys:
                    for r in x["record"]["runs"]:
                        out[(*k, r["condition"]["name"])] = (r["metrics"].get("controller") or {}).get("sight"), r["metrics"].get("sight") or []
    return out


def kind(log, true):
    """What the looks of candidate 8 were like. A run that the controller stopped itself has no log"""
    if not log:
        return "stopped itself, no log"
    worst, refused = 0., False
    for at, t in zip(("Reach", "Enter"), true):
        for z in log["looks"]:
            if z["at"] == at and z.get("used"):
                worst = max(worst, float(np.linalg.norm(np.array(t["true_mm"][z["hand"]]) - z["off_mm"])))
            elif z["at"] == at:
                refused = True
    return f"a look more than {WRONG:g} mm wrong" if worst > WRONG else "a look not believed" if refused else f"all looks within {WRONG:g} mm"


def looks(*batches):
    runs, table, hands = every(*batches), defaultdict(lambda: defaultdict(list)), defaultdict(Counter)
    old = first({(x["set"], x["index"]) for x in runs})
    for x in runs:
        cam = next(c for c, z in CAMERA.items() if x["condition"] in z)
        what, (log, true) = "bowls and plates" if x["task"] in DISH else "the others", old[x["set"], x["index"], x["condition"]]
        if cam != "none":
            table[what, cam, kind(log, true)][("both deliver" if x["ok"] else "lost") if x["first"]["ok"] else "won" if x["ok"] else "neither"].append(f"{x['task']} {x['set']} {x['index']} {x['condition']}")
        for k, v in x["off"].items():
            if log and true:
                was = np.array((log.get("trim_mm") or {}).get(k, [0., 0., 0.])) + true[-1]["true_mm"][k]
                hands[what, cam].update(n=1, was=int(np.hypot(*was[:2]) > WRONG), now=int(np.hypot(*v[:2]) > WRONG))
    for k, z in sorted(table.items()):
        print(", ".join(k) + ": " + ", ".join(f"{n} {len(z[n])}" for n in ("won", "lost", "both deliver", "neither")) + "".join(f"\n    {n}: {', '.join(z[n])}" for n in ("won", "lost") if z[n]))
    for k, z in sorted(hands.items()):
        print(f"{', '.join(k)}: hands more than {WRONG:g} mm off sideways {z['was']} -> {z['now']} of {z['n']}")


def hands(*batches):
    runs = {(x["set"], x["index"], x["condition"]): x for x in every(*batches) if x["task"] not in DISH and x["condition"] != "none"}
    old, table = first({k[:2] for k in runs}), defaultdict(list)
    from . import again
    for batch in batches:
        for job in again.rows(batch):
            for r in job["record"]["runs"]:
                k = job["params"]["set"], job["params"]["index"], r["condition"]["name"]
                if k not in runs:
                    continue
                x, (log8, true8), log, true = runs[k], old[k], (r["metrics"].get("controller") or {}).get("sight"), r["metrics"].get("sight")
                worst = []
                if log8 and true8 and log and true:
                    for h, grip in x["off"].items():
                        left, left8 = (np.array((z.get("trim_mm") or {}).get(h, [0., 0., 0.])) + t[-1]["true_mm"][h] for z, t in ((log, true), (log8, true8)))
                        worst.append((np.linalg.norm(left8 + grip - left), np.linalg.norm(grip)))
                what = ("both deliver" if x["ok"] else "lost") if x["first"]["ok"] else "won" if x["ok"] else "neither"
                table[what].append(np.max(worst, axis=0) if worst else None)
                if what in ("won", "lost") and worst:
                    print(f"{what:5} {x['task']:9} {k[0]:7} {k[1]:3} {k[2]:17} candidate 8 about {table[what][-1][0]:4.1f} mm, third form {table[what][-1][1]:4.1f} mm")
    for what, z in table.items():
        a = np.array([q for q in z if q is not None])
        print(f"{what}: {len(z)} runs, {len(a)} with hands of both; median about {np.median(a[:, 0]):.1f} and {np.median(a[:, 1]):.1f} mm, more than {WRONG:g} mm {(a[:, 0] > WRONG).sum()} and {(a[:, 1] > WRONG).sum()}")


def press(*batches):
    """What the scorer says of the highest press of each delivered run above PRESS, candidate 8 and the third form"""
    runs = every(*batches)
    keys, of = {(x["set"], x["index"]) for x in runs}, defaultdict(dict)
    for side, some in ("candidate 8", lists.STORED), ("third form", batches):
        for batch in some:
            with open(store.HOME / "results" / f"{batch}.jsonl") as f:
                for x in map(json.loads, f):
                    k = x["params"]["set"], x["params"]["index"]
                    if x["status"] == "done" and k in keys:
                        for r in x["record"]["runs"]:
                            p = r["metrics"].get("press") or {}
                            if r["delivered_with_touch"] and (p.get("peak_N") or 0.) > loop.PRESS:
                                of[side][(*k, r["condition"]["name"])] = r["request"]["task"], p["peak_N"], p["hands_N"] or 0., p["phase"]
        for cam, cs in CAMERA.items():
            z = [v for k, v in of[side].items() if k[2] in cs]
            print(f"{side:12} {cam:7} {len(z):2} above {loop.PRESS:g} N, {sum(v[2] > loop.PRESS for v in z):2} of them pushed by the hands")
    for side, other in ("third form", "candidate 8"), ("candidate 8", "third form"):
        print(f"only {side}: " + "; ".join(f"{v[0]} {k[0]} {k[1]} {k[2]} {v[1]:.0f} N, hands {v[2]:.0f}, {v[3]}" for k, v in of[side].items() if k not in of[other]))


def gate(*batches):
    runs, stored, groups = every(*batches), lists.gate(), lists.groups()
    all_six = Counter(v["none"]["task"] for v in stored.values() if all(v[c]["ok"] for c in lists.SIX))
    ran = Counter(groups["delivers"].values())
    for c in lists.SIX:
        here = [x for x in runs if x["condition"] == c]
        found = sum(x["ok"] - x["first"]["ok"] for x in here if x["why"].startswith("loses"))
        rest = sum((x["ok"] - x["first"]["ok"]) * all_six[x["task"]] / ran[x["task"]] for x in here if x["why"].startswith("delivers"))
        was = sum(bool(v[c]["ok"]) for v in stored.values())
        print(f"{c:18} candidate 8 {was} of {len(stored)}; {found:+d} on the requests that it loses, counted; {rest:+.1f} on those that it delivers, {sum(ran.values())} of {sum(all_six.values())} run, by article: about {was + found + rest:.0f}")


if __name__ == "__main__":
    what, *more = sys.argv[1:] or ["help"]
    dict(bar=bar, looks=looks, hands=hands, press=press, gate=gate).get(what, lambda *_: print(__doc__))(*more)
