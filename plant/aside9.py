"""Beside the one trial of the second form of sight (plant/trial9.py), WITHOUT A BAR: the same 40 requests with other hidden errors, and hands that are not what sight takes them for. Robot as drawn, simulated, camera.

    python -m plant.aside9 twelve                       the 12 requests of the list strange, by the rule below. Names only
    python -m plant.aside9 jobs errors|strange          80 and 48 jobs. Entry plant.trial9:one, --timeout 7200
    python -m plant.aside9 read errors BATCH [write]    every count beside the one with the first errors, and every run won and lost by name. write: plant/jobs/r9/aside.json
    python -m plant.aside9 read strange BATCH [write]

Written on 31 December 2026, after the draw and before any run of the trial or of these lists was read. Nothing here decides anything: the bars of plant/plan9.json are read on the trial alone.

errors    all 40 requests of the trial, candidate 8 and the new form, none and firstbuild, "draw": 1 (bodies/trial.py, redrawn): other hidden errors, tolerances and noise, and so another picture. A request may have no plan
          with it, or another one. It says how much of a count hangs on one draw of the errors. No turned camera was asked for here
strange   12 of the 40, both arms, firstbuild and firstbuild-turned, with the errors of the trial, twice, as in plant/strange8.py: gloss, the camera loses 70% of the points on the hands, every pixel by itself (a real glossy hand
          would rather lose patches or show wrong depths), and bulk, the model laid over the picture is 2 mm larger than the hand on every side. The robot itself is never changed. A hand larger than its model is not in this
          list. The count beside them is that of the same 12 in the trial
EXPECTED, written with the lists: with other errors the hands stand as much better as in the trial, and deliveries differ by 0 to 3 of 80 either way. gloss changes little for the new form. bulk costs it most: about 2 mm on every
hand that nothing in the fit shows, so more hands above 4 mm than in the trial, and candidate 8 is no better off with it.
THE RULE FOR THE 12: order sha256("round9|aside|SET|INDEX") over the 40; the first of each task in this order, until there are 12.
"""
from collections import Counter
import hashlib
import json
import sys

from . import trial8, trial9

ROBOT, ARMS = "drawn", ("r8", trial9.STEP)
DRAW, TWELVE = 1, 12
STRANGE = dict(gloss=.7, bulk=.002)
CONDITIONS = dict(errors=["none", "firstbuild"], strange=["firstbuild", "firstbuild-turned"])


def twelve():
    z = trial9.known(trial9.STEP)
    order, first = sorted(map(tuple, z["run"]), key=lambda k: hashlib.sha256(f"round9|aside|{k[0]}|{k[1]}".encode()).hexdigest()), {}
    for k in order:
        first.setdefault(z["task"][f"{k[0]} {k[1]}"], k)
    return [*first.values()][:TWELVE]


def job(k, arm, what, conditions, **more):
    """That of the trial, with what is different here. "variant" gives the files of a run a name of their own (study18/record.py), so that none of the trial is written over."""
    return trial9.plain(dict(set=k[0], index=k[1], controller="camera", conditions=conditions, contacts="all", entry=trial9.ENTRY[ROBOT], keep=dict(robot=ROBOT, arm=arm, stored=None, why=f"round9 aside {what}", variant=what),
                             **{**trial9.ARMS[arm], **trial9.ROBOTS[ROBOT], **more}))


def jobs(what):
    """{(variant, arm, request): job}"""
    if what == "errors":
        return {("errors", arm, tuple(k)): job(k, arm, "errors", CONDITIONS[what], draw=DRAW) for k in trial9.known(trial9.STEP)["run"] for arm in ARMS}
    if what != "strange":
        raise ValueError("errors or strange")
    out = {}
    for k in twelve():
        for arm in ARMS:
            options = trial9.ARMS[arm]["options"]
            out["gloss", arm, k] = job(k, arm, "gloss", CONDITIONS[what], gloss=STRANGE["gloss"])
            out["bulk", arm, k] = job(k, arm, "bulk", CONDITIONS[what], options=dict(options, sight=dict(options["sight"], bulk=STRANGE["bulk"])))
    return out


def rows(what, batch):
    """-> ({variant: {(robot, arm): {(set, index, condition): row}}}, commit, [jobs without a result]). Raises as the reader of the trial does. A job without a result is left out on both sides, and named."""
    want, got, commits, lost = {trial9.text(p): k for k, p in jobs(what).items()}, set(), set(), []
    out = {v: {(ROBOT, arm): {} for arm in ARMS} for v, *_ in want.values()}
    for x in trial9.lines(batch):
        t = trial9.text(x["params"])
        if t not in want:
            raise ValueError(f"{batch} has a job that is not in the list {what}: {x['params'].get('set')} {x['params'].get('index')}")
        variant, arm, k = want[t]
        got.add(t)
        commits.add(x["commit"])
        if x["status"] != "done":
            lost.append((variant, arm, k))
            continue
        trial8.checked(x, entry="plant.trial9:one", study=True)
        out[variant][ROBOT, arm].update({(*k, r["condition"]["name"]): trial9.row(r, arm) for r in x["record"]["runs"]})
    if lack := want.keys() - got:
        raise ValueError(f"{batch} is not finished: {len(lack)} of {len(want)} jobs have no result")
    if len(commits) > 1:
        raise ValueError(f"{batch} ran from more than one commit")
    for variant, _, k in lost:
        for some in out[variant].values():
            for key in [x for x in some if x[:2] == k]:
                del some[key]
    return out, commits.pop(), lost


def numbers(z, condition):
    """The counts of one condition, candidate 8 and the new form"""
    some = [x for x in trial9.pairs(z, [ROBOT]) if x[1][2] == condition]
    h = trial9.hands(some)
    return dict(runs=len(some), refused=sum(bool(a["refusal"]) for _, _, a, _ in some), hands=len(h), off={f"{limit:g} mm": trial9.wrong(h, limit) for limit in (trial9.WRONG, trial9.FAR)}, delivered=trial9.delivered(some), above_10N=trial9.presses(some),
                won=[[a["task"], *k[:2]] for _, k, a, b in some if b["ok"] and not a["ok"]], lost=[[a["task"], *k[:2], b["cause"], b["first"]] for _, k, a, b in some if a["ok"] and not b["ok"]],
                looks={arm: dict(Counter(why or "believed" for r in (a if arm == "r8" else b for _, _, a, b in some) for _, _, why in r["looks"])) for arm in ARMS}, off_by_name={f"{a['task']} {k[0]} {k[1]}": [{h: round(v, 1) for h, v in r["off"].items()} for r in (a, b)] for _, k, a, b in some})


def told(n):
    w, f = n["off"]["4 mm"], n["off"]["8 mm"]
    return (f"hands more than 4 mm off {w[0]} -> {w[1]} and more than 8 mm {f[0]} -> {f[1]} of {n['hands']}; delivered with touch {n['delivered'][0]} -> {n['delivered'][1]} of {n['runs']}" + f" ({n['refused']} without a plan)" * bool(n["refused"])
            + f", of these above 10 N {n['above_10N'][0]} -> {n['above_10N'][1]}")


def read(what, batch, write=None):
    all_, commit, lost = rows(what, batch)
    first, _ = trial9.rows(trial9.STEP, trial9.known(trial9.STEP)["batch"])           # only after the trial has been read
    mine = {k[:2] for z in all_.values() for some in z.values() for k in some}
    first = {w: {k: r for k, r in some.items() if k[:2] in mine and k[2] in CONDITIONS[what]} for w, some in first.items() if w[0] == ROBOT and w[1] in ARMS}
    trial9.say()
    print(f"\n{what}, batch {batch}, commit {commit}, robot as drawn, {len(mine)} requests of the trial. NO BAR: nothing here decides anything. Candidate 8 -> the new form" + (f". Without a result and left out on both sides: {lost}" if lost else ""))
    out = {}
    for title, z in dict(trial=first, **all_).items():
        for c in CONDITIONS[what]:
            n = out[f"{title} {c}"] = numbers(z, c)
            print(f"{dict(trial='as in the trial', errors='other errors').get(title, title)}, {c}: {told(n)}")
            for word in ("won", "lost") if title != "trial" else ():
                for x in n[word]:
                    print(f"  {word} {' '.join(map(str, x))}")
            print(f"  looks: candidate 8 {n['looks']['r8']}; the new form {n['looks'][trial9.STEP]}")
    if write:
        old = trial9.known("aside")
        if what in old:
            raise ValueError(f"The outcome of {what} is written already")
        trial9.save("aside", dict(old or dict(about="Beside the one trial of the second form of sight, without a bar. Robot as drawn, camera, everything simulated: 22 N on round articles, 11 N on dishes, 16 N on bins, 20 N on cartons, nothing can break"),
                                  **{what: dict(batch=batch, commit=commit, lost=lost, counts=out)}))
    return out


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    if what == "jobs":
        for p in jobs(*given).values():
            print(json.dumps(p))
    elif what == "twelve":
        for k in twelve():
            print(trial9.known(trial9.STEP)["task"][f"{k[0]} {k[1]}"], *k)
    elif what == "read":
        read(*given)
    else:
        print(__doc__)
