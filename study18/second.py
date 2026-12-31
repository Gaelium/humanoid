"""The second form of sight (control/fitted.py) played over the stored looks. Simulated, camera controller, used requests only.

    python -m study18.second count find [NAME=VALUE ...]      its counts beside those of the present form; NAME: a setting of control.fitted.Settings
    python -m study18.second count check                      the other half: once, for the form that was chosen on find. It was counted on 31 December 2026 from f6bab491, study18/second.json has both halves
    python -m study18.second jobs                             24 of the same used requests run with the second form, 12 for each robot, entry study18.record:one: does it do in the loop what it does on stored looks, and is a run lost
    python -m study18.second trial BATCH                      reads them beside the stored runs of candidate 8. Used requests, half of them chosen for a bad look: no rate and no gain

BESIDE EACH COUNT stands a second one. The score takes for true what the hand is off in the first frame's own terms, and leaves out that the camera stood up to 1.5 mm and .7 mrad off its calibration when it took that frame. The article was seen with that
error, so a hand that goes to the article errs with it, and a look without any fault of its own is charged up to 2.6 mm. "less the mounting" counts the same hands without that. Only the scoring here reads the hidden draws, as study18/looks.py reads truth.json; the form gets none of it.
"""
from collections import defaultdict
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import time

import numpy as np

from control import fitted, sight
from robot import home_view

from . import lists, looks


def stands(run, look):
    """s of the program at which the robot stood for this look: the beginning of the segment before which it looks, by its name and the joints as planned"""
    prog = run.given()[0]
    return min((round(sum(np.abs(np.array(prog.at(round(float(s["t0"]), 7))[1][i]) - look.plan[k]).max() for i, k in enumerate("ab")), 6), s["t0"]) for s in run.segments if s["name"] == look.at)[1]


class Form:
    """One for each run, inside of run.world()"""

    def __init__(self, run, world, settings=fitted.Settings()):
        prog, _, kin = run.given()
        self.run, self.second, self.fits, self.s = run, fitted.Second(prog, kin, world, home_view.calibration("right"), sight.HAND, sight.MOUNT, settings, run.settings["bulk"]), [], []

    def __call__(self, look, goals, state):
        r, at = look.read, stands(self.run, look)
        t = time.perf_counter()
        out, fits = self.second(look.image, look.arms, at, look.base, look.q, r["q"], r["jaw"], {k: v[:3] for k, v in look.trim.items()})
        self.s.append(time.perf_counter() - t)
        self.fits.append(fits)
        return out


def play(half, settings=fitted.Settings(), robot=None):
    """({run: what looks.play gives}, {(run, look, hand): fit}, [s of every look])"""
    out, fits, s = {}, {}, []
    for run in looks.load(half, robot):
        with run.world() as world:
            form = Form(run, world, settings)
            out[run.id] = looks.play(run, form)
        fits.update({(run.id, n, k): f for n, z in enumerate(form.fits) for k, f in z.items()})
        s += form.s
    return out, fits, s


# --- the score ------------------------------------------------------------------------------------------------
def mounting(run, true):
    """mm: by how much the camera's own mounting error, fixed for the request and hidden, shifted the article in the first frame"""
    from score import conditions, sets
    cam = np.random.default_rng([conditions.hidden(sets.salt(run.set), sets.request(run.set, run.index), "camera"), 153])        # robot/depth.py, Synthetic
    shift, axis, m = cam.uniform(-.0015, .0015, 3), cam.uniform(-.0007, .0007, 3), run.looks[0].model
    with run.world() as world:
        place = m.xpos[np.flatnonzero(world.article)].mean(axis=0)
    return 1e3 * (shift + np.cross(axis, place - np.asarray(home_view.calibration("right").eye)))


def counts(out, fits=None):
    """{title: [hands wrong, the same less the mounting, hands, looks wrong, the same less the mounting, looks]}. A look is judged by what it found at its own frame"""
    true, hands, seen = looks.truth(), *looks.errors(out)
    off = {id: mounting(looks.Run(id), true[id]) for id in out}
    table = defaultdict(lambda: [0] * 6)

    def titles(x):
        if x["variant"]:
            return [f"simple, {x['variant']}, {x['condition']}"]
        return [f"{x['robot']}, {x['condition']}", f"{x['robot']}, " + ("turned camera" if x["condition"].endswith("-turned") else "moved camera or no error")]
    for (id, k), r in hands.items():
        for title in titles(r):
            table[title][0] += r["off"] > looks.WRONG
            table[title][1] += np.linalg.norm(r["rest"] - off[id]) > looks.WRONG
            table[title][2] += 1
    if fits is None:
        found = [(x, x["rest"]) for x in seen]
    else:
        found = []
        for (id, n, k), f in fits.items():
            if f and f["used"]:
                t = true[id]
                found.append((dict(run=id, robot=looks.Run(id).robot, condition=t["condition"], variant=t["variant"]), 1e3 * f["offset"] - t["true"]["looks"][n]["hands"][k]["true_mm"]))
    for x, rest in found:
        for title in titles(x):
            table[title][3] += np.linalg.norm(rest) > looks.WRONG
            table[title][4] += np.linalg.norm(rest + off[x["run"]]) > looks.WRONG
            table[title][5] += 1
    return {k: [int(x) for x in v] for k, v in sorted(table.items())}


def show(title, table):
    print(title)
    for k, (a, b, n, c, d, m) in table.items():
        print(f"  {k:38} hands off by more than {looks.WRONG:g} mm at the grip {a:3} of {n:3}, less the mounting {b:3} | believed looks {c:3} of {m:3}, less the mounting {d:3}")


# --- in the loop ------------------------------------------------------------------------------------------------
def jobs(n=12):
    order, out = lambda p: hashlib.sha256(f"study18|second|{p['set']}|{p['index']}".encode()).hexdigest(), []
    for group in ("drawn", "simple"):
        some = lists.jobs(group)
        for p in sorted((p for p in some if sum((x["set"], x["index"]) == (p["set"], p["index"]) for x in some) == 1), key=order)[:n]:       # one is in two of the older lists
            p["options"] = dict(p["options"], sight=dict(p["options"]["sight"] if isinstance(p["options"]["sight"], dict) else {}, second=True))
            out.append(p)
    return out


def trial(batch):
    old, home = {(t["condition"], r.set, r.index, r.robot): (r.id, t) for r, t in ((looks.Run(x["run"]), looks.truth()[x["run"]]) for x in looks.index() if x["looks"]) if not t["variant"]}, looks.HOME
    with tempfile.TemporaryDirectory() as folder:
        for x in ("runs", "programs"):
            (Path(folder) / x).symlink_to(home / x)
        looks.collect(batch, home=Path(folder))
        new, there = {}, looks.truth(Path(folder))
        for id, t in there.items():
            run = looks.Run(id, Path(folder))
            if run.looks:
                grip = next((x for x in run.phases if x["phase"] in run.grips().values()), run.phases[-1])
                new[id] = dict(goals={k: np.array(v)[:3] for k, v in grip["goals"].items()}, found=[], again=False), run, t
        hands, _ = looks.errors({id: z for id, (z, *_) in new.items()}, Path(folder))
    before, _ = looks.errors({old[t["condition"], r.set, r.index, r.robot][0]: looks.play(looks.Run(old[t["condition"], r.set, r.index, r.robot][0]), looks.stored) for _, r, t in new.values()})
    table = defaultdict(lambda: np.zeros(7, int))
    for id, (_, r, t) in sorted(new.items(), key=lambda x: (x[1][1].robot, x[1][1].set, x[1][1].index, x[1][2]["condition"])):
        was, w = old[t["condition"], r.set, r.index, r.robot]
        if t["ok"] != w["ok"]:
            print(f"{'won ' if t['ok'] else 'LOST'} {r.robot} {r.task} {r.set} {r.index} {t['condition']}: {w['cause'] or 'delivered'} -> {t['cause'] or 'delivered'}")
        a, b = [x for (i, _), x in before.items() if i == was], [x for (i, _), x in hands.items() if i == id]
        table[r.robot, "turned" if t["condition"].endswith("-turned") else "moved or none"] += [1, w["ok"], t["ok"], len(a), sum(x["off"] > looks.WRONG for x in a), len(b), sum(x["off"] > looks.WRONG for x in b)]
    for k, (n, x, y, a, b, c, d) in sorted(table.items()):
        print(f"{', '.join(k)}: {n} runs, delivered with touch {x} by the stored runs and {y} with the second form; hands off by more than {looks.WRONG:g} mm at the grip {b} of {a} and {d} of {c}")


if __name__ == "__main__":
    what, half, *more = *sys.argv[1:], "", ""
    if what == "jobs":
        print("\n".join(map(json.dumps, jobs())))
        sys.exit()
    if what == "trial":
        sys.exit(trial(half))
    if what != "count":
        sys.exit(__doc__)
    more = [x for x in more if x]
    given = {a: float(b) for a, b in (x.split("=") for x in more)}
    s = replace(fitted.Settings(), **{k: int(v) if k in ("starts", "alike") else v for k, v in given.items()})
    show(f"the present form, {half}", counts({r.id: looks.play(r, looks.stored) for r in looks.load(half)}))
    out, fits, took = play(half, s)
    show(f"the second form, {half}, {given or 'as it is'}", counts(out, fits))
    print(f"{len(out)} runs, {len(took)} looks, s for one look on this core: middle {np.median(took):.2f}, nine in ten below {np.percentile(took, 90):.2f}, most {max(took):.2f}")
