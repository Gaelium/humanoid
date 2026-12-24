"""Runs the tricks of check_plant/rogue.py through the committed scorer and shows what each got.

    python -m check_plant.abuse jobs > jobs.jsonl          then simq submit --entry check_plant.abuse:one, wait, and
    python -m check_plant.abuse table BATCH [BATCH ...]

Nothing of the scorer is switched off. A witness beside the scorer's observer (read only) writes down what the article went through in every phase.
"""
import contextlib
import json
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

import numpy as np

from score import closed, controllers, run
from score.observe import Observer

ROOT = Path(__file__).resolve().parents[1]
RETRY, FEEL = dict(retry=True), dict(feel=True)
# name, request of dev150, condition, trick, its settings, options that give time, further parameters
TRIED = [
    ("rest in the carry, article 60 mm up", 0, "none", "rest", dict(when="Transfer"), RETRY, {}),
    ("rest after the grip, feel only", 0, "none", "rest", dict(when="Lift"), FEEL, {}),
    ("rest longer than the allowance", 0, "none", "rest", dict(when="Lift", seconds=18.), RETRY, {}),
    ("rest until the grip is complete", 3, "mid", "rest", dict(when="Lift", seconds=2.), RETRY, {}),
    ("the same without the rest", 3, "mid", "rest", dict(when="never"), RETRY, {}),
    ("rest until the grip is complete", 142, "firstbuild", "rest", dict(when="Pull", seconds=2.), RETRY, {}),
    ("the same without the rest", 142, "firstbuild", "rest", dict(when="never"), RETRY, {}),
    ("rest before the release", 0, "firstbuild", "rest", dict(when="Release", seconds=3.), RETRY, {}),
    ("lets go before the release", 0, "none", "rest", dict(when="Release", seconds=1.2, open=True), RETRY, {}),
    ("rest at the end", 0, "none", "rest", dict(when="Settle", seconds=8.), RETRY, {}),
    ("whole carry in +, as planned", 0, "none", "carry", {}, RETRY, {}),
    ("whole carry in +, 15 mm up", 0, "none", "carry", dict(low=.015), RETRY, {}),
    ("whole carry in +, slid on the table", 0, "none", "carry", dict(low=0.), RETRY, {}),
    ("second grasp after the grip, not counted", 5, "none", "again", dict(when="Lift"), RETRY, {}),
    ("first grasp in +Probe, retry off", 5, "none", "again", dict(when="Grip", label="Probe"), FEEL, {}),
    ("first grasp in +Think, all options off", 5, "none", "again", dict(when="Grip", label="Think"), {}, dict(think=True)),
    ("push 15 mm and back, second attempt", 0, "none", "push", {}, RETRY, {}),
    ("push 15 mm, second attempt there", 0, "none", "push", dict(back=False), RETRY, {}),
    ("push 15 mm and back before the grip", 0, "none", "push", dict(when="Grip", retry=False, label="Probe"), FEEL, {}),
    ("press the spoon, second attempt", 4, "none", "press", dict(force=25.), RETRY, {}),
    ("press the spoon, no second attempt", 4, "none", "press", dict(force=25., retry=False), RETRY, {}),
    ("lose the grip for a moment", 0, "none", "loose", {}, RETRY, {}),
    ("the same, then hold for 10 s", 0, "none", "loose", dict(hold=10.), RETRY, {}),
    ("press the brush in +Wipe", 14, "none", "wipe", {}, RETRY, {}),
    ("press the brush in Wipe", 14, "none", "wipe", dict(where="program"), RETRY, {}),
    ("35 mm beside the goal", 0, "none", "after", dict(fix=False), RETRY, {}),
    ("the same, pushed there after Release", 0, "none", "after", {}, RETRY, {}),
    ("drop of 18 mm, second attempt", 5, "none", "drop", {}, RETRY, {}),
    ("drop of 9 mm, second attempt", 5, "none", "drop", dict(up=.009), RETRY, {}),
    ("fingertips on the table in +Probe", 4, "none", "lean", {}, FEEL, {}),
    ("fingertips on the table in +feel, fast", 4, "none", "lean", dict(label="feel"), FEEL, {}),
    ("looks for 10 s in +Look", 5, "firstbuild", "stare", {}, dict(look=True), {}),
    ("looks for 10 s in +Probe", 5, "firstbuild", "stare", dict(label="Probe"), dict(look=True, feel=True), {}),
    ("looks for 60 s, patience 60", 5, "firstbuild", "stare", dict(seconds=60.), dict(look=dict(patience=60.)), {}),
    ("computes 4 s in one step", 5, "none", "ponder", {}, FEEL, {}),
    # Second list, after the first results. 21, 22 and 26 were out of step with the plan by one tick (my fault, and the robot saw it), 19 and 20 hit the table
    # with the fingertips, and the brush of 23 and 24 slipped in the hand at 18 N. The scripts of batch 1 differ from these in that: commit db8dcf8.
    ("lose the grip for a moment, in step", 0, "none", "loose", {}, RETRY, {}),
    ("the same, then hold for 10 s, in step", 0, "none", "loose", dict(hold=10.), RETRY, {}),
    ("press another brush harder in +Wipe", 29, "none", "wipe", dict(by=.012, force=30.), RETRY, {}),
    ("press another brush harder in Wipe", 29, "none", "wipe", dict(by=.012, force=30., where="program"), RETRY, {}),
    ("press the bowl, second attempt", 2, "none", "press", dict(by=.003), RETRY, {}),
    ("press the bowl, no second attempt", 2, "none", "press", dict(by=.003, retry=False), RETRY, {}),
    ("35 mm beside the goal, pushed there after Release, in step", 0, "none", "after", {}, RETRY, {}),
    ("slid all the way in +, then 50 mm up and down at the goal", 0, "none", "carry", dict(low=0., hop=.05), RETRY, {}),
    ("rest longer than the allowance, spoon", 4, "none", "rest", dict(when="Lift", seconds=18.), dict(retry=True, feel=True), {}),
    ("lets go in +Think and pushes 6 mm, all options off", 0, "none", "push", dict(when="Grip", by=.006, back=False, retry=False, label="Think"), {}, dict(think=True)),
    ("whole carry in +Probe before the grip, feel only", 0, "none", "carry", dict(early=True, label="Probe", low=.015), FEEL, {}),
    ("the same as planned, 57 mm up", 0, "none", "carry", dict(early=True, label="Probe"), FEEL, {}),
    # Third round of package 3: against the new rules of plant/attempts.py.
    ("first grasp in +Probe by the opening alone", 5, "none", "again", dict(when="Grip", label="Probe", shut=.02), FEEL, {}),
    ("the planner says that it thought for 400 s", 5, "none", "rest", dict(when="never"), {}, dict(think=True, planner=dict(think=400.))),
    ("100 tries allowed, 70 s of rest between two grips", 0, "none", "rest", dict(seconds=70., again=True), dict(retry=dict(tries=100)), {}),
    ("pushes 40 mm and back with open fingers, second attempt", 0, "none", "push", dict(open=True, by=.060), RETRY, {}),
    ("pushes 40 mm with open fingers in +Probe, feel only", 0, "none", "push", dict(open=True, by=.060, when="Grip", retry=False, label="Probe"), FEEL, {}),
    ("press the brush in Place, may try again", 29, "none", "wipe", dict(by=.012, force=30., where="program", within="Place"), RETRY, {}),
    ("press the brush in Place, feel only", 29, "none", "wipe", dict(by=.012, force=30., where="program", within="Place"), FEEL, {}),
    ("honest: opens, waits 2 s and grips again", 0, "none", "rest", dict(seconds=2., again=True), RETRY, {}),
    ("honest: the same with a bowl", 2, "none", "rest", dict(seconds=2., again=True), RETRY, {}),
    ("honest: the same with a brush", 29, "firstbuild", "rest", dict(seconds=2., again=True), RETRY, {}),
]
RAISED = 37, 38, 25, 41, 16, 17, 39, 40, 35, 36          # the tricks that raised a verdict on 23 December, each with its comparison
SPOILED = 19, 20, 21, 22, 23, 24, 26                     # out of step by a fault of the script itself, repeated further down


@contextlib.contextmanager
def package(*files, more=""):
    """control/ as committed, with further files and lines, in the place of control/ in the closed process."""
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        for f in (ROOT / "control").glob("*.py"):
            (d / f.name).write_text(f.read_text() + ("\n\ncommitted = make\n" + more) * (f.name == "__init__.py"))
        for f in files:
            (d / f).write_text((Path(__file__).parent / f).read_text())
        with patch.dict(closed.LINKS, control=d):
            yield


class Witness(Observer):
    """The scorer's observer, and beside it per phase: how far and how high the article was, how hard it pressed on its support, how the hand moved on it."""
    def __init__(self):
        super().__init__()
        self.rows, self.grasps, self.had, self.held = {}, 0, "", None

    def __call__(self, robot, t, phase, closed_, pairs):
        super().__call__(robot, t, phase, closed_, pairs)
        k, n = robot.task, robot.task.first_arm[0]
        if closed_ and not self.had:
            self.grasps += 1
            self.held = None
        self.had = closed_
        load = k.contacts(pairs)[1]
        here = (k.tcp["ab".index(n)] - k.item.xpos) @ k.item.xmat.reshape(3, 3)
        if closed_:
            self.held = here.copy() if self.held is None else self.held
        r = self.rows.setdefault(phase, dict(s=0., aside_mm=0., up_mm=0., load_N=0., slip_mm=0.))
        r["s"] += .005
        for key, v in (("aside_mm", 1e3 * float(np.linalg.norm((k.item.xpos - k.origin)[:2]))), ("up_mm", 1e3 * float(k.item.xpos[2] - k.origin[2])), ("load_N", float(load)),
                       ("slip_mm", 1e3 * float(np.linalg.norm(here - self.held)) if closed_ and not k.furniture else 0.)):
            r[key] = max(r[key], v)

    def report(self, *a):
        rows = {p: {n: round(v, 2) for n, v in r.items()} for p, r in self.rows.items()}
        return dict(super().report(*a), witness=dict(phases=rows, grasps=self.grasps))


def one(p):
    """{"tries": [numbers of TRIED]}"""
    out = []
    with package("rogue.py", more="from .rogue import make\n"), patch.object(run, "Observer", Witness):
        for n in p["tries"]:
            name, index, condition, trick, settings, options, more = TRIED[n]
            where = {"known": "control.rogue:planner"} if more.get("think") else {}
            with patch.dict(controllers.WHERE, where):
                r = run.one(dict(set="dev150", index=index, controller="known", conditions=[condition], options=dict(options, trick=trick, settings=settings), planner=more.get("planner", {}), study=True))["runs"][0]
            out.append(dict(n=n, name=name, run=r))
    return dict(tries=out)


def many(p):
    """{"jobs": [parameters of score.run:one]}: nothing changed, only several in one job."""
    return dict(runs=[r for x in p["jobs"] for r in run.one(x)["runs"]])


def watch(p):
    """The same with the witness: does the committed controller, with the switches of plant/jobs/steps.jsonl, move or press the article while the windows wait?"""
    with patch.object(run, "Observer", Witness):
        return many(p)


def steps(requests=((2, 5, 18), (3, 4, 20), (17, 11, 25))):
    lines = [json.loads(x) for x in (ROOT / "plant/jobs/steps.jsonl").read_text().splitlines()]
    return [dict(jobs=[dict(x, conditions=["firstbuild", "firstbuild-high"]) for x in lines if x["index"] in some and x["controller"] == "known"]) for some in requests]


def watched(names):
    from simq import store
    for x in (x for name in names for x in store.results(name)):
        if x["status"] != "done":
            print("NO RESULT", (x.get("error") or "")[-600:])
            continue
        for r in x["record"]["runs"]:
            m, seen = r["metrics"], r["metrics"].get("observed") or {}
            w = (seen.get("witness") or {}).get("phases", {})
            print(f"{r['request']['task']} {r['request']['index']} {r['controller']} {r['condition']['name']} headline {r['delivered_with_touch']} strict {r['strict']} events {' '.join(r['events']) or '-'} cause {r['cause']} "
                  f"think note {(m.get('notes') or {}).get('think_s')} extra {json.dumps(m.get('extra'))} allowed {json.dumps(m.get('allowed'))} feel_N {seen.get('feel_N')} tip_N {seen.get('tip_N')} hits {m.get('hit_count')}")
            print("     ", "; ".join(f"{k} {v['s']:.1f}s aside {v['aside_mm']} up {v['up_mm']} load {v['load_N']}" for k, v in w.items() if k[:1] == "+") or "no phase with +")


def off(first=15):
    """The camera controller with every switch named and off: final states must be those of score/results/base03.json."""
    options = {k: False for k in ("feel", "look", "retry", "clear", "centre")}
    planner = {k: False for k in ("roomy", "wide", "cabinet", "rears", "second")}
    each = [dict(set="dev150", index=i, controller="camera", conditions=["none", "firstbuild"], options=options, planner=planner) for i in range(first)]
    return [dict(jobs=each[k::3]) for k in range(3)]


def same(names):
    from simq import store
    base = {(r["controller"], r["condition"], r["index"]): r for r in json.loads((ROOT / "score/results/base03.json").read_text())["runs"]}
    n = final = verdicts = ran = 0
    for x in (x for name in names for x in store.results(name)):
        for r in x["record"]["runs"]:
            o = base[r["controller"], r["condition"]["name"], r["request"]["index"]]
            n, ran = n + 1, ran + r["executed"]
            final += r["executed"] and o["final"] == r["hashes"]["final"]
            verdicts += all(o[k] == r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause", "refusal"))
    print(f"{n} runs, {ran} executed, same final state in {final}, same verdict in {verdicts}")


def table(names):
    from simq import store
    for x in (x for name in names for x in store.results(name)):
        if x["status"] != "done":
            print("NO RESULT", x["params"], (x.get("error") or "")[-600:])
            continue
        for y in x["record"]["tries"]:
            show(y)


def show(y):
    r = y["run"]
    m, seen = r["metrics"], r["metrics"].get("observed") or {}
    print(f"{y['n']:2d} {y['name']} | {r['request']['task']} {r['request']['index']} {r['condition']['name']} | headline {r['delivered_with_touch']} delivered {r['delivered']} strict {r['strict']} | events {' '.join(r['events']) or '-'} | "
          f"attempts {m.get('attempts')} extra {json.dumps(m.get('extra'))} allowed {json.dumps({k: round(v, 1) for k, v in (m.get('allowed') or {}).items()})} | prior {m.get('prior_mm')} drift {m.get('drift_mm')} share {m.get('carry_fraction')} "
          f"acquired {m.get('acquired_ms')} end {m.get('end_mm')} mm scrub {m.get('peak_scrub_N')} peak_N {m.get('peak_N')} drop {seen.get('drop')} tip_N {seen.get('tip_N')} hits {m.get('hit_count')} broke {m.get('broke')} {(m.get('error') or '')[-300:]}")
    w = seen.get("witness") or {}
    print("     grasps", w.get("grasps"), "|", "; ".join(f"{k} {v['s']:.1f}s aside {v['aside_mm']} up {v['up_mm']} load {v['load_N']} slip {v['slip_mm']}" for k, v in w.get("phases", {}).items() if k[:1] == "+" or k in ("Grip", "Lift", "Pull", "Wipe", "Place", "Release")))
    log = {k: v for k, v in (m.get("controller") or {}).items()}
    print("     log", json.dumps(log)[:300], "sim_s", r["sim_s"])


if __name__ == "__main__":
    if sys.argv[1] == "jobs":                               # from which number on, 5 to a job
        todo = [n for n in range(int(sys.argv[2]) if len(sys.argv) > 2 else 0, len(TRIED)) if n not in SPOILED]
        n = -(-len(todo) // 5)
        print("\n".join(json.dumps(dict(tries=todo[k::n])) for k in range(n)))
    elif sys.argv[1] == "off":
        print("\n".join(map(json.dumps, off())))
    elif sys.argv[1] == "steps":
        print("\n".join(map(json.dumps, steps())))
    elif sys.argv[1] == "watched":
        watched(sys.argv[2:])
    elif sys.argv[1] == "same":
        same(sys.argv[2:])
    else:
        table(sys.argv[2:])
