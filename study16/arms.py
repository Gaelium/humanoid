"""What the arms of this study switch on, and on which requests of the four open sets each step acts. Planning alone, nothing is simulated here.

    python -m study16.arms plans        the jobs that plan. Entry study16.arms:plans, --timeout 7200

Base arm c7: plant/candidate7.py. The steps are those of plant/plan7.json, word for word: far, near, over, both, shelf. five: all of them. press2: the settings of press2, which missed its own bar.
five+level: the five with the one part of press that study 10 asked for beside far, and nothing else of it: a bowl in level hands is felt to stand by the lag of the lifts, because no load cell of such a hand
sees its support. It changes bowls in level hands only. It is a part of a step that failed twice as a whole, no new idea, and study16/lists.py says so beside its runs.
lean+level: the same without over, added on 30 December after over had been read: it wins almost nothing that far or near don't win as well, and it acts on 43 of the 80 open dishes.
A run is the same where program, squeeze and places to feel are the same, so only requests on which one of them changes are worth a run. far, near and over change nothing in the planner's search: the
program of c7 is asked once, and what the settings do with it is read off it. both and shelf are asked only where c7 has no plan.
"""
import copy
import json
import sys

from plant import candidate7, trial7

FIVE = "far", "near", "over", "both", "shelf"
SETS = "dev150", "once01", "once02", "once03"
BASE = trial7.kept()
ARMS = {"c7": (), **{k: (k,) for k in FIVE}, "five": FIVE, "press2": ("press2",), "five+press2": (*FIVE, "press2"), "five+level": FIVE, "lean+level": tuple(k for k in FIVE if k != "over")}
LEVEL = dict(options=dict(gentle=dict(level=.016)), planner=dict(pace={"bowl level": dict(Lower=1, Land=.6)}))       # word for word as in press and press2
FEELS = dict(c7={}, far=dict(far=True), over=dict(over=True), both=dict(far=True, over=True))
EACH = 3            # requests in one job


def arm(name):
    """The two halves of a job of score.run:one."""
    out = trial7.arm([*BASE, *ARMS[name]])
    return trial7.merged(out, LEVEL) if name.endswith("+level") else out


def refused():
    """[(set, index)] without a plan in the stored lists of round 6, where the article was seen: the only ones that both and shelf are asked about. A stored refusal of round 6 may have a plan in candidate 7
    (the spoon dev150 79 has); the entry finds out."""
    return sorted({k[:2] for k, r in candidate7.stored().items() if r["refusal"] == "no_path"})


def asked():
    from robot.home_layout import FULL
    none = refused()
    dishes = [(s, i) for s in SETS for i in range(150) if FULL[i % len(FULL)] in ("bowl", "plate") and (s, i) not in none]
    return [("dish", k) for k in dishes] + [("refused", k) for k in none]


def planning():
    for kind in ("dish", "refused"):
        these = [k for x, k in asked() if x == kind]
        for n in range(0, len(these), EACH):
            yield dict(kind=kind, requests=these[n:n + EACH])


def plans(p):
    """Entry for the queue. One picture and one plan of c7 for each request, and what the steps make of it."""
    import time
    import bodies
    from control import force
    from score import conditions, controllers, sets
    from score.run import sha
    c7, five = arm("c7"), arm("five")
    out = []
    with bodies.using("outboard155"):
        for name, index in p["requests"]:
            q, t = sets.request(name, index), time.process_time()
            case = dict(controllers.brief(q, bodies.settings("outboard155", "broad"), 0), camera_mount=controllers.MOUNT)
            shot = controllers.picture(case, q["room"], conditions.hidden(sets.salt(name), q, "camera"))
            row = dict(set=name, index=index, task=q["task"], cell=q["cell"], familiar=q["familiar"])
            plan = controllers.camera(case, *shot, **c7["planner"])
            row.update(refusal=plan.refusal, path=sha(plan.prog.recipe()) if plan.prog is not None else None, acts=[])
            if plan.prog is not None:
                n = plan.prog.notes
                row.update(holds=n.get("holds"), think_s=n.get("think_s"), feels={k: trial7.place(plan.prog, dict(c7["options"]["feel"], **more)) for k, more in FEELS.items()})
                f = row["feels"]
                if f["c7"] is not None:
                    row["acts"] = [k for k in ("far", "over") if f[k] != f["c7"]] + ["near"] * (q["task"] in force.DISHES and force.beside(plan.prog) and n.get("last") != "both")
                    row["over_after_far"] = f["both"] != f["far"]
            else:
                new = controllers.camera(case, *shot, **five["planner"])
                row.update(five=dict(refusal=new.refusal, last=new.prog.notes.get("last"), think_s=new.prog.notes.get("think_s"), path=sha(new.prog.recipe())) if new.prog is not None else dict(refusal=new.refusal, think_s=new.spent))
                if new.prog is not None:
                    row["acts"] = [dict(both="both", upward="shelf")[row["five"]["last"]]]
                    row["feels"] = {k: trial7.place(new.prog, dict(c7["options"]["feel"], **more)) for k, more in FEELS.items()}
            out.append(dict(row, cpu_s=round(time.process_time() - t, 1)))
    return dict(plans=copy.deepcopy(out))


if __name__ == "__main__":
    if sys.argv[1:] != ["plans"]:
        sys.exit(__doc__)
    for x in planning():
        print(json.dumps(x))
