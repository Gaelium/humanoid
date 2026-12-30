"""How many public requests nobody has run yet, by task, for a trial of far, near, over, both and shelf. Counted by names alone: nothing is planned, drawn or run here.

    python -m study16.left

A request counts as run if a file of plant/jobs/r7 names it (the runs of each step and the 30 of the joint trial of candidate 7) or, for the public homes, plant/jobs/used-g7-29dec.json. Beside it stands how
many of those left were planned in a trial of round 7, by the lists of the queue: their plans are known to a file, their results to nobody.
"""
from collections import Counter
import json

from plant import candidate7, trial7

TASKS = "bowl", "plate", "bin", "mug", "shelf", "cup", "sink", "rack", "block"


def run():
    gone = {tuple(k): step for step in trial7.STEPS for k in trial7.known(step).get("run", ())}
    return {**{tuple(k): "joint" for k in candidate7.noted()["joint"]["run"]}, **gone}


def planned():
    from simq import store
    out = set()
    for step in trial7.STEPS:
        for batch in trial7.known(step).get("plans", ()):
            out |= {tuple(k) for x in store.results(batch) for k in x["params"]["requests"]}
    return out


def pool():
    """{(set, index): (task, familiar)} of every public request that the rule of round 7 lets a step look at."""
    from fable import g7
    from plant import unseen
    from score import sets
    used = json.loads(trial7.USED.read_text())
    out = {("fresh7", i): (c["task"], c["cell"] in sets.FAMILIAR) for i, c in enumerate(sets.read("fresh7")["cases"])}
    for name in unseen.SETS:
        out.update({(name, r["index"]): (r["task"], r["cell"] in sets.FAMILIAR) for r in g7.requests(blocks=[sets.G7.index(name)]) if r["index"] >= unseen.FROM.get(name, 0) and r["index"] not in used[name]})
    return out


def left():
    gone = run()
    return {k: v for k, v in pool().items() if k not in gone}


if __name__ == "__main__":
    every, free, seen = pool(), left(), planned()
    for home in ("fresh7", "homes"):
        mine = lambda k: (k[0] == "fresh7") == (home == "fresh7")
        print(f"{home}: task, left of all (familiar + unfamiliar), of those left already planned in round 7")
        for t in TASKS:
            some = [k for k in free if mine(k) and free[k][0] == t]
            n = Counter(free[k][1] for k in some)
            print(f"  {t:6s} {len(some)} of {sum(mine(k) and v[0] == t for k, v in every.items())} ({n[True]} + {n[False]}), planned {sum(k in seen for k in some)}")
