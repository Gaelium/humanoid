"""Which public requests nobody has run yet, by names alone: nothing is planned, drawn or run here. For the trials of rounds 8 to 10 (plant/trial8.py, plant/trial9.py, plant/trial10.py). Until 30 December 2026 this stood in study16/left.py.

    python -m plant.unused            how many are left, by task
    python -m plant.unused queue      the same names against every job that the queue ever got: which lists name one of them, and with what entry. Only lists that plan may

A request counts as run if a file of plant/jobs/r7 names it (the runs of each step of round 7, and the 30 of the joint trial of candidate 7), a file of plant/jobs/r8, plant/jobs/r9 or plant/jobs/r10, or, for the public homes,
plant/jobs/used-g7-29dec.json. The studies 13 to 17 and the judge of round 8 took no other fresh requests than those (their job lists say so, and the queue: see above).
"""
from collections import Counter, defaultdict
from functools import cache
import json
import sys

from . import candidate7, trial7, unseen

OUT, NEXT, LAST = (trial7.OUT.parent / x for x in ("r8", "r9", "r10"))


def run(but=None):
    """{(set, index): the step or list that has run it}, rounds 7 and 8, without the step ``but`` of round 8."""
    out = {tuple(k): "joint" for k in candidate7.noted()["joint"]["run"]}
    out.update({tuple(k): step for step in trial7.STEPS for k in trial7.known(step).get("run", ())})
    for path in sorted(x for x in OUT.glob("*.json") if x.stem != but):
        out.update({tuple(k): f"r8 {path.stem}" for k in json.loads(path.read_text()).get("run", ())})
    return out


def later(but=None):
    """The same for round 9, without its step ``but``. Apart, because the 30 of the joint trial of candidate 8 were drawn from what rounds 7 and 8 had run by then."""
    return {tuple(k): f"r9 {path.stem}" for path in sorted(NEXT.glob("*.json")) if path.stem != but for k in json.loads(path.read_text()).get("run", ())}


def last(but=None):
    """The same for round 10. Apart, because the draw of round 9 was made from what was left then."""
    return {tuple(k): f"r10 {path.stem}" for path in sorted(LAST.glob("*.json")) if path.stem != but for k in json.loads(path.read_text()).get("run", ())}


def planned():
    """What a trial of round 7 has planned, by the lists of the queue: these plans are known to a file, no result is known to anybody."""
    from simq import store
    return {tuple(k) for step in trial7.STEPS for batch in trial7.known(step).get("plans", ()) for x in store.results(batch) for k in x["params"]["requests"]}


def refused():
    """[(task, set, index)] of what is left and had no plan in any trial of round 7. Its result stands in plant/plan8.json, so that no rule hangs on the queue's files."""
    from simq import store
    free, rows = left(), defaultdict(list)
    for step in trial7.STEPS:
        for batch in trial7.known(step).get("plans", ()):
            for x in store.results(batch):
                for r in (x.get("record") or {}).get("plans", ()):
                    if "a" in r and (r["set"], r["index"]) in free:
                        rows[r["set"], r["index"]] += [r["a"]["refusal"], r["b"]["refusal"]]
    return sorted((free[k][0], *k) for k, v in rows.items() if all(v))


@cache
def pool():
    """{(set, index): (task, familiar)} of every public request that the rules of rounds 7 and 8 let a step look at."""
    from fable import g7
    from score import sets
    used = json.loads(trial7.USED.read_text())
    out = {("fresh7", i): (c["task"], c["cell"] in sets.FAMILIAR) for i, c in enumerate(sets.read("fresh7")["cases"])}
    for name in unseen.SETS:
        out.update({(name, r["index"]): (r["task"], r["cell"] in sets.FAMILIAR) for r in g7.requests(blocks=[sets.G7.index(name)]) if r["index"] >= unseen.FROM.get(name, 0) and r["index"] not in used[name]})
    return out


def left(but=None, before=None):
    """What nobody has run, without the step ``but`` of any round. ``before``: 10 for what was left when round 9 drew"""
    gone = {**({} if before == 10 else last(but)), **later(but), **run(but)}
    return {k: v for k, v in pool().items() if k not in gone}


def named(x, free):
    """Every request of ``free`` that the parameters of a job name, however deep: as set and index, as a list of indices, or as a pair."""
    if isinstance(x, dict):
        name, many = x.get("set") or x.get("block"), x.get("indices")
        if isinstance(name, str):
            yield from ((name, i) for i in [x.get("index"), *(many if isinstance(many, list) else ())] if isinstance(i, int) and (name, i) in free)
        for v in x.values():
            yield from named(v, free)
    elif isinstance(x, list):
        if len(x) == 2 and isinstance(x[0], str) and isinstance(x[1], int) and tuple(x) in free:
            yield tuple(x)
        for v in x:
            yield from named(v, free)


def queue():
    """{list: (entry, requests of those left that it names)}. Asks the queue, read only."""
    from simq import store
    free, out = left(), defaultdict(set)
    with store.connect() as db:
        entry = {name: e for name, e in db.execute("SELECT name, entry FROM batches")}
        for batch, params in db.execute("SELECT batch, params FROM jobs WHERE params LIKE '%fresh7%' OR params LIKE '%homes%'"):
            out[batch] |= {*named(json.loads(params), free)}
    return {k: (entry.get(k), v) for k, v in out.items() if v}


if __name__ == "__main__":
    if sys.argv[1:] == ["queue"]:
        for name, (entry, some) in sorted(queue().items(), key=lambda x: -len(x[1][1])):
            print(f"{name}, {entry}: {len(some)} of those left{'' if entry.endswith(':plans') else '. NOT A LIST THAT ONLY PLANS'}")
    else:
        every, free = Counter(v[0] for v in pool().values()), Counter(left().values())
        for t in sorted(every):
            print(f"{t:10s} {free[t, True] + free[t, False]} of {every[t]} left ({free[t, True]} in familiar rooms, {free[t, False]} in unfamiliar ones)")
        print(f"{sum(free.values())} of {sum(every.values())}")
