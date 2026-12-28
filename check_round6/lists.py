"""The separate check of round 6 of package 3 (92db398, plant/candidate6.py): which requests run again, and which new ones run. Everything simulated, development only.

    python -m check_round6.lists new SIDE     30 requests that no job of the queue ever named, camera, four conditions. SIDE before: plant/candidate.py, after: plant/candidate6.py
    python -m check_round6.lists full         15 requests of p3j-r6 once more, the same jobs
    python -m check_round6.lists off          the verified candidate from this commit on 15 requests of once01 and dev150, both controllers, against once01-r4 and p3h-r4
    python -m check_round6.lists rough        the 9 development requests whose hands unfold farther back and drive in, under larger errors than ASIDE in control/unfold.py is made for (15 mm sideways, not 10)
    python -m check_round6.lists air          the 12 dishes and bins of the step force and cup homesthree 121 with the last form of force, against p3j-force0. Nobody ran that

THE RULE, committed before any of these requests was planned, looked at or run. new: from homesthree (from 60), homesfour and homesfive, without everything that any job of the queue names today
(jobs with a list of indices too), without plant/jobs/used-g7-27dec.json and without what plant/round6.py draws; ordered inside a task and kind of room by sha256("check4g|SET|INDEX"), the first WANTED.
They are written out in NEW. More of the tasks in which once01 won, because the others can't answer, so the count is no estimate for a whole set: weight it by task and room for that.
full and off: of each task the request of once01 and dev150 with the lowest sha256("check4g-again|SET|INDEX") and sha256("check4g-off|SET|INDEX"). A request that is refused or fails stays in.

EXPECTED, before the runs. If these 30 were like once01, mid would win 8 or 9 of them (its rate by task and room), if they were like dev150, 2 or 3. I expect 4 to 6 at mid and at firstbuild, most of them bins,
bowls and mugs, 0 or 1 lost, and more presses above 10 N among the delivered dishes and bins. full: 60 of 60 runs equal. off: 120 of 120 runs equal. air: cup 121 won, bowl 69 not lost, plate 252 under 12 N.
rough, added an hour later, before any result of this check: every one of the nine still delivered with side (10 mm), 4 to 6 of 9 with rough and with rough-high, and at least one canister hit on the drive in."""
import hashlib
import json
import sys

from plant import candidate, candidate6, round6

HOME = ("same", "item"), ("room", "both")
WANTED = dict(mug=(3, 3), bowl=(1, 3), plate=(1, 2), bin=(1, 3), scrubber=(1, 3), palmbrush=(0, 1), sink=(1, 1), shelf=(2, 0), rack=(1, 1), cup=(1, 1))
NEW = [('homesfive', 185), ('homesfour', 64), ('homesthree', 185), ('homesfive', 67), ('homesfive', 126), ('homesfour', 187), ('homesthree', 188), ('homesthree', 191), ('homesthree', 131), ('homesthree', 130), ('homesfive', 13), ('homesfour', 75), ('homesthree', 195), ('homesthree', 285), ('homesfour', 226), ('homesthree', 166), ('homesfive', 106), ('homesfour', 84), ('homesthree', 87), ('homesthree', 266), ('homesfive', 267), ('homesfive', 179), ('homesfive', 48), ('homesfive', 171), ('homesfive', 96), ('homesthree', 156), ('homesthree', 293), ('homesthree', 114), ('homesfive', 1), ('homesfive', 183)]


def order(word, name, index):
    return hashlib.sha256(f"{word}|{name}|{index}".encode()).hexdigest()


def draw():
    from fable import g7
    from plant import unseen
    from score.sets import G7
    from simq import store
    gone = {(n, i) for n, x in json.loads(round6.USED.read_text()).items() for i in x} | {x for s in round6.STEPS for x in round6.drawn(s)} | {(n, i) for n, x in unseen.LOOKED.items() for i in x}
    with store.connect() as db:
        for p, in db.execute("SELECT params FROM jobs WHERE params LIKE '%homes%'"):
            p = json.loads(p)
            gone |= set(unseen.named(p)) | {(p["set"], i) for i in p.get("indices", ())}
    every = [(n, r) for n in unseen.SETS for r in g7.requests(blocks=[G7.index(n)]) if r["index"] >= unseen.FROM.get(n, 0) and (n, r["index"]) not in gone]
    out = []
    for task, counts in WANTED.items():
        for cells, count in zip(HOME, counts):
            out += [x[1:] for x in sorted((order("check4g", n, r["index"]), n, r["index"]) for n, r in every if r["task"] == task and r["cell"] in cells)[:count]]
    return out


def stored(word):
    from robot.home_layout import FULL
    return [min((order(word, n, i), n, i) for n in candidate6.SETS for i in range(150) if FULL[i % 15] == task)[1:] for task in FULL]


def job(name, index, controller, planner):
    return dict(set=name, index=index, controller=controller, conditions=candidate.CONDITIONS, contacts="all", options=candidate.OPTIONS, planner=planner)


def lists(what, side=None):
    if what == "new":
        return [job(*x, "camera", (candidate if side == "before" else candidate6).PLANNER["camera"]) for x in NEW]
    if what == "full":
        return [job(*x, "camera", candidate6.PLANNER["camera"]) for x in stored("check4g-again")]
    if what == "off":
        return [job(*x, c, candidate.PLANNER[c]) for x in stored("check4g-off") for c in candidate.PLANNER]
    if what == "air":
        from score import sets
        return [job(*x, "camera", round6.sides("force")["after"]) for x in round6.drawn("force") if x == ("homesthree", 121) or sets.request(*x)["task"] in ("bowl", "plate", "bin")]
    if what == "rough":
        return [dict(job(*x, "camera", candidate6.PLANNER["camera"]), conditions=["side", "rough", "rough-high"]) for x in [*(("once01", i) for i in (2, 11, 47, 63, 71, 108, 116, 137)), ("dev150", 116)]]
    raise ValueError(what)


if __name__ == "__main__":
    for x in lists(*sys.argv[1:]):
        print(json.dumps(x))
