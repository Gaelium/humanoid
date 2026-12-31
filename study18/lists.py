"""Study 18, the pictures of the looks: which requests, and into which half each goes. Simulated, camera controller, USED requests only. Entry study18.record:one, every job a study and in no headline.

    python -m study18.lists jobs [drawn|simple|variants]       the jobs, with the parameters of the stored runs with which each is compared
    python -m study18.lists halves                             the split

WRITTEN DOWN AND COMMITTED ON 31 DECEMBER 2026 BEFORE ANY FRAME WAS KEPT.
drawn       candidate 8 on the robot as drawn, dev150 0 to 59, under none, firstbuild and firstbuild-turned, against p3r-drawn. Seven of the 60 took no look there and are left out (BLIND): four shelves, two requests without a plan
            and cup 45, whose runs end before the first look. 53 jobs.
simple      the simple robot, six conditions. TROUBLE: every request on which the rule of 8 mm refused a look in the lists of round 8 (python -m plant.strange8 rule on r8-sight, r8-sight-again, r8-near, r8-near-again, r8-bins,
            r8-bins-again, r8-nearer, r8-nearer-again, r8-looks2, r8-strange, r8-moved, r8-variants, p3r-joint: 27 requests) and every one on which an arm with sight lost a run that the arm beside it, without sight, delivers
            (7 more), and bowl fresh7 43, which only the step near lost. Two are run with both draws of the hidden errors, because the rule refused looks in both: 37 jobs. PLAIN: the first requests of plant/jobs/r8/strange.json of the
            four tasks that TROUBLE lacks: 4 jobs. p3r-r8 and p3r-r8-turned are not looked at.
            So 35 of these 39 requests were CHOSEN FOR A BAD LOOK OR A LOST RUN. No count over them is a rate.
variants    a hand of which the camera loses 70% of the points ("gloss": .7), and a hand that is 2 mm thinner or thicker than the model laid over the points ("bulk": .002, -.002), on four requests of r8-strange that are in
            simple too: of the two-handed ones (bin, bowl, plate) and of the others the first two each by sha256("study18|variant|SET|INDEX"). none, firstbuild and firstbuild-turned. 12 jobs. bulk -.002 has never run before.

THE SPLIT goes by requests, never by looks or runs: whatever robot, condition, draw or variant, all runs of a request are in the same half. Order: the requests of drawn, then those of simple that are not among them, within each by task and
then by sha256("study18|SET|INDEX"). Along this order they go alternately into find and check. A study chooses its form on find and counts it on check, once.
"""
import hashlib
import json
import sys

from robot.home_layout import FULL

SIX = ["none", "mid", "firstbuild", "firstbuild-high", "mid-turned", "firstbuild-turned"]
THREE = ["none", "firstbuild", "firstbuild-turned"]
BLIND = 3, 9, 16, 24, 39, 45, 54
TROUBLE = [     # task, set, index, stored list, why
    ("bin", "fresh7", 121, "r8-bins-again", "refused"), ("bin", "fresh7", 141, "r8-nearer", "refused"), ("bin", "fresh7", 145, "r8-bins-again", "refused"), ("bin", "homesfive", 105, "r8-bins", "refused"),
    ("bin", "homesfour", 285, "r8-bins", "refused"), ("bin", "homesthree", 105, "r8-bins-again", "refused"), ("bin", "once03", 11, "r8-strange", "refused"),
    ("bowl", "fresh7", 23, "r8-near-again", "refused"), ("bowl", "fresh7", 27, "r8-near", "refused"), ("bowl", "fresh7", 31, "r8-near-again", "refused"), ("bowl", "fresh7", 39, "r8-near-again", "refused"),
    ("bowl", "once03", 107, "r8-strange", "refused"), ("bowl", "fresh7", 13, "r8-sight", "lost"), ("bowl", "fresh7", 43, "r8-near", "lost by near"),
    ("handoff", "fresh7", 325, "r8-nearer", "refused"), ("handoff", "fresh7", 329, "p3r-joint", "refused"), ("handoff", "fresh7", 313, "r8-sight-again", "lost"), ("handoff", "homesfive", 101, "r8-sight", "lost"),
    ("mug", "fresh7", 163, "r8-sight", "refused"), ("mug", "fresh7", 163, "r8-sight-again", "refused"),
    ("palmbrush", "homesthree", 179, "r8-sight", "refused"), ("palmbrush", "homesthree", 179, "r8-sight-again", "refused"), ("palmbrush", "homesfour", 117, "r8-sight", "lost"), ("palmbrush", "homesthree", 177, "r8-sight", "lost"),
    ("plate", "fresh7", 81, "r8-near", "refused"), ("plate", "fresh7", 95, "r8-near", "refused"), ("plate", "fresh7", 107, "r8-near", "refused"), ("plate", "once03", 48, "r8-strange", "refused"),
    ("rack", "fresh7", 433, "r8-sight", "lost"), ("rack", "fresh7", 438, "r8-sight-again", "lost"),
    ("scrubber", "fresh7", 244, "r8-sight", "refused"), ("scrubber", "homesfive", 206, "r8-sight", "refused"), ("scrubber", "once02", 36, "r8-looks2", "refused"), ("scrubber", "once03", 96, "r8-looks2", "refused"),
    ("sink", "homesfive", 231, "r8-nearer-again", "refused"), ("sink", "once02", 87, "r8-strange", "refused"), ("spoon", "homesfive", 79, "r8-nearer", "refused")]
PLAIN = [("block", "dev150", 5, "r8-strange", "plain"), ("cup", "once03", 135, "r8-strange", "plain"), ("cupboard", "once03", 128, "r8-strange", "plain"), ("drawer", "once02", 82, "r8-strange", "plain")]
PAIRS = "bin", "bowl", "plate"
VARIANTS = dict(gloss=dict(gloss=.7), thick=dict(bulk=.002), thin=dict(bulk=-.002))


def sha(text):
    return hashlib.sha256(text.encode()).hexdigest()


def drawn():
    return [(FULL[i % len(FULL)], "dev150", i) for i in range(60) if i not in BLIND]


def halves():
    """{(set, index): "find" or "check"}"""
    first, second = drawn(), sorted({x[:3] for x in TROUBLE + PLAIN} - set(drawn()))
    order = [x for some in (first, second) for x in sorted(some, key=lambda x: (x[0], sha(f"study18|{x[1]}|{x[2]}")))]
    return {x[1:]: ("find", "check")[n % 2] for n, x in enumerate(order)}


def strange():
    """The four requests of the variants."""
    some = sorted((x for x in TROUBLE + PLAIN if x[3] == "r8-strange"), key=lambda x: sha(f"study18|variant|{x[1]}|{x[2]}"))
    return [x for two in (True, False) for x in [y for y in some if (y[0] in PAIRS) == two][:2]]


def stored(batch):
    """(entry of a finished list, [parameters of its jobs with sight])"""
    from simq import store
    with store.connect() as db:
        entry, = db.execute("select entry from batches where name=?", (batch,)).fetchone()
        rows = [json.loads(x) for x, in db.execute("select params from jobs where batch=? order by id", (batch,))]
    return entry, [p for p in rows if (p.get("options") or {}).get("sight")]


def like(batch, name, index, gloss=0., bulk=0.):
    """The job of a stored list for one request with sight. Of two arms beside each other the one that candidate 8 plays: with bins, without near; and with nearer, because without it these requests have no plan."""
    entry, rows = stored(batch)
    some = [p for p in rows if (p["set"], p["index"]) == (name, index) and p.get("gloss", 0.) == gloss and (p["options"]["sight"] if isinstance(p["options"]["sight"], dict) else {}).get("bulk", 0.) == bulk]
    want = {"r8-near": lambda p: "near" not in json.dumps(p["planner"].get("force")), "r8-bins": lambda p: bool(p["planner"].get("pace")), "r8-nearer": lambda p: bool(p["planner"].get("nearer"))}
    some = [p for p in some if want.get(batch.removesuffix("-again"), lambda p: True)(p)]
    if len(some) != 1:
        raise ValueError(f"{len(some)} jobs of {batch} for {name} {index}")
    return dict(some[0], entry=entry)


def jobs(*groups):
    groups = groups or ("drawn", "simple", "variants")
    out = []
    if "drawn" in groups:
        out += [dict(like("p3r-drawn", *x[1:]), conditions=THREE, keep=dict(robot="drawn", stored="p3r-drawn", why="dev150")) for x in drawn()]
    if "simple" in groups:
        out += [dict(like(batch, name, i), conditions=SIX, keep=dict(robot="simple", stored=batch, why=why)) for _, name, i, batch, why in TROUBLE + PLAIN]
    if "variants" in groups:
        for _, name, i, batch, why in strange():
            for word, given in VARIANTS.items():
                p = like(batch, name, i, given.get("gloss", 0.), max(0., given.get("bulk", 0.)))
                if word == "thin":
                    p["options"] = dict(p["options"], sight=dict(p["options"]["sight"], bulk=given["bulk"]))
                out.append(dict(p, conditions=THREE, keep=dict(robot="simple", variant=word, stored=None if word == "thin" else batch, why=why)))
    return out


if __name__ == "__main__":
    what, *more = sys.argv[1:] or ["help"]
    if what == "jobs":
        for p in jobs(*more):
            print(json.dumps(p))
    elif what == "halves":
        z = halves()
        for half in ("find", "check"):
            print(half, sum(x == half for x in z.values()), ", ".join(f"{a} {b}" for (a, b), x in z.items() if x == half))
        print("variants on", strange())
    else:
        print(__doc__)
