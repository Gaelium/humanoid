"""Job lists of the judge of round 8. Everything simulated, camera, body outboard155; 22 N on round articles, 11 on dishes, 20 on cartons, and nothing can break. No request is used that nobody had run.

    python -m judge8.lists NAME         prints the jobs. ENTRY below names the entry of each list

WRITTEN BEFORE ANY OF THEM RAN (30 December 2026), after the rows of the studies had been counted again.
off         ten stored jobs of candidate 7 and round 6 from the merge of studies 13 to 17, every new switch off. DECIDES whether the merge changes anything. EXPECTED: 40 of 40 runs equal but for clocks
sight, plan, drawn, over    19 jobs of the studies once more from the merge. DECIDES whether their rows can be trusted. EXPECTED: every run equal but for clocks. The two jobs of s15-single ran before the search for an edge was repaired; wipers and hand-overs feel for no edge there
all         sight for edge, nearer, both and upward at once: the 15 requests without a plan in round 6 that one of nearer, both and upward plans, and three on which none of these acts. DECIDES whether the steps for refused requests stand
            together and beside sight, and whether both and upward press less with sight. EXPECTED of the 15: none 13 or 14, mid 12 or 13, firstbuild 10, firstbuild-high 11 or 12; delivered above 10 N 6 to 10 (12 in the single runs)
turnedjoint, turneddish     the 62 requests on which the study looked for losses (joint, dishes), once each as a first build, with the camera of the second frame turned and not moved. DECIDES whether sight still gains where the error is not
            the one that it cancels exactly. Candidate 7 without it delivers 50 of 62, with it and a moved camera 58. EXPECTED 53 to 56
turnedlost  the 25 requests of lost23 that the turned list of the study left out, as a first build. EXPECTED 12 to 15 of 25, where a moved camera gives 18 and round 6 none
level       sight for edge with the settings of press for bowls in level hands (LEVEL of study16/arms.py), on the 9 open and the used fresh7 bowls that level hands hold. DECIDES whether that part of a step that failed twice is worth naming
            in the brief. EXPECTED: the deliveries of sight give or take 1, and half as many above 10 N
near        sight for edge with 22 N on dishes that hang to one side (the step near of study 16, force.near 22): the 18 open requests on which it acts and the 6 of fresh7 that round 7 has run. nearbase is sight without it on those of them that
            the study of sight did not run. Added on 30 December after study 16 had been counted again and before a run of near with sight. DECIDES whether what slips with sight is held by near, and what it costs in presses. EXPECTED: 4 to
            8 runs won, 0 or 1 lost of 96, above 10 N give or take 3
HAND-OVERS, written on 30 December after ``off`` and ``drawn`` had been read: they were not equal. All 8 runs of the two hand-overs in them differ from the stored ones, none in its verdict. Study 13 had named a new setting of control/gentle.py
``deep``, and there was one of that name: the 3 mm that a hand sinks which was handed the article. The later line wins, so every hand-over was set down in another way with all switches off. Here it is named ``overlap``, the lists that
were still waiting were cancelled and are run again as j8b-* from the repaired commit, and tests/test_gentle.py refuses a name that is defined twice. handed is five hand-overs once more. EXPECTED: 20 of 20 runs equal but for clocks
HOVER, written on 30 December after ``all`` had been read: the spoon dev150 79, delivered in all four conditions by ``nearer`` alone and by candidate 7, was lost in all four with sight, and once03 109 at none. Where one hand feels for the table
before it goes in (under a wall unit, control/feel.py at "Enter") it stands 8 mm over it, and the second look set the height back to the believed one, so the hand met the table with 21 to 77 N. The study had one such spoon among its
controls. Repaired in control/sight.py: a look leaves alone what another part has added.
mended      those two and three more spoons after the repair. EXPECTED: the two delivered in all conditions, fresh7 352 as before
kept        48 requests that candidate 7 delivers in all four conditions (KEPT, by task and hash; 28 of them feel with one hand), so sight can only lose. DECIDES whether it loses more than one in a hundred of what is delivered today, which
            62 controls could not say, and only 2 of those felt with one hand. EXPECTED: 0 to 4 of 192 runs lost, none of them at none
beside      sight, near, nearer and both at once, after near had won 10 runs of 96 with sight and lost none: two dishes that only both plans, three that near saves, a cup that only nearer sees. DECIDES whether the four steps that are
            proposed stand together. EXPECTED: 24 of 24 runs end as with the step alone and sight, equal but for clocks and thinking time
shelves     the 14 shelves that are delivered today and that no list with sight has run, after ``kept`` had lost one of its two shelves (dev150 69, both first builds: the jaw carrier brushed the jar with 48 and 52 N for 9 ms on the way in).
            DECIDES whether sight has to leave shelves alone. EXPECTED: 0 to 3 of 28 runs lost
thin        after ``shelves`` had lost 5 of 28 runs, which no control of the study could show: 45 requests that are delivered as a first build today, five of each task of which fewer than ten had been run with sight, with the
            four steps that are proposed. DECIDES whether sight has to leave another task alone. EXPECTED: 0 to 2 of 45 lost; two of one task would name it
bins        after the presses had been put together: with sight about 94 and 100 delivered runs above 10 N are to be expected where 110 and 93 are allowed, and 24 of the 93 are bins, which sight leaves as they are. The 20 bins of once02 and
            once03 with sight and with what press2 has for bins and nothing else. press2 missed its bar on 20 requests of which 2 were bins, and neither pressed in either arm. DECIDES whether that part comes back as a step for bins
            alone, tried on fresh bins. EXPECTED: no delivery lost against sight or round 6, 24 runs above 10 N down to 2 to 8 of 80
drawnsight  sight for edge on the robot as drawn, dev150 0 to 29, none and firstbuild. DECIDES whether sight can stand in a candidate for the robot as drawn at all: the shape of that hand is another one. EXPECTED at firstbuild 1 to 3 more
            of 30 than p3l-drawn-r7, or a plain failure to find the hand
"""
import json
import sys

from plant import candidate7
from study16 import arms, lists as five
from study17 import jobs

BEST = candidate7.ARMS["r7"]
ALL = dict(jobs.PLANNER, nearer=True, both=True, upward=True)
LEVEL = dict(options=dict(jobs.OPTIONS, gentle=arms.LEVEL["options"]["gentle"]), planner=dict(jobs.PLANNER, **arms.LEVEL["planner"]))
NEAR = dict(jobs.PLANNER, force=dict(jobs.PLANNER["force"], near=22))
ENTRY = dict(near="study17.sight:one", nearbase="study17.sight:one", off="score.run:one", sight="study17.sight:one", plan="score.run:one", drawn="bodies.trial:one", over="study13.trace:one", all="study17.sight:one", turnedjoint="study17.sight:one", turneddish="study17.sight:one",
             turnedlost="study17.sight:one", level="study17.sight:one", drawnsight="judge8.drawn:one")
AGAIN = dict(sight=[("p3o-s17-lost23", "once02", 6), ("p3o-s17-lost23", "once03", 11), ("p3o-s17-lost23", "once03", 138), ("p3o-s17-lost01", "dev150", 47), ("p3o-s17-lost01", "once01", 1), ("p3o-s17-dishes", "fresh7", 3),
                    ("p3o-s17-joint", "fresh7", 174), ("p3o-s17-turned", "once02", 87), ("p3o-s17-turned", "once03", 11)],
             plan=[("p3o-s17-nearer", "once01", 87), ("p3o-s17-nearer", "once02", 57), ("p3o-s17-nearer", "fresh7", 431), ("s16-level", "dev150", 47), ("s16-alone", "once03", 24)],
             drawn=[("s15-fix2", "dev150", 46), ("s15-fix2", "dev150", 48), ("s15-single", "fresh7", 259), ("s15-single", "fresh7", 310)],
             over=[("s13-over", "fresh7", 82)])
OFF = [("p3l-r7", "dev150", i) for i in (0, 1, 10, 16, 27, 47, 78)] + [("once02-r6", "once02", 3), ("once03-r6", "once03", 11), ("once03-r6", "once03", 24)]
OPENED = [("dev150", 79), ("dev150", 108), ("dev150", 138), ("once01", 87), ("once02", 19), ("once02", 57), ("once03", 24), ("once03", 49), ("once03", 84), ("once03", 108), ("once03", 109), ("once03", 114), ("once03", 147), ("fresh7", 421), ("fresh7", 431)]
STILL = [("dev150", 47), ("once02", 6), ("once03", 11)]
USED = [3, 17, 21, 33]          # bowls of fresh7 in level hands that round 7 has run, by study16/used.json


def stored(batch, name, index):
    """The parameters of a finished job, as they were."""
    from simq import store
    text = lambda x: json.dumps(x, sort_keys=True)
    out = {text(x["params"]): x["params"] for x in store.results(batch) if (x["params"]["set"], x["params"]["index"]) == (name, index)}
    if batch.startswith("once"):                # the claim ran four controllers there
        out = {k: p for k, p in out.items() if p["controller"] == "camera" and p.get("planner") == json.loads(text(candidate7.ARMS["r6"]["planner"]))}
    return [dict({k: v for k, v in p.items() if k != "claim"}) for p in out.values()]


def again(name):
    return [p for x in AGAIN[name] for p in stored(*x)]


def level():
    return [jobs.job(n, i, **LEVEL) for n, i in [*five.level(), *(("fresh7", i) for i in USED)]]


def near():
    return [k for k, on in five.acts().items() if "near" in on] + [("fresh7", r["index"]) for r in json.loads((five.ACTS.parent / "used.json").read_text()) if "near" in r["acts"]]


def ran():
    """What the study of sight has run in four conditions."""
    return {(p["set"], p["index"]) for name in ("lost23", "lost01", "joint", "dishes") for p in jobs.LISTS[name]()}


def turned(these):
    return [dict(p, conditions=["firstbuild"], world=dict(turned=True)) for p in these]


def kept():
    """Delivered in all four conditions by candidate 7, or by round 6 where that has not run yet, by task and hash: every one is a delivery that sight can only lose."""
    import hashlib
    from simq import store
    out = {}
    for batch, sets in (("p3l-r7", None), ("p3j-r6", ("dev150", "once01")), ("once02-r6", ("once02",)), ("once03-r6", ("once03",))):
        for x in store.results(batch):
            p, runs = x["params"], (x.get("record") or {}).get("runs") or []
            if p["controller"] == "camera" and (p.get("planner") or {}).get("unfold") and (sets is None or p["set"] in sets) and len(runs) == 4:
                out.setdefault((p["set"], p["index"]), (runs[0]["request"]["task"], all(r["delivered_with_touch"] for r in runs), bool(((runs[0]["metrics"].get("controller") or {}).get("feel") or {}).get("on"))))
    todo = []
    for task, n in dict(KEPT).items():
        some = [k for k, v in out.items() if v[:2] == (task, True) and (v[2] or task not in ("spoon", "block", "scrubber"))]
        todo += sorted(some, key=lambda k: hashlib.sha256(f"judge8|{k[0]}|{k[1]}".encode()).hexdigest())[:n]
    return todo


def drawnsight():
    import bodies
    return [dict(jobs.job("dev150", i, ["none", "firstbuild"]), **bodies.DESIGNS["drawn"]) for i in range(30)]


HANDED = [("p3l-r7", "dev150", 10), ("p3l-r7", "dev150", 25), ("p3l-r7", "dev150", 40), ("p3l-r7", "once01", 10), ("s15-single", "fresh7", 310)]
KEPT = [("spoon", 16), ("block", 8), ("scrubber", 4), *((t, 2) for t in ("cup", "mug", "sink", "rack", "shelf", "drawer", "cupboard", "handoff", "palmbrush", "bin"))]
RAN = ("p3o-s17-lost23", "p3o-s17-lost01", "j8-all", "j8b-all", "j8b-near", "j8b-nearbase", "j8c-keep", "j8c-mended", "j8d-shelves", "j8d-beside")
THIN = "rack", "sink", "cup", "mug", "handoff", "drawer", "cupboard", "bin", "palmbrush"


def thin():
    """Five more of each task of THIN that are delivered today as a first build and that no list has run with sight."""
    import hashlib
    from simq import store
    out, gone = {}, {(x["params"]["set"], x["params"]["index"]) for b in RAN for x in store.results(b)}
    for batch, sets in (("p3l-r7", None), ("p3j-r6", ("dev150", "once01")), ("once02-r6", ("once02",)), ("once03-r6", ("once03",))):
        for x in store.results(batch):
            p = x["params"]
            if p["controller"] == "camera" and (p.get("planner") or {}).get("unfold") and (sets is None or p["set"] in sets):
                for r in (x.get("record") or {}).get("runs") or []:
                    if r["condition"]["name"] == "firstbuild":
                        out.setdefault((p["set"], p["index"]), (r["request"]["task"], r["delivered_with_touch"]))
    rank = lambda k: hashlib.sha256(f"judge8|{k[0]}|{k[1]}".encode()).hexdigest()
    return [k for t in THIN for k in sorted((k for k, v in out.items() if v == (t, True) and k not in gone), key=rank)[:5]]


BINS = dict(options=dict(jobs.OPTIONS, centre=dict(share=.03, rest=.01), gentle=dict(stand=8, fade=.6, follow=.001, firm=.3, edge=.3, middle=.01)), planner=dict(jobs.PLANNER, pace=dict(bin=dict(Land=1.2))))      # of press2 in plant/plan7.json what is for bins


def bins():
    from score import sets
    return [(s, r["index"]) for s in ("once02", "once03") for r in map(lambda i, s=s: sets.request(s, i), range(150)) if r["task"] == "bin"]


SHELVES = [("dev150", 39), ("dev150", 99), ("dev150", 129), ("once01", 39), ("once01", 69), ("once01", 99), ("once01", 129), ("once02", 69), ("once02", 99), ("once02", 129), ("once03", 9), ("once03", 39), ("once03", 99), ("once03", 129)]
BESIDE = [("dev150", 108), ("once03", 108), ("once03", 138), ("once02", 62), ("fresh7", 83), ("once01", 87)]
LISTS = dict(bins=lambda: [jobs.job(*k, **BINS) for k in bins()], thin=lambda: [jobs.job(*k, ["firstbuild"], planner=dict(jobs.PLANNER, nearer=True, both=True, force=dict(jobs.PLANNER["force"], near=22))) for k in thin()], shelves=lambda: [jobs.job(*k, ["firstbuild", "firstbuild-high"]) for k in SHELVES], beside=lambda: [jobs.job(*k, planner=dict(jobs.PLANNER, nearer=True, both=True, force=dict(jobs.PLANNER["force"], near=22))) for k in BESIDE], kept=lambda: [jobs.job(*k) for k in kept()], mended=lambda: [jobs.job("dev150", 79, planner=ALL), jobs.job("once03", 109, planner=ALL)] + [jobs.job(*k) for k in (("dev150", 49), ("once01", 109), ("fresh7", 352))], handed=lambda: [p for x in HANDED for p in stored(*x)], off=lambda: [p for x in OFF for p in stored(*x)], **{k: (lambda k=k: again(k)) for k in AGAIN}, all=lambda: [jobs.job(n, i, planner=ALL) for n, i in OPENED + STILL], turnedjoint=lambda: turned(jobs.joint()),
             turneddish=lambda: turned(jobs.LISTS["dishes"]()), turnedlost=lambda: turned([p for p in jobs.lost("once02", "once03") if [p["set"], p["index"]] not in jobs.TURNED]), level=level, drawnsight=drawnsight,
             near=lambda: [jobs.job(*k, planner=NEAR) for k in near()], nearbase=lambda: [jobs.job(*k) for k in near() if k not in ran()])

if __name__ == "__main__":
    for x in LISTS[sys.argv[1]]():
        print(json.dumps(x))
