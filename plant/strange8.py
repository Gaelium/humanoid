"""Round 8, step sight: does the correction switch itself off when it can't be trusted, or does it steer the hand wrong? A hand that the camera hardly sees and a hand that isn't built as its model says, on
requests that have been run before. No bar: the lead asked for the counts (orders of 30 December 2026, 16:00 UTC, L1). Simulated, camera.

    python -m plant.strange8 draw          writes plant/jobs/r8/strange.json: the 24 requests. COMMIT IT before the next line
    python -m plant.strange8 jobs          96 jobs, entry score.run:one: each request with candidate 7, with sight, and with sight and each of the two variants
    python -m plant.strange8 read BATCH [write]     delivered by arm and camera, every look that was believed or not and how far off it was, and by name what each variant wins and loses

THE RULE, written down on 30 December 2026 before the draw and before any of these jobs ran. Sets dev150, once01, once02 and once03, all tasks but shelves (they get no look), order sha256("round8|strange|SET|INDEX").
  plain   of each of the 14 tasks the first request that round 6 has a plan for: 14
  hard    of the first ten tasks that come up in this order, the first request that round 6 has a plan for and doesn't deliver as a first build, and that is not among the plain ones: 10. There a correction decides most
The stored rows of round 6 say what is planned and delivered (p3j-r6, once02-r6, once03-r6). The rows of p3l-r7 are not looked at. Because ten are drawn for having failed, the counts of the 24 are no rates.

THE ARMS, one commit. Conditions firstbuild and firstbuild-turned; candidate 7 at firstbuild alone, because without a look both cameras give the same run (plant/same8.py, turned).
  c7      candidate 7
  sight   the step sight on it, as in its trial
  gloss   the same, and the camera loses 70% of the points on the hands, every pixel by itself ("gloss": .7). A real glossy hand would rather lose patches or show wrong depths
  bulk    the same, and the model that is laid over the points is 2 mm larger than the hand on every side ("sight": {"bulk": .002}). The robot is unchanged. A hand 2 mm larger than its model is not tried

EXPECTED, written before the draw. Of 24: c7 13 to 17, sight 19 to 22 with a moved camera and 16 to 20 with a turned one. gloss as sight, give or take 2, with more looks refused at Reach and nearly none at Enter. bulk 0 to 3 fewer than
sight, more with the turned camera: its looks are off by 4 to 5 mm and nothing in the fit shows it, so it is believed. Then the switch works for points that lack and not for a shape that is wrong.

HOW A LOOK IS JUDGED. off: what it found less what it should have found, by the record (plant/frames.py, true). WRONG: believed and off by more than 4 mm. The true value holds at the article: a turned camera shows the hand less far
off than that, so a part of its error is the camera's. worse: a hand that goes in with more error than it would have had without any look.
"""
from collections import Counter
import hashlib
import json
import sys

from . import candidate7, trial8, unused
from .same8 import task

SETS = "dev150", "once01", "once02", "once03"
PLAIN, HARD = 14, 10
FILE = unused.OUT / "strange.json"
WRONG = 4.          # mm
BOTH = "firstbuild", "firstbuild-turned"


def arms():
    """{name: (what a job of score.run:one gets, conditions)}"""
    base, step = (json.loads(json.dumps(trial8.arm(x))) for x in ([], ["sight"]))
    thick = dict(step, options=dict(step["options"], sight=dict(step["options"]["sight"], bulk=.002)))
    return dict(c7=(base, BOTH[:1]), sight=(step, BOTH), gloss=(dict(step, gloss=.7), BOTH), bulk=(thick, BOTH))


def draw():
    if FILE.exists():
        raise ValueError(f"{FILE.name} is there already: one draw")
    old, plain, hard = candidate7.stored(), {}, {}
    order = sorted(((name, i) for name in SETS for i in range(150)), key=lambda k: hashlib.sha256(f"round8|strange|{k[0]}|{k[1]}".encode()).hexdigest())
    order = [k for k in order if task(k) != "shelf" and not old[(*k, "firstbuild")]["refusal"]]
    for k in order:
        plain.setdefault(task(k), k)
    for k in order:
        if len(hard) < HARD and k not in plain.values() and not old[(*k, "firstbuild")]["ok"]:
            hard.setdefault(task(k), k)
    if (len(plain), len(hard)) != (PLAIN, HARD):
        raise ValueError(f"{len(plain)} plain and {len(hard)} hard ones")
    unused.OUT.mkdir(parents=True, exist_ok=True)
    trial8.save("strange", dict(about="Used requests of the open sets, by the rule of plant/strange8.py", plain=[list(k) for k in plain.values()], hard=[list(k) for k in hard.values()]))
    print({k: [f"{task(x)} {x[0]} {x[1]}" for x in v.values()] for k, v in (("plain", plain), ("hard", hard))})


def jobs():
    z = json.loads(FILE.read_text())
    for name, index in z["plain"] + z["hard"]:
        for given, conditions in arms().values():
            yield dict(set=name, index=index, controller="camera", conditions=list(conditions), contacts="all", **given)


def looks(r):
    """[dict(at, hand, used, off: mm, true: mm that it should have found, why: what refused it)] of a run, in order. off is None where no hand was found or no frame came."""
    from control.sight import Settings
    out, true, place, was, first, s = [], r["metrics"].get("sight") or [], -1, None, {}, Settings()
    size = lambda x: sum(v * v for v in x) ** .5
    for k in ((r["metrics"].get("controller") or {}).get("sight") or {}).get("looks") or ():
        place, was = place + ((k["at"], k.get("hand")) in [(x["at"], x["hand"]) for x in out if x["place"] == place] or k["at"] != was), k["at"]
        z = dict(at=k["at"], hand=k.get("hand"), place=place, used=bool(k.get("used")), off=None, true=None, why=k.get("why"))
        if place < len(true) and k.get("hand"):
            z["true"] = size(true[place]["true_mm"][k["hand"]])
            if "off_mm" in k:
                z["off"] = size([x - y for x, y in zip(k["off_mm"], true[place]["true_mm"][k["hand"]])])
        if not z["used"] and not z["why"]:
            z["why"] = "too few points" if k.get("points", 0) < s.points else "fits badly" if k["rest_mm"] > 1e3 * s.rest else "seen flat on" if k["firm"] < s.firm else "too large" if size(k["off_mm"]) > 1e3 * s.most else "differs from the first"
        if z["used"]:
            first.setdefault(k["hand"], k["off_mm"])
        out.append(z)
    return out


def goes(r):
    """{hand: (mm of error with which it goes in, mm without any look)} at the last stop of a run, for the hands that were moved. A hand that only the other one's look has moved is among them (control/sight.py)."""
    trim, true = ((r["metrics"].get("controller") or {}).get("sight") or {}).get("trim_mm") or {}, r["metrics"].get("sight") or []
    size = lambda x: sum(v * v for v in x) ** .5
    return {k: (size([x + y for x, y in zip(v, true[-1]["true_mm"][k])]), size(true[-1]["true_mm"][k])) for k, v in trim.items()} if true else {}


def rows(batch):
    from simq import store
    want, got = {json.dumps(p, sort_keys=True): p for p in map(lambda p: json.loads(json.dumps(p)), jobs())}, {}
    for x in store.results(batch):
        got[json.dumps(x["params"], sort_keys=True)] = x
    if got.keys() != want.keys() or any(x["status"] != "done" for x in got.values()):
        raise ValueError(f"{batch}: {len(got.keys() & want.keys())} of {len(want)} jobs have a line, {len(got.keys() - want.keys())} don't belong here, not done: {[(x['params']['set'], x['params']['index'], x['status']) for x in got.values() if x['status'] != 'done']}")
    out = {}
    for t, p in want.items():
        name = next(k for k, (given, _) in arms().items() if all(p.get(x) == given.get(x) for x in ("options", "planner", "gloss")))
        for r in got[t]["record"]["runs"]:
            out[name, p["set"], p["index"], r["condition"]["name"]] = r
    return out, {x["commit"] for x in got.values()}


def read(batch, write=None):
    z, (all_, commits) = json.loads(FILE.read_text()), rows(batch)
    keys, hard, out = [tuple(k) for k in z["plain"] + z["hard"]], {tuple(k) for k in z["hard"]}, {}
    ok = lambda arm, k, c: bool(all_[(arm, *k, BOTH[0] if arm == "c7" else c)]["delivered_with_touch"])
    cause = lambda arm, k, c: all_[(arm, *k, c)]["refusal"] or all_[(arm, *k, c)]["cause"]
    print(trial8.PLAN["said"], trial8.PLAN["beside"], sep="\n")
    print(f"{batch}, commit {', '.join(sorted(commits))}: {len(keys)} used requests, {len(hard)} of them drawn because round 6 fails there as a first build")
    for c in BOTH:
        for arm in arms():
            some = {k: looks(all_[(arm, *k, c)]) for k in keys} if arm != "c7" else {}
            every = [x for v in some.values() for x in v]
            believed = [x for x in every if x["used"]]
            hands = {(*k, h): v for k in some for h, v in goes(all_[(arm, *k, c)]).items()}
            worse = [(k, v) for k, v in hands.items() if v[0] > v[1]]
            wrong = [(k, x) for k, v in some.items() for x in v if x["used"] and x["off"] > WRONG]
            n = dict(delivered=sum(ok(arm, k, c) for k in keys), plain=sum(ok(arm, k, c) for k in keys if k not in hard), hard=sum(ok(arm, k, c) for k in hard), of=[len(keys), len(keys) - len(hard), len(hard)])
            print(f"{c}, {arm}: with touch {n['delivered']} of {len(keys)} (plain {n['plain']} of {n['of'][1]}, hard {n['hard']} of {n['of'][2]})")
            if arm != "c7":
                off = sorted(x["off"] for x in believed)
                n.update(looks=len(every), believed=len(believed), refused=dict(Counter(x["why"] for x in every if not x["used"])), wrong=len(wrong), middle_mm=round(off[len(off) // 2], 1), most_mm=round(off[-1], 1),
                         runs_with_wrong=len({k for k, _ in wrong}), of_these_delivered=sum(ok(arm, k, c) for k in {k for k, _ in wrong}), hands=len(hands), worse=[[task(k[:2]), *k, round(v[0], 1), round(v[1], 1)] for k, v in worse], in_wrong=sum(a > WRONG for a, _ in hands.values()),
                         blind=[f"{task(k)} {k[0]} {k[1]}" for k in keys if some[k] and not any(x["used"] for x in some[k])], refused_off_mm=sorted(round(x["off"], 1) for x in every if not x["used"] and x["off"] is not None),
                         won=[[task(k), *k] for k in keys if ok(arm, k, c) and not ok("sight", k, c)], lost=[[task(k), *k, cause(arm, k, c)] for k in keys if ok("sight", k, c) and not ok(arm, k, c)],
                         over_c7=dict(won=[[task(k), *k] for k in keys if ok(arm, k, c) and not ok("c7", k, c)], lost=[[task(k), *k, cause(arm, k, c)] for k in keys if ok("c7", k, c) and not ok(arm, k, c)]))
                print(f"  looks believed {n['believed']} of {n['looks']}, off by {n['middle_mm']} mm in the middle and {n['most_mm']} at most; refused: {n['refused']}, these were off by {n['refused_off_mm']} mm")
                print(f"  BELIEVED AND WRONG by more than {WRONG:g} mm: {n['wrong']} of {n['believed']} looks, in {n['runs_with_wrong']} runs of which {n['of_these_delivered']} are delivered; hands that go in so: {n['in_wrong']} of {n['hands']}; with more error than without a look: {len(worse)} {n['worse'] or ''}. "
                      f"Runs in which no look was believed: {n['blind'] or 'none'}")
                print(f"  against candidate 7 won {n['over_c7']['won']}, lost {n['over_c7']['lost']}" + (f"; against sight won {n['won']}, lost {n['lost']}" if arm != "sight" else ""))
                for k, x in wrong:
                    print(f"    {task(k)} {k[0]} {k[1]}, {x['at']}, hand {x['hand']}: off by {x['off']:.1f} mm where {x['true']:.1f} were to be found, {'delivered' if ok(arm, k, c) else cause(arm, k, c)}")
            out[f"{c} {arm}"] = n
    if write:
        if "counts" in z:
            raise ValueError("The outcome is written already")
        trial8.save("strange", dict(z, batch=batch, commit=sorted(commits), counts=out))


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    if what == "jobs":
        for p in jobs():
            print(json.dumps(p))
    elif what in ("draw", "read"):
        dict(draw=draw, read=read)[what](*given)
    else:
        print(__doc__)
