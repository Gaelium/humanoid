"""The lists of study 14 and how they are read. Everything simulated, camera, body outboard155, the four open sets. The jaws of round 6 squeeze round articles with 22 N, dishes with 11 and cartons with 16; those of
the original controller squeeze with its own force. Nothing can break in the simulation.

    python -m study14.lists sample          24 jobs, entry study14.trace:one: round 6 and the original controller on 60 requests, firstbuild and firstbuild-high, where the stored rows don't answer already
    python -m study14.lists detector        24 jobs, same entry: round 6 on 12 bowls and 12 plates with the collision detector libccd in the whole run, four conditions. A study, never a score
    python -m study14.lists read sample|detector BATCH
    python -m plant.same7 jobs              30 stored jobs with the scales off, entry score.run:one; python -m plant.same7 check BATCH holds every field against the stored rows

THE RULE, written down on 29 December 2026 before any of these jobs ran. Sample: of each of the 15 tasks the 4 requests of the 600 with the smallest sha256("study14|SET|INDEX"). Detector: of bowls and plates the 12
with the smallest sha256("study14 detector|SET|INDEX"). Neither asks for a plan or a result.

THE SECOND FIGURE is the one of score/press.py, THE SCALES, fixed in the same commit, before its value was known for any run of a controller. A delivered run above 10 N by the press falls into one of three classes:
    turned   scales under each support never show 10 N at any single step: the press is above 10 N only because a normal was turned round
    bump     they do at some step, but not over 10 ms
    push     they do over 10 ms
10 N is the limit of the press. The scales have none; the classes use it only to say what the count is made of.

WHY 24 JOBS AND NOT 120, changed on 30 December 2026 before any job of this study had started, to spare the queue six hours. All 240 runs of the sample are stored, with their press, and the scales can't show more than
the press: a sum of vectors is not longer than its parts together, and a mean not higher than its highest step. So a run whose stored press is 10 N or less needs no second look. The list has the side and
request of every delivered run above 10 N (15 of the 120), and every bowl and plate of the sample on both sides whatever it pressed (9 more), so that how often a normal is turned is not read from
chosen runs alone. The 120 jobs, p3o-sample14, were cancelled with none started.

EXPECTED, written with the rule, before the stored rows of the sample were read. Sample: about 100 of the 120 runs of round 6 delivered, 8 to 16 of them above 10 N, a third to a half of these turned. The original controller: 50 to 65 delivered, 8 to 16 above 10 N, fewer
of them turned, because it sets things down harder. Every run ends in the state of its stored row. Detector: no turned normal at all, about as many deliveries as stored, and a third to a half fewer runs above 10 N.
"""
import hashlib
import json
import sys

from robot.home_layout import FULL
from plant import candidate, candidate6
from score import press, verdict

SETS = "dev150", "once01", "once02", "once03"
SIDES = {"round 6": dict(options=candidate.OPTIONS, planner=candidate6.PLANNER["camera"]), "original": {}}
CONDITIONS = "firstbuild", "firstbuild-high"
STORED = {"round 6": dict(dev150="p3j-r6", once01="p3j-r6", once02="once02-r6", once03="once03-r6"), "original": dict(dev150="base04", once01="once01-r4", once02="once02-r6", once03="once03-r6")}


def drawn(word, tasks, count):
    out = []
    for task in tasks:
        pool = [(name, i) for name in SETS for i in range(150) if FULL[i % len(FULL)] == task]
        out += sorted(pool, key=lambda k: hashlib.sha256(f"{word}|{k[0]}|{k[1]}".encode()).hexdigest())[:count]
    return out


def job(side, name, index, **more):
    return dict(set=name, index=index, controller="camera", conditions=list(CONDITIONS), contacts="all", scale=True, **SIDES[side], **more)


def sample():
    keys = [(side, *k) for k in drawn("study14", FULL, 4) for side in SIDES]
    old = stored({(*k, c) for k in keys for c in CONDITIONS})
    hard = {k[:3] for k, r in old.items() if r["delivered_with_touch"] and (verdict.press_N(r) or 0.) > verdict.PRESS_N}
    return [job(*k) for k in keys if k in hard or FULL[k[2] % len(FULL)] in ("bowl", "plate")]


def detector():
    return [dict(job("round 6", *k), conditions=candidate.CONDITIONS, old=True, study=True) for k in drawn("study14 detector", ("bowl", "plate"), 12)]


def side_of(p):
    return next((s for s, x in SIDES.items() if (p.get("options") or {}) == x.get("options", {}) and (p.get("planner") or {}) == x.get("planner", {})), None)


def runs(batch, want=None):
    """{(side, set, index, condition): run}, read line by line, because these files are large."""
    from simq import store
    out = {}
    with open(store.HOME / "results" / f"{batch}.jsonl") as f:
        for x in map(json.loads, f):
            p = x["params"]
            side = side_of(json.loads(json.dumps(p))) if p["controller"] == "camera" else None
            if side and (want is None or (side, p["set"], p["index"]) in want):
                if x["status"] != "done":
                    print("NO RESULT", side, p["set"], p["index"], x["status"])
                    continue
                for r in x["record"]["runs"]:
                    out[side, p["set"], p["index"], r["condition"]["name"]] = r
    return out


def stored(keys):
    want, out = {k[:3] for k in keys}, {}
    for batch in dict.fromkeys(STORED[s][name] for s, name, _ in want):
        out.update({k: r for k, r in runs(batch, {k for k in want if STORED[k[0]][k[1]] == batch}).items() if k in keys})
    return out


def step(r, way, span=0):
    """The highest value of one of the ways of study14/trace.py, without the phases that are work, at one step or as a mean over 1, 5 or 10 ms (span 1, 2, 3)."""
    return max((v[way][span] for k, v in (r.get("look") or {}).get("most", {}).items() if not k.startswith("work")), default=0.)


def sort(r):
    if not r["delivered_with_touch"] or (verdict.press_N(r) or 0.) <= verdict.PRESS_N:
        return None
    return "push" if r["metrics"]["press"]["scale"]["N"] > verdict.PRESS_N else "bump" if step(r, "piece") > verdict.PRESS_N else "turned"


def quarters(x):
    x = sorted(x)
    return " / ".join(f"{x[round(q * (len(x) - 1))]:.1f}" for q in (.25, .5, .75, .9, 1.)) if x else "-"


def same(new, old):
    """Every field of the stored row against the new one, but for the clock and the place in the job. Rows from before 26 December lack some fields of today: those are named."""
    from plant import same7
    gone, bad, alone = same7.CLOCK | same7.NUMBER | {"metrics.order"}, 0, set()
    for k in sorted(new):
        if k not in old:
            print("NOT STORED", *k)
            continue
        a, b = same7.leaves(old[k]), same7.leaves(new[k])
        alone.update(x.split(".")[0] if x.startswith("look") else ".".join(x.split(".")[:3]) for x in a.keys() ^ b.keys() if x not in gone)
        odd = sorted(x for x in a.keys() & b.keys() if x not in gone and a[x] != b[x])
        bad += bool(odd)
        if odd:
            print("DIFFERS", *k, "final state equal" if old[k]["hashes"].get("final") == new[k]["hashes"].get("final") else "ANOTHER END", "; ".join(f"{x} {a[x]!r} -> {b[x]!r}"[:140] for x in odd[:4]))
    print(f"{sum(k in old for k in new) - bad} of {len(new)} runs equal to the stored ones in every field that both have. Fields that only one side has: {', '.join(sorted(alone)) or 'none'}")


def read_sample(batch):
    new = runs(batch)
    old = stored({(side, *k, c) for k in drawn("study14", FULL, 4) for side in SIDES for c in CONDITIONS})
    same(new, old)
    for s in SIDES:
        for c in (*CONDITIONS, None):
            mine = {k: new.get(k, r) for k, r in old.items() if k[0] == s and c in (None, k[3])}
            loose = {k: r for k, r in mine.items() if r["delivered_with_touch"] and "peak_N" in r["metrics"]["press"]}
            ok = [r for k, r in loose.items() if k in new]
            kinds = [sort(r) for r in ok]
            hard, lack = sum((verdict.press_N(r) or 0.) > 10. for r in loose.values()), sum((verdict.press_N(r) or 0.) > 10. for k, r in loose.items() if k not in new)
            print(f"\n{s}, {c or 'both'}: {sum(r['delivered_with_touch'] for r in mine.values())} of {len(mine)} delivered with touch, {len(loose)} of them with a loose article, {len(ok)} of these run again. Press above 10 N {hard}: "
                  + ", ".join(f"{x} {kinds.count(x)}" for x in ("turned", "bump", "push")) + f" (not run again: {lack}). Scales above 10 N {sum(r['metrics']['press']['scale']['N'] > 10. for r in ok)}"
                  f". push_N above 10 N {sum(r['metrics']['press']['push_N'] > 10. for r in loose.values())}")
            print(f"  those run again, quarters, 90% and highest, N: press {quarters([r['metrics']['press']['peak_N'] for r in ok])}; scales {quarters([r['metrics']['press']['scale']['N'] for r in ok])}; push_N {quarters([r['metrics']['press']['push_N'] for r in ok])}")
            for way in ("sum", "piece", "net"):
                print(f"  {way}: above 10 N at one step, over 1, 5 and 10 ms " + " ".join(str(sum(step(r, way, i) > 10. for r in ok)) for i in range(4)))
        for k, r in sorted(new.items()):
            if k[0] == s and sort(r):
                p = r["metrics"]["press"]
                print(f"   {sort(r):6s} {r['request']['task']} {' '.join(map(str, k[1:]))}: press {p['peak_N']} N in {p['phase']} on {p['thing']}, above 10 N {p['over_ms']} ms; one step without turned normals {step(r, 'piece'):.1f}; scales {p['scale']['N']} N in {p['scale']['phase']}; push_N {p['push_N']}")
    odd = [k for k, r in new.items() if r["executed"] and "scale" in r["metrics"]["press"] and abs(r["metrics"]["press"]["scale"]["N"] - step(r, "piece", 3)) > .3 or (r["metrics"].get("press") or {}).get("scale", {}).get("N", 0.) > (r["metrics"].get("press") or {}).get("peak_N", 0.) + .01]
    print(f"\nscales against the same mean of study14/trace.py, which does not begin anew with a part: {len(odd)} runs further off than .3 N, or above the press {odd[:6]}")
    faults(new)


def faults(new):
    """What the turned normals are, over all runs that moved."""
    looks, pairs, total, above, streaks = [r["look"] for r in new.values() if r.get("look")], {}, {}, {}, {}
    for z in looks:
        for name, out in (("steps", total), ("above", above), ("streaks", streaks)):
            for k, n in z[name].items():
                out[k] = out.get(k, 0) + n
        for y in z["pairs"]:
            q = pairs.setdefault(tuple(y["pair"]), dict(contacts=0, turned=0, steps=0, turned_steps=0, runs=0, deep=[], N=[]))
            for a in ("contacts", "turned", "steps", "turned_steps"):
                q[a] += y[a]
            q["runs"] += bool(y["turned"])
            q["deep"] += y["depth_mm"][-1:]
            q["N"] += y["N"][-1:]
    print(f"\n{len(looks)} runs that moved. Steps: {total}. Steps above 10 N: {above}")
    print(f"steps in a row with a turned normal: {dict(sorted(streaks.items(), key=lambda x: int(x[0])))}")
    for k, q in sorted(pairs.items(), key=lambda x: (-x[1]["turned"], -x[1]["contacts"])):
        if q["turned"] or q["contacts"] > 20000:
            print(f"  {' '.join(k[2:])} on {' '.join(k[:2])}: turned {q['turned']} of {q['contacts']} contacts, {q['turned_steps']} of {q['steps']} steps, in {q['runs']} runs"
                  + (f"; deepest {max(q['deep']):.3f} mm, hardest {max(q['N']):.1f} N" if q["turned"] else ""))
    z = [y["motion"] for y in looks if y["motion"]["redone"]]
    print(f"steps made once more: {sum(y['again'] for y in z)} of {sum(y['redone'] for y in z)} gave the bits of the run. A turned normal changed the speed of the article by {quarters([y['speed_mm_s'][2] for y in z if y['speed_mm_s']])} mm/s (medians of the runs), "
          f"at most {max((y['speed_mm_s'][4] for y in z if y['speed_mm_s']), default=0.):.1f} mm/s and {max((y['spin_deg_s'][4] for y in z if y['spin_deg_s']), default=0.):.1f} deg/s in one step; all of a run together "
          f"{quarters([sum(a * a for a in y['all_mm_s']) ** .5 for y in z])} mm/s")


def read_detector(batch):
    new = runs(batch)
    old = stored(set(new))
    for task in ("bowl", "plate", None):
        for c in (*candidate.CONDITIONS, None):
            keys = [k for k in new if k in old and c in (None, k[3]) and task in (None, new[k]["request"]["task"])]
            hard = lambda z: sum(z[k]["delivered_with_touch"] and (verdict.press_N(z[k]) or 0.) > 10. for k in keys)
            print(f"{task or 'all'}, {c or 'all four'}: of {len(keys)} delivered with touch {sum(old[k]['delivered_with_touch'] for k in keys)} -> {sum(new[k]['delivered_with_touch'] for k in keys)}, above 10 N {hard(old)} -> {hard(new)}")
    for k in sorted(new):
        a, b = old.get(k), new[k]
        if a and a["delivered_with_touch"] != b["delivered_with_touch"]:
            print("  ", "won " if b["delivered_with_touch"] else "LOST", b["request"]["task"], *k[1:], a["cause"], "->", b["cause"])
    print({x: [sort(r) for r in new.values()].count(x) for x in ("turned", "bump", "push")})
    faults(new)


if __name__ == "__main__":
    if sys.argv[1] == "read":
        dict(sample=read_sample, detector=read_detector)[sys.argv[2]](sys.argv[3])
    else:
        for x in dict(sample=sample, detector=detector)[sys.argv[1]]():
            print(json.dumps(x))
