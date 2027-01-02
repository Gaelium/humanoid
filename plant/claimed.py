"""The plan of evaluation of the claim of round 4 (plant/candidate.py, SAY), written before once01 was opened. It reads finished batches and runs nothing.

    python -m plant.claimed BATCH [BATCH ...] [--out FILE]

The batches together must hold the three sides of the claim (the candidate, the options of p3d-steps, the base controller without options) for both controllers on all 150 requests of
one set under the four conditions, once each, and nothing else but further conditions, which are left out. A batch with a job that is missing, failed or not finished is refused, and so is
a run of a claimed set that does not carry the claim of score/scenes/index.json. A program that broke INSIDE a finished job is a result: it counts as a failure, and the count is printed.

First come the four comparisons in the order of ORDER, each by McNemar's exact two-sided test on delivered with touch at firstbuild (score/compare.py). The first one that is not
significant at LEVEL, or that is significant the wrong way round, ends the list. What stands behind it is not claimed; its numbers stand among the secondary ones. No correction for
several comparisons is needed, because the order was fixed before the results. Then come the secondary numbers, whose p is not corrected and proves nothing, and the ASSUMED sentences.

On any other set than a claimed once set it says NO CLAIM and prints the same. On dev150:

    python -m plant.claimed p3h-r4 steps04 base04
"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

from score import compare, controllers, sets, table

from .candidate import CONDITIONS, SAY, SIDES

ORDER = ("camera", "base"), ("known", "base"), ("camera", "steps"), ("known", "steps")
MAIN, LEVEL, REQUESTS = "firstbuild", .05, 150
WORDS = dict(candidate="the candidate", steps="the options of p3d-steps", base="the base controller without options", round4="the candidate of round 4", round6="the candidate of round 6")


# --- shared with the claims of round 6 and of candidate 8, plant/claimed6.py and plant/claimed8.py -----
def side(r, sides=SIDES):
    """Which side of the claim a run belongs to, or None."""
    if (r["body"], r["hand"]) != ("outboard155", "broad"):
        return None
    return next((name for name, z in sides.items() if r["controller"] in z and r["options"] == table.options(z[r["controller"]])), None)


def load(names, sides, conditions, lost=()):
    """-> (all runs of these batches, {(side, controller): {(set, index): {condition: run}}}, {who: number of runs that belong to no side}). ValueError when a job is not finished or
    left no result. ``conditions``: {controller: names}. Runs of a side under further ones are in the first alone. ``lost``: jobs (score.sets.print_of) that may lack a result, because the
    claim has a rule for them. That of round 4 has none here."""
    if left := table.unfinished(names):
        raise ValueError(f"{left} jobs of {', '.join(names)} are not finished")
    runs, bad = table.load(names)
    if bad := [x for x in bad if sets.print_of(x["params"]) not in lost]:
        raise ValueError(f"{len(bad)} jobs left no result, the first: {bad[0]['status']}, {json.dumps(bad[0]['params'])}. Run them again (python -m simq retry), then ask again")
    found, other = defaultdict(lambda: defaultdict(dict)), Counter()
    for r in runs:
        if (name := side(r, sides)) is None:
            other[table.who(r)] += 1
        elif r["condition"]["name"] in conditions[r["controller"]]:
            found[name, r["controller"]][r["request"]["set"], r["request"]["index"]][r["condition"]["name"]] = r
    return runs, found, other


def honest(runs, other):
    """ValueError for runs of no side, and for planners that could read what is hidden."""
    if other:
        raise ValueError("Not a side of the claim: " + "; ".join(f"{n} runs of {who}" for who, n in other.items()))
    if any(r["metrics"].get("closed") == controllers.HERE for r in runs):
        raise ValueError(f"Some planners ran beside what is hidden ({controllers.HERE}). Such runs are no results")


def claimed(name, runs, say=SAY):
    """The entry of a set that was opened for this claim, or None for a set that is open to everybody. ValueError when the runs are not those of the claim."""
    z = sets.listed().get(name, {})
    if "claim" not in z:
        if z.get("kind") == "once":
            raise ValueError(f"score/scenes/index.json names no claim on {name}: take the checkout in which the claim was committed")
        return None
    if z.get("say", say) != say:
        raise ValueError(f"{name} was opened for another claim: {z['say']}")
    if wrong := sum(r["request"].get("claim") != z["claim"] or z.get("commit", r["commit"]) != r["commit"] for r in runs):
        raise ValueError(f"{wrong} of {len(runs)} runs don't carry claim {z['claim']} or are not from its commit")
    return z


def test(found, who, other, condition=MAIN, **more):
    """The other side against the candidate, on the same requests with the same hidden errors"""
    z = compare.pair(found[other, who], found["candidate", who], condition, **more)
    if z["rule"] != compare.RULES[-1]:
        raise ValueError(f"Some runs lack what the rules of today ask for, so {who} against {WORDS[other]} would be judged by older ones ({z['rule']})")
    return z


def by_task(z):
    return "-" if not z["tasks95"] else "{:.0f}-{:.0f}%".format(*(100 * x for x in z["tasks95"]))


def numbers(z):
    low, high = z["tasks95_points"] or (float("nan"),) * 2
    return (f"{z['a']} -> {z['b']} of {z['n']}, won {z['gains']}, lost {z['losses']}, p = {z['p']:.2g}; {100 * (z['b'] - z['a']) / z['n']:+.1f} points, "
            f"95% by request {z['ci95_points'][0]:+.1f} to {z['ci95_points'][1]:+.1f}, by task {low:+.1f} to {high:+.1f}")


def in_order(all_, head, names=lambda n, z: f"won {z['gained']}, lost {z['lost']}"):
    """The rule of the fixed order. ``all_``: {number: comparison}, ``head``: number -> its title. -> (lines, [the numbers of those that stand])"""
    out, stands, open_ = [], [], True
    for n, z in all_.items():
        if not open_:
            out.append(head(n) + "NOT CLAIMED, because the list ended above. Its numbers stand below")
            continue
        better = z["gains"] > z["losses"]
        open_ = z["p"] < LEVEL and better
        stands += [n] * open_
        out += [head(n) + numbers(z), f"    {names(n, z)}",
                "    significant at the 5 percent level, the candidate delivers more" if open_ else f"    {'significant, but the candidate delivers LESS' if z['p'] < LEVEL else 'NOT SIGNIFICANT'}: THE LIST ENDS HERE"]
    return out, stands


def counts(found):
    """{(side, controller, condition, rooms): row of score.table}"""
    return {(name, who, z["condition"], z["rooms"]): z for (name, who), rs in found.items() for z in table.summary([r for x in rs.values() for r in x.values()])}


def heading(n):
    return f"{'of ' + str(n):8s}{'':18s}{'':11s}{'with touch':>10s}  {'95%':10s}{'by task':10s}{'gentle':>7s}{'delivered':>10s}{'strict':>7s}{'refused':>8s}   familiar  unfamiliar"


def line(rows, name, who, c):
    z, one, two = (rows[name, who, c, rooms] for rooms in ("all", "familiar", "unfamiliar"))
    low, high = (100 * x for x in z["wilson95"])
    return (f"{who:8s}{c:18s}{name:11s}{z['with_touch']:10d}  {f'{low:.0f}-{high:.0f}%':10s}{by_task(z):10s}{z['gentle']:7d}{z['delivered']:10d}{z['strict']:7d}{z['n'] - z['ran']:8d}"
            f"   {one['with_touch']:3d}/{one['n']:<6d}{two['with_touch']:3d}/{two['n']}")


# --- the claim of round 4 -----------------------------------------------------------------------------
def gather(names):
    """-> ({(side, controller): {(set, index): {condition: run}}}, name of the set), or ValueError with the reason why these batches can't be read by the claim"""
    runs, found, other = load(names, SIDES, dict.fromkeys(("camera", "known"), CONDITIONS))
    honest(runs, other)
    kinds = sorted({r["request"]["set"] for r in runs})
    if len(kinds) != 1:
        raise ValueError(f"The claim is about one set, and these are {len(kinds)}: {', '.join(kinds) or 'none'}")
    lost = [f"{len(gone)} of {REQUESTS} requests of {name}, {who}, {c}" for name in SIDES for who in SIDES[name] for c in CONDITIONS
            if (gone := [i for i in range(REQUESTS) if c not in found[name, who].get((kinds[0], i), ())])]
    if lost or any(len(z) != REQUESTS for z in found.values()):
        raise ValueError("Not complete. Missing: " + ("; ".join(lost) or "nothing, but there are requests beyond the set"))
    claimed(kinds[0], runs)
    return found, kinds[0]


def evaluate(found):
    """-> (lines, [the comparisons that stand, by number], {number: comparison})"""
    all_ = {n: test(found, who, other) for n, (who, other) in enumerate(ORDER, 1)}
    out, stands = in_order(all_, lambda n: f"({n}) {ORDER[n - 1][0]}, the candidate against {WORDS[ORDER[n - 1][1]]}: ")
    return out, stands, all_


def secondary(found, all_, stands):
    out = [f"({n}) {ORDER[n - 1][0]}, {MAIN}, against {WORDS[ORDER[n - 1][1]]}, not claimed: {numbers(z)}" for n, z in all_.items() if n not in stands]
    for who, other in ORDER:
        out += ["", f"{who}, the candidate against {WORDS[other]}"]
        for text, more in ((c, dict(condition=c)) for c in CONDITIONS if c != MAIN):
            out.append(f"  {text:28s}{numbers(test(found, who, other, **more))}")
        for c in CONDITIONS:
            out.append(f"  {'gentle, ' + c:28s}{numbers(test(found, who, other, c, by='gentle'))}")
        for rooms in ("familiar", "unfamiliar"):
            out.append(f"  {MAIN + ', ' + rooms:28s}{numbers(test(found, who, other, rooms=rooms))}")
    rows = counts(found)
    out += ["", heading(REQUESTS), *(line(rows, name, who, c) for who in ("camera", "known") for c in CONDITIONS for name in SIDES)]
    out += ["", "delivered with touch by task, candidate/p3d-steps/base", f"{'':12s}" + "".join(f"{who[:3]} {c}".rjust(20) for who in ("camera", "known") for c in CONDITIONS)]
    for task, n in ((t, z["n"]) for t, z in rows["candidate", "camera", MAIN, "all"]["tasks"].items()):
        out.append(f"{task:12s}" + "".join(("/".join(str(rows[name, who, c, "all"]["tasks"][task]["with_touch"]) for name in SIDES) + f" of {n}").rjust(20) for who in ("camera", "known") for c in CONDITIONS))
    return out


def report(names):
    """-> (text, what --out keeps)"""
    found, name = gather(names)
    runs = [r for z in found.values() for x in z.values() for r in x.values()]
    claim, broke = claimed(name, runs), sum("broke" in r["metrics"] for r in runs)
    first, stands, all_ = evaluate(found)
    mine = [r for (which, _), z in found.items() if which == "candidate" for x in z.values() for r in x.values()]
    taken = {who: table.assumed([r for r in mine if r["controller"] == who]) for who in ("camera", "known")}
    note = f"claim {claim['claim']}: {SAY}" if claim else \
        f"NO CLAIM. {name} is a development set" + (", on parts of which the switches of the candidate were tuned" if name == sets.DEV else "") + f". This only tries the plan of evaluation, and no line below may be quoted as a claim. The claim to come: {SAY}"
    head = [f"{len(runs)} simulated runs of {name} from {', '.join(names)}, commits {', '.join(sorted({(r['commit'] or '?')[:9] for r in runs}))}; {broke} programs broke and count as failures", note, ""]
    stood = f"What stands: {', '.join(f'({n})' for n in stands) or 'nothing'}" + ("" if claim else ". As a claim nothing does, because of the set")
    sure = [f"ASSUMED, {who}, the candidate: {x}" for who, xs in taken.items() for x in xs]
    text = [*head, "PRIMARY, in the fixed order", *first, stood, "", "SECONDARY, never the claim; p is not corrected for the many comparisons", *secondary(found, all_, stands), "", *sure,
            "Beside every number: simulated, a load cell in each hand, and a deliberate fingertip touch on the supporting surface up to 10 N is allowed. Delivered and strict count it as a collision."]
    return "\n".join(text), dict(simulated=True, batches=names, set=name, claim=claim and claim["claim"], say=SAY, level=LEVEL, stands=stands, comparisons=[dict(z, number=n, controller=ORDER[n - 1][0], against=ORDER[n - 1][1]) for n, z in all_.items()], assumes=taken, broke=broke)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    try:
        text, data = report(a.batches)
    except ValueError as error:
        raise SystemExit(f"REFUSED. {error}")
    print(text)
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(data, indent=1) + "\n")


if __name__ == "__main__":
    main()
