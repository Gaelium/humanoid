"""The claim of round 6 (plant/candidate6.py, camera), written before once02 and once03 were drawn: its sentence, its two job lists, and how the finished batches are read. This runs nothing and
opens nothing. Everything simulated.

    python -m plant.claimed6 say                                the claim, SAY below, for --say
    python -m plant.claimed6 jobs once02                        its list for one of the two sets, 600 jobs, also in plant/jobs/claim-r6-once02.jsonl and claim-r6-once03.jsonl
    python -m plant.claimed6 size                               the chance that comparison (2) comes out significant, see SAMPLE SIZE
    python -m plant.claimed6 read BATCH [BATCH ...] [--out FILE]     both sets together. All numbers are of 300 requests

How the lead uses it, after this is merged. FOLDER is one outside the worktree:
  1. python -m score.sets once once02, the same with once03, and commit score/scenes/index.json. That commit is REV, for both sets. It holds this file and the lists.
  2. mkdir -p FOLDER && test -w FOLDER, and nothing further before that has worked: score.sets claim opens the set first and writes the list afterwards, so without the folder the set is spent and there
     is no list. Then python -m score.sets claim once02 --commit REV --jobs plant/jobs/claim-r6-once02.jsonl --say "$(python -m plant.claimed6 say)" --out FOLDER/once02.jsonl, and the same with
     once03 and the same REV. This opens the two sets, once and for good. Commit score/scenes/index.json again: the reader looks there for both claims.
  3. python -m simq submit --batch once02-r6 --track pkg3 --commit REV --entry score.run:one --timeout 7200 --jobs FOLDER/once02.jsonl, and the same with once03-r6 and FOLDER/once03.jsonl.
     Without --timeout a job gets 900 s. One of once01-r4 took 906 s, and in chk-once01-pick the same job ran out of time. A retry keeps the limit of its batch.
  4. When both have finished: jobs without a result are run again once, python -m simq retry once02-r6. Then python -m plant.claimed6 read once02-r6 once03-r6. Nobody reads one set before the other,
     with no tool, score.table included: that would be a look at half of the claim. Until then nobody changes plant/ or score/: the reader refuses if they are not those of REV.
Whoever checks the claim submits the two claimed lists again under other names, with the same --timeout, and reads those the same way.

RULES FOR WHAT GOES WRONG, written before the sets were drawn:
  1. A job that has no result after one retry counts against the candidate, as in the lead's order of 26 December 2026 for once01. If it is the candidate's of round 6, it is not delivered. If it belongs
     to base or to the candidate of round 4, with known as well, it is delivered. Both hold for each of its conditions and in every column. Its first two tries decide: what a third one finds changes
     nothing. A job that was tried only once is refused. Every job that was tried more than once is named.
  2. A planner, controller or simulator that breaks INSIDE a finished job is a result and a failure of its side, whichever that is, as in every table of score.table and as for once01. On the other
     side that helps the candidate. So they are counted by side and named, and if one of base or round 4 broke with the camera, the three comparisons are printed once more as if it had delivered.
  3. The claim is read from once02-r6 and once03-r6. Other batches of the claimed jobs are a rerun, and the text says so.

WHAT IS REFUSED: a job that is missing or not finished, or left no result and was not run again; a request or a condition that is missing; one set without the other; a run that belongs to no side; a set
without a claim, or that was opened for another sentence, or with another list than ``jobs`` gives; a run without the number of that claim or from another commit; two sets that were opened for two commits;
code of plant/ or score/ that is not that of the claimed commit.

WHAT IS PRINTED: the three comparisons in the order of ORDER up to the first that does not come out, the targets of the brief, and then the secondary numbers, whose p is not corrected for their number
and proves nothing. "By task" draws whole tasks again, each with its 20 requests from both sets (score/compare.py). "Gentle" is delivered with touch AND no press above 10 N. The code is that of the
claim before, plant/claimed.py, wherever the two do the same.

On two development sets it says NO CLAIM and prints the same. What is no side of the claim is left out there and counted. The trial of this plan, on the sets on which the steps were found:

    python -m plant.claimed6 read p3j-r6 p3h-r4 once01-r4 base04        four minutes

SAMPLE SIZE. (1) is sure to come out, so the claim hangs on (2). The exact chance that its test is significant (score.compare.power), if of 100 requests 1 is lost and so many are won, every request
like every other:
    won of 100                        3      4      5      6      7      8
    more delivered of 100             2      3      4      5      6      7
    significant, 300 requests      0.31   0.58   0.79   0.91   0.97   0.99
    significant, 150 requests      0.10   0.23   0.40   0.56   0.70   0.81
The new candidate is expected to deliver 7 to 9 more of 150 as a first build than that of round 4, 5 or 6 more of 100. That comes out in about 9 of 10 claims with 300 requests, and in 5 to 7 of 10
with 150: hence two sets. That is an estimate: of the 23 requests that the new candidate won there on the two development sets 19 are of once01, whose failures led to the steps. With 300 requests, 7 to 9 more
of 150 come out in 75 to 90 of 100 claims if 2 of 100 are lost and not 1, and 4 more of 150 with 1 of 100 lost in 49 of 100. Not significant does not mean no gain.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import subprocess
import sys

from score import compare, sets, table

from . import candidate, candidate6, claimed
from .claimed import LEVEL, WORDS, numbers, test

SETS, REQUESTS = ("once02", "once03"), 150              # of each
CONDITIONS = dict(camera=candidate.CONDITIONS, known=["mid", "firstbuild"])
SIDES = dict(candidate=dict(camera=dict(planner=candidate6.PLANNER["camera"], options=candidate.OPTIONS)),
             round4=candidate.SIDES["candidate"], base=dict(camera=candidate.SIDES["base"]["camera"]))
ORDER = ("firstbuild", "base"), ("firstbuild", "round4"), ("mid", "round4")
TARGETS = dict(mid=.90, firstbuild=.75)                 # of the brief: 270 and 225 of 300
NEW = "the candidate of round 6"
BATCHES = "once02-r6", "once03-r6"                      # what the claim is read from
CODE = "plant/*.py", "score/*.py", "fable/compare.py", "fable/report.py"       # what a reading is made with. The number of a claim holds its sentence, list and commit, but not ORDER, LEVEL or TARGETS
MORE = ()                                               # further files of that kind, in a plan that has some
OTHERS = "base and round 4"                             # whom the candidate is compared with
TOGETHER = dict.fromkeys(CONDITIONS, {"": None})        # {controller: {words: the conditions over which presses above 10 N are added up, None for all}}
HERE = sys.modules[__name__]                            # THE PLAN that the functions below go by. plant/claimed8.py hands them another one: itself, a module with the same names

# The claim, in the words of the lead, 28 December 2026
SAY = ("Sets once02 and once03 read together, 300 requests, camera controller, body outboard155, common hand broad, column delivered with touch, two-sided sign test (McNemar exact) over "
       "the 300 pairs of each comparison, level 5 percent, in this fixed order; the first comparison that is not significant, or is significant the wrong way round, ends the list, and "
       "what stands behind it is not claimed: (1) firstbuild, the candidate of round 6 against the base controller without options; (2) firstbuild, the candidate of round 6 against the "
       "candidate of round 4; (3) mid, the candidate of round 6 against the candidate of round 4. Everything else (none, firstbuild-high, gentle, that is delivered with touch and no press above 10 N, delivered, "
       "strict, by set, by room, by task, known) is reported beside it as secondary and never as the claim. The targets of the brief, 270 of 300 at mid and 225 of 300 at firstbuild, are "
       "reported as reached or missed by the count, with the 95 percent interval beside it, and are no test.")


def jobs(name):
    if name not in SETS:
        raise ValueError(f"The claim is about {' and '.join(SETS)}")
    for index in range(REQUESTS):
        for who, names in (("camera", ("base", "round4", "candidate")), ("known", ("round4",))):
            for x in names:
                yield dict(set=name, index=index, controller=who, conditions=CONDITIONS[who], contacts="all", **SIDES[x][who])


def number(name, commit, plan=HERE):
    """The number that score.sets.claim gives to this sentence, this list and this commit."""
    return f"{name}-" + hashlib.sha256("|".join([commit, plan.SAY, *map(sets.print_of, plan.jobs(name))]).encode()).hexdigest()[:12]


def size(counts=(300, 150), won=(3, 4, 5, 6, 7, 8), lost=1):
    rows = [("won of 100", won), ("more delivered of 100", [w - lost for w in won])]
    rows += [(f"significant, {n} requests", [f"{compare.power(n, (w + lost) / 100, (w - lost) / 100):.2f}" for w in won]) for n in counts]
    return [f"    {text:28s}" + "".join(f"{x:>7}" for x in xs) for text, xs in rows]


def tried(names, least=2):
    """The jobs of these batches that have at least so many result lines, each as its last line without the record, with ``ends``: how its tries ended, in order. A job that the queue put back when it was
    stopped has no line for that."""
    from simq import store
    out = {}
    for path in (Path(name) if Path(name).is_file() else store.HOME / "results" / f"{name}.jsonl" for name in names):
        with open(path if path.exists() else "/dev/null") as f:                 # a batch without a line is refused by ``load``
            for x in map(json.loads, filter(str.strip, f)):
                key = sets.print_of(x["params"])
                ends = out[key]["ends"] if key in out else []
                out[key] = dict({k: x.get(k) for k in ("params", "status", "error", "commit")}, ends=[*ends, x["status"]])
    return [z for z in out.values() if len(z["ends"]) >= least]


def against(r):
    """This run as if it had delivered, in every column. No robot is said to have moved, so no rule asks for what it lacks."""
    return dict(r, executed=False, delivered_with_touch=True, delivered=True, strict=True, cause="none")


def differing(commit, *more):
    """Which files of CODE, and of ``more``, are not those of the claimed commit."""
    z = subprocess.run(["git", "diff", "--name-only", commit, "--", *CODE, *more], cwd=sets.ROOT, capture_output=True, text=True)
    if z.returncode:
        raise ValueError(f"git can't compare this code with the claimed commit {commit[:9]}: {z.stderr.strip()[-200:]}")
    return z.stdout.split()


def listing(xs):
    """a, b and c"""
    return " and ".join(filter(None, (", ".join(xs[:-1]), *xs[-1:])))


def gather(names, plan=HERE, dry=None):
    """-> (all runs, {(side, controller): {(set, index): {condition: run}}}, the sets, their entries in the index or None, {who: runs left out}, the jobs that were tried more than once with
    their ``side`` and ``lost``: did rule 1 count them), or ValueError with the reason why these batches can't be read by the claim. ``dry``: may fill in what the stored lists of development sets
    lack. It is never asked where one of the runs is of a set of the claim."""
    again = [dict(z, lost="done" not in z["ends"][:2]) for z in tried(names)]
    runs, found, other = claimed.load(names, plan.SIDES, plan.CONDITIONS, {sets.print_of(z["params"]) for z in again if z["lost"]})
    for z in again:
        gone = table.failed(z)
        z["side"] = name = claimed.side(gone[0], plan.SIDES)
        for r in gone if z["lost"] and name else ():                            # rule 1
            if (c := r["condition"]["name"]) in plan.CONDITIONS[r["controller"]]:
                found[name, r["controller"]][r["request"]["set"], r["request"]["index"]][c] = dict(r if name == "candidate" else against(r), commit=z["commit"])
    kinds, many = sorted({r["request"]["set"] for r in runs}), {2: "two", 4: "four"}.get(len(plan.SETS), str(len(plan.SETS)))
    real, open_ = set(kinds) & set(plan.SETS), {sets.DEV, *(k for k, z in sets.listed().items() if z.get("kind") == "development")}
    if real and kinds != sorted(plan.SETS):
        raise ValueError(f"The claim is about {listing(plan.SETS)} together, and these are runs of {', '.join(kinds)}. {'Neither set is read without the other' if many == 'two' else 'No set is read without the others'}")
    if not real and (len(kinds) != len(plan.SETS) or not open_.issuperset(kinds)):
        raise ValueError(f"Neither {listing(plan.SETS)} nor {many} development sets, on which the plan can be tried: {', '.join(kinds) or 'no runs'}")
    claimed.honest(runs, other if real else {})
    if dry and not real:
        dry(found)
    lost = [f"{len(gone)} of {plan.REQUESTS} requests of {k}, {name}, {who}, {c}" for k in kinds for name in plan.SIDES for who in plan.SIDES[name] for c in plan.CONDITIONS[who]
            if (gone := [i for i in range(plan.REQUESTS) if c not in found[name, who].get((k, i), ())])]
    if lost or any(len(z) != len(kinds) * plan.REQUESTS for z in found.values()):
        raise ValueError("Not complete. Missing: " + ("; ".join(lost) or "nothing, but there are requests beyond the sets"))
    claims = {k: opened(k, [r for r in runs if r["request"]["set"] == k], plan) for k in kinds} if real else None
    if real and (n := len({z["commit"] for z in claims.values()})) > 1:
        raise ValueError(f"The {many} sets were opened for {'two' if n == 2 else n} commits: " + ", ".join(f"{k} for {z['commit'][:9]}" for k, z in claims.items()))
    if real and (files := differing(claims[kinds[0]]["commit"], *plan.MORE)):
        raise ValueError(f"Not the code of the claimed commit {claims[kinds[0]]['commit'][:9]}: {', '.join(files)}. Read the claim in a checkout that has these files as they were, "
                         "and score/scenes/index.json as it is now")
    return runs, found, kinds, claims, other, again


def opened(name, runs, plan=HERE):
    """The entry of one of the sets, or ValueError when it was not opened for this claim or these are not its runs."""
    z = claimed.claimed(name, runs, plan.SAY)
    if z is None:
        raise ValueError(f"score/scenes/index.json names no claim on {name}: take the checkout in which the claim was committed")
    if z["claim"] != number(name, z["commit"], plan):
        raise ValueError(f"{name} was opened with another sentence or another list than those of this plan: its claim is {z['claim']}, and they would give {number(name, z['commit'], plan)}")
    return z


def only(found, name):
    """The runs of one set."""
    return {side: {k: v for k, v in z.items() if k[0] == name} for side, z in found.items()}


def by_column(found, other, condition, column):
    """As claimed.test, for a verdict of the record that score.compare does not compare by: delivered, strict."""
    a, b = found[other, "camera"], found["candidate", "camera"]
    task = {k: b[k][condition]["request"]["task"] for k in sorted(b)}
    change = {k: b[k][condition][column] - a[k][condition][column] for k in task}
    n, won, lost, tasks = len(change), sum(x > 0 for x in change.values()), sum(x < 0 for x in change.values()), dict.fromkeys(task.values())
    inside = [float(x) for x in compare.interval(n, won, lost)]
    wide = compare.over_tasks([sum(x for k, x in change.items() if task[k] == t) for t in tasks], [sum(x == t for x in task.values()) for t in tasks], inside)
    return dict(condition=condition, by=column, n=n, a=sum(a[k][condition][column] for k in task), b=sum(b[k][condition][column] for k in task), gains=won, losses=lost, p=compare.sign_test(won, lost),
                ci95_points=[round(100. * x, 1) for x in inside], tasks95_points=wide and [round(100. * x, 1) for x in wide])


def by_name(compared, found, kinds):
    """For claimed.in_order: which requests comparison n won and lost, set by set, because a number alone says nothing with more than one. ``compared``(runs, n) makes it."""
    def names(n, _):
        parts = {k: compared(only(found, k), n) for k in kinds}
        return "; ".join(f"{word} " + ", ".join(f"{k} {parts[k][key]}" for k in kinds) for word, key in (("won", "gained"), ("lost", "lost")))
    return names


def primary(found, kinds):
    """-> (lines, [the comparisons that stand, by number], {number: comparison})"""
    compared = lambda found, n: test(found, "camera", ORDER[n - 1][1], ORDER[n - 1][0])
    all_ = {n: compared(found, n) for n in range(1, len(ORDER) + 1)}
    out, stands = claimed.in_order(all_, lambda n: f"({n}) {ORDER[n - 1][0]}, {NEW} against {WORDS[ORDER[n - 1][1]]}: ", by_name(compared, found, kinds))
    return out, stands, all_


def broken(found):
    """[(side, controller, set, index, condition, what broke)] of the runs in finished jobs in which planner, controller or simulator broke"""
    return [(*who, *k, c, r["metrics"]["broke"]) for who, z in found.items() for k, x in z.items() for c, r in x.items() if r["metrics"].get("broke", "job") != "job"]


def otherwise(found, kinds, broke, plan=HERE):
    """As ``primary``, if the programs of the other sides that broke had delivered."""
    found = {side: {k: dict(x) for k, x in z.items()} for side, z in found.items()}
    for name, who, *k, c, _ in broke:
        if name != "candidate":
            found[name, who][tuple(k)][c] = against(found[name, who][tuple(k)][c])
    return plan.primary(found, kinds)


def wrong(found, kinds, broke, again, plan=HERE):
    """-> (lines on what went wrong, by side, and the comparisons once more if that helped the candidate, the comparisons that would stand then or None)"""
    lost, other = (["{controller} {}, {set} {index} ({})".format(z["side"] or "of no side", ", then ".join(z["ends"]), **z["params"]) for z in again if z["lost"] == is_] for is_ in (True, False))
    out = [f"NO RESULT AFTER ONE RETRY, {len(lost)} jobs. They count against the candidate in each of their conditions and every column, and stand under refused: {'; '.join(lost)}"] if lost else []
    out += [f"Tried more than once, {len(other)} jobs, whose last result counts: {'; '.join(other)}"] if other else []
    n = Counter(x[:2] for x in broke)
    out.append("Programs that broke inside finished jobs, a failure of their side: " + ", ".join(f"{who} {name} {n[name, who]}" for name, who in found)
               + ("; " + "; ".join(f"{who} {name}, {k} {i}, {c} ({what})" for name, who, k, i, c, what in broke)) * bool(broke))
    if not any(name != "candidate" and who == "camera" for name, who in n):
        return out, None
    _, stands, all_ = otherwise(found, kinds, broke, plan)
    return [*out, f"If those of {plan.OTHERS} had delivered instead, which is not the claim:", *(f"  ({k}) {numbers(z)}" for k, z in all_.items()),
            f"  and what would stand: {', '.join(f'({k})' for k in stands) or 'nothing'}"], stands


def secondary(found, kinds):
    """-> [(against whom, what, comparison)], every one of them the camera with the candidate of round 6 against another side"""
    out = []
    for other in ("base", "round4"):
        every = CONDITIONS["camera"]
        out += [(other, c, test(found, "camera", other, c)) for c in every if (c, other) not in ORDER]
        out += [(other, f"gentle, {c}", test(found, "camera", other, c, by="gentle")) for c in every]
        out += [(other, f"{column}, {c}", by_column(found, other, c, column)) for column in ("delivered", "strict") for c in every]
        out += [(other, f"{c}, {k}", test(only(found, k), "camera", other, c)) for c in ("firstbuild", "mid") for k in kinds]
        out += [(other, f"{c}, {rooms}", test(found, "camera", other, c, rooms=rooms)) for c in ("firstbuild", "mid") for rooms in ("familiar", "unfamiliar")]
    return out


def tables(found, kinds, plan=HERE):
    rows, n = claimed.counts(found), plan.REQUESTS * len(kinds)
    order = [(name, who, c) for who in plan.CONDITIONS for c in plan.CONDITIONS[who] for name in plan.SIDES if (name, who) in found]
    each = {x: Counter(k[0] for k, z in found[x[:2]].items() if z[x[2]]["delivered_with_touch"]) for x in order}
    hard = {x: rows[(*x, "all")]["with_touch"] - rows[(*x, "all")]["gentle"] for x in order}
    out = [claimed.heading(n) + "".join(f"{k:>10s}" for k in kinds) + "  delivered with a press above 10 N"]
    out += [claimed.line(rows, *x) + "".join(f"{each[x][k]:6d}/{plan.REQUESTS}" for k in kinds) + f"{hard[x]:6d}" for x in order]
    for name, who in dict.fromkeys(x[:2] for x in order):
        for words, some in plan.TOGETHER[who].items():
            mine = [x for x in order if x[:2] == (name, who) and x[2] in (some or plan.CONDITIONS[who])]
            out.append(f"{who}, {name}{words}: in {sum(hard[x] for x in mine)} of {n * len(mine)} runs the article was delivered and pressed above 10 N")
    out += ["", f"delivered with touch by task, {'/'.join(name for name in plan.SIDES)}" + f", and known with {WORDS['round4']} alone" * ("known" in plan.CONDITIONS),
            f"{'':12s}" + "".join(f"{who[:3]} {c}".rjust(22) for who in plan.CONDITIONS for c in plan.CONDITIONS[who])]
    of = lambda x, task: str(rows[(*x, "all")]["tasks"][task]["with_touch"])
    for task, z in rows["candidate", "camera", "firstbuild", "all"]["tasks"].items():
        out.append(f"{task:12s}" + "".join(("/".join(of((name, who, c), task) for name in plan.SIDES if (name, who) in found) + f" of {z['n']}").rjust(22) for who in plan.CONDITIONS for c in plan.CONDITIONS[who]))
    return out, rows, {" ".join(x): h for x, h in hard.items()}


def targets(rows, n):
    out = {}
    for c, share in TARGETS.items():
        z = rows["candidate", "camera", c, "all"]
        out[c] = dict(target=round(share * n), delivered=z["with_touch"], n=n, reached=z["with_touch"] >= round(share * n), wilson95=z["wilson95"], tasks95=z["tasks95"])
    return out


def head(names, gathered, plan=HERE):
    """What stands above the comparisons -> (lines: how many runs of what, what was left out, what went wrong, the claim, the same for --out)"""
    every, found, kinds, claims, other, again = gathered
    runs = [r for z in found.values() for x in z.values() for r in x.values() if not r.get("copy")]                        # a copy is of a dry run: see ``dry`` of gather
    broke, gone = broken(found), sum(r["metrics"].get("broke") == "job" for r in runs)
    faults, then = wrong(found, kinds, broke, again, plan)
    faults += [f"NOT THE BATCHES OF THE CLAIM, which is read from {listing(plan.BATCHES)}: this is a rerun"] if claims and sorted(names) != sorted(plan.BATCHES) else []
    left = [f"Left out, because they belong to no side of the claim or to a condition that it does not have: {len(every) - len(runs)} runs"] if len(every) > len(runs) else []
    note = f"claims {', '.join(claims[k]['claim'] for k in kinds)}: {plan.SAY}" if claims else \
        f"NO CLAIM. {listing(kinds)} are development sets. This only tries the plan of evaluation, and no line below may be quoted as a claim. The claim to come: {plan.SAY}"
    lines = [f"{len(runs) - gone} simulated runs of {listing(kinds)} from {', '.join(names)}, commits {', '.join(sorted({(r['commit'] or '?')[:9] for r in runs}))}; {len(broke)} programs broke and count as failures",
             *left, *faults, note, ""]
    return lines, dict(simulated=True, batches=names, sets=kinds, claims=claims and {k: z["claim"] for k, z in claims.items()}, say=plan.SAY, level=LEVEL, broke=len(broke), broken=broke,
                       stands_if_broken_had_delivered=then, again=again, left_out=len(every) - len(runs), strangers=dict(other))


def report(names):
    """-> (text, what --out keeps)"""
    _, found, kinds, claims, *_ = gathered = gather(names)
    above, kept = head(names, gathered)
    first, stands, all_ = primary(found, kinds)
    more = secondary(found, kinds)
    table_, rows, hard = tables(found, kinds)
    aims = targets(rows, REQUESTS * len(kinds))
    beside = {c: compare.pair(found["round4", "known"], found["candidate", "camera"], c) for c in CONDITIONS["known"]}
    taken = table.assumed([r for x in found["candidate", "camera"].values() for r in x.values()])
    percent = lambda xs: "{:.0f} to {:.0f}%".format(*(100 * x for x in xs))
    text = [*above, "PRIMARY, in the fixed order", *first, f"What stands: {', '.join(f'({n})' for n in stands) or 'nothing'}" + ("" if claims else ". As a claim nothing does, because of the sets"), "",
            f"TARGETS of the brief, by the count and no test: camera, {NEW}, delivered with touch",
            *(f"  {c:12s}{z['delivered']} of {z['n']}, target {z['target']}: {'REACHED' if z['reached'] else 'MISSED'}. 95% by request {percent(z['wilson95'])}, by task {percent(z['tasks95'])}" for c, z in aims.items()), "",
            "SECONDARY, never the claim; p is not corrected for the many comparisons. Gentle: delivered with touch and no press above 10 N",
            *(f"({n}) {ORDER[n - 1][0]}, against {WORDS[ORDER[n - 1][1]]}, not claimed: {numbers(z)}" for n, z in all_.items() if n not in stands)]
    for x in ("base", "round4"):
        text += ["", f"camera, {NEW} against {WORDS[x]}", *(f"  {what:28s}{numbers(z)}" for against, what, z in more if against == x)]
    text += ["", f"what the camera still loses against known, who is told the exact room and plays {WORDS['round4']}",
             *(f"  {c:12s}known {z['a']} of {z['n']}, camera with {NEW} {z['b']}: delivered by known alone {z['losses']}, by the camera alone {z['gains']}" for c, z in beside.items()), "",
             *table_, "", *(f"ASSUMED, camera, {NEW}: {x}" for x in taken),
             f"Beside every number: simulated, one generator of rooms, a load cell in each hand, and a deliberate fingertip touch on the supporting surface up to 10 N is allowed. Delivered and strict count it as a collision. {candidate6.LIMITS}"]
    return "\n".join(text), dict(kept, stands=stands, comparisons=[dict(z, number=n, against=ORDER[n - 1][1]) for n, z in all_.items()], targets=aims, secondary=[dict(z, against=against, what=what) for against, what, z in more],
                                 known=beside, pressed_above_10_N=hard, assumes=taken)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("say", "jobs", "size", "read"))
    ap.add_argument("names", nargs="*", help="jobs: one of the two sets; read: the batches of both")
    ap.add_argument("--out", type=Path, help="read: also the numbers, as JSON")
    a = ap.parse_args()
    try:
        if a.do == "say":
            print(SAY)
        elif a.do == "size":
            print("\n".join(size()))
        elif a.do == "jobs":
            if len(a.names) != 1:
                raise ValueError(f"The list of which set, {' or '.join(SETS)}?")
            print("\n".join(map(json.dumps, jobs(*a.names))))
        else:
            text, data = report(a.names)
            print(text)
            if a.out:
                a.out.parent.mkdir(parents=True, exist_ok=True)
                a.out.write_text(json.dumps(data, indent=1) + "\n")
    except ValueError as error:
        raise SystemExit(f"REFUSED. {error}")


if __name__ == "__main__":
    main()
