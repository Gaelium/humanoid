"""The claim about candidate 8 (plant/candidate8.py) against round 6 (plant/candidate6.py), camera, written before once04 to once07 were drawn: its sentence, its four job lists, the chance that it comes out, and
how the finished batches are read. This runs nothing and opens nothing. Everything simulated. The functions that read are those of the claims before, plant/claimed6.py and plant/claimed.py, wherever they do the same.

    python -m plant.claimed8 say                        the claim, SAY below, for --say
    python -m plant.claimed8 jobs once04                its list for one of the four sets, 300 jobs, also in plant/jobs/claim-r8-once04.jsonl to claim-r8-once07.jsonl. It asks nothing of the request sets
    python -m plant.claimed8 size                       the chance of each comparison with 600 requests, by what the gate counted
    python -m plant.claimed8 size first|again           the same by the trials on fresh requests, or by the same requests with other hidden errors
    python -m plant.claimed8 size open p3r-r8 p3r-r8-turned       the first one again, from the stored lists of the gate
    python -m plant.claimed8 read BATCH BATCH BATCH BATCH [--out FILE]      all four sets together. All numbers are of 600 requests
    python -m plant.claimed8 write [p3r-r8 p3r-r8-turned]         plant/claim8.json: the plan as data, with all three chances. Without the lists it keeps what the gate counted

THE GATE WAS MISSED. Candidate 8 met five of the seven bars of its gate on the 600 development requests and missed two (plant/jobs/r8/candidate8.json). The owner decided on 2 January 2027 to claim it all the same, and
the reader says so beside the result. The order of the comparisons was changed on the same day, after the gate was read and before a set existed: firstbuild-turned stood second before.

HOW THE LEAD USES IT, after this is merged and bash native/build.sh --strict has run. REV and FOLDER stand for a commit and a folder outside every worktree. SIMQ_HOME names the queue in every line.
  1. Draw. python -m score.sets once once04, and the same with once05, once06 and once07. Commit score/scenes/index.json. THAT COMMIT IS REV, for all four sets. It holds this file and the four lists, and from here on
     nobody changes score/, plant/, control/, robot/, rig/, fable/, bodies/ or native/ in this branch until the claim is read: the reader refuses if what it reads with is not that of REV.
  2. The folder first. mkdir -p FOLDER && test -w FOLDER, and nothing further before that has worked: a claim is final, and its lists go there.
  3. Claim, four times with the same REV and the same sentence:
     python -m score.sets claim once04 --commit REV --jobs plant/jobs/claim-r8-once04.jsonl --say "$(python -m plant.claimed8 say)" --out FOLDER/once04.jsonl
     and the same with once05, once06 and once07. This opens the sets, once and for good. wc -l FOLDER/*.jsonl has to say 300 four times. Commit score/scenes/index.json again: the reader looks there for all four claims.
  4. Submit, four lists:
     python -m simq submit --batch once04-r8 --track pkg3 --commit REV --entry score.run:one --timeout 7200 --priority 26 --jobs FOLDER/once04.jsonl
     and the same with once05-r8, once06-r8 and once07-r8. REV is the commit of step 1, not the one of step 3. Without --timeout a job gets 900 s and --priority can't be changed afterwards.
  5. Wait for all four: python -m simq wait once04-r8, and the same with the others. It prints how many jobs have finished and nothing of their results. Nobody reads one set before the others, with no tool, score.table
     and simq results included: that would be a look at a part of the claim. If it ends with "HELD", the first five jobs of that list all failed and the rest of it waits: wait for the other three lists, find out why from the
     field "error" alone, then go on with step 6, which lets the list go and counts as the retry of those five.
  6. Retry ONCE, and only after all four have finished: python -m simq retry once04-r8 for each batch that has jobs under error or timeout, then wait again. Nobody retries a second time: the first two tries decide.
  7. Read: python -m plant.claimed8 read once04-r8 once05-r8 once06-r8 once07-r8 --out FILE
  8. Hand over to the checkers. They submit the four files of FOLDER again under other names, with the same REV, --timeout and entry, and read those the same way. The text then says that it is a rerun.
  9. Retire, after the result has been checked: python -m score.sets retire once04, and the same with the others. Commit the four files that this puts into score/scenes, with the index. They are development sets from then on,
     and the reader still reads the claim, as long as its code is that of REV.

RULES FOR WHAT GOES WRONG: RULES below, as they were written on 31 December 2026, before the gate was read. What they mean here is what plant/claimed6.py says under the same heading: the first two tries of a job decide,
a job that was tried only once and left no result is refused, and every job that was tried more than once is named.

WHAT IS REFUSED: all that plant/claimed6.py refuses. A job that is missing or not finished, or left no result and was not run again; a request or a condition that is missing, the turned camera of round 6 too; a set without
the others; a run that belongs to no side; a set without a claim, or that was opened for another sentence or with another list than ``jobs`` gives; a run without the number of that claim or from another commit; sets that were
opened for different commits; code of plant/ or score/, or one of the files of MORE, that is not that of the claimed commit.

WHAT IS PRINTED: that the gate was missed and in what; the comparisons in the order of ORDER up to the first that does not come out, the first one with the count of the turned camera in the same sentence; the targets and the
count of presses, reached or missed and no test; every request that round 6 delivers and candidate 8 loses, with its cause, condition by condition; the secondary numbers, whose p is not corrected for their number and proves
nothing; the tables by set, rooms and task; what the switches of candidate 8 take for granted.

THE DRY RUN. On the four development sets it says NO CLAIM and prints the same, in about 8 minutes on a slow core and with 1.2 GB of memory:

    python -m plant.claimed8 read p3r-r8 p3r-r8-turned p3j-r6 once02-r6 once03-r6

Round 6 has never run with the turned camera there. It takes one picture before it moves, and both cameras give it the same one (plant/same8.py, check turned; on 30 requests of fresh7 all 60 pairs of runs ended in the same
state, p3r-joint). So the dry run, like the gate, puts its runs at mid and firstbuild under the names of the turned camera once more, and says so (``twice``). claimed6.gather asks for that only when no run is of a set of the
claim. In the claim itself round 6 has to have run all six conditions, and what is missing is refused.

HOW THE CHANCE IS RECKONED. By the gate: a request of a new set changes as one of the 600 of the gate did, drawn with equal chances. Those sets are known to the authors of the steps, so this is the brighter figure.
By the trials (first, again): nobody has run candidate 8 against round 6 on fresh requests, each step has its own trial against the arm without it. So a request of a new set is put together. Its task is one of 15, each as
often. With the share of the fresh requests that had no plan (3 of 59) nothing changes. Else it changes as one of the 56 requests of the trial of sight did, drawn with equal chances, a shelf as none; and where a step of
round 7 or bins acts, with the share that its trial found among the requests looked at, it changes as one of the requests of that trial as well. Two changes add up to one at most. "As counted" takes these shares as true.
"Two thirds" takes away so many wins of each comparison that the gain is two thirds of it. "Unsure" draws the shares themselves again each time, as the few requests of the trials allow (Bayesian bootstrap): that is the
fairest of the three. "alone": the test of that comparison comes out in favour of candidate 8. "in order": it and all before it do, so that it is claimed.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

from score import compare, conditions, table

from . import candidate6, candidate8, claimed, claimed6, trial7, trial8
from .claimed import LEVEL, WORDS, numbers
from .claimed6 import listing

FILE = Path(__file__).resolve().parent / "claim8.json"
SETS, REQUESTS = ("once04", "once05", "once06", "once07"), 150             # of each
BATCHES = tuple(f"{name}-r8" for name in SETS)                              # what the claim is read from
TOUCH, GENTLE = "delivered with touch", "delivered with touch and no press above 10 N"
BY = {TOUCH: "touch", GENTLE: "gentle"}                                     # the names of score/compare.py
ORDER = ("firstbuild", TOUCH), ("firstbuild", GENTLE), ("firstbuild-turned", TOUCH), ("mid", TOUCH)       # of 2 January 2027, before a set was drawn
TARGETS = ("mid", .90, "of the brief"), ("firstbuild", .75, "of the brief"), ("firstbuild", .85, "our own, of 31 December 2026")          # 540, 450 and 510 of 600
MOVED, TURNED = [*candidate8.CONDITIONS], candidate8.TURNED                 # four conditions, and {condition: the same errors at the article, from a camera that is turned}
CONDITIONS = dict(camera=[*MOVED, *TURNED.values()])
SIDES = dict(candidate=dict(camera=candidate8.ARMS["r8"]), round6=dict(camera=candidate8.ARMS["r6"]))
TOGETHER = dict(camera={", the four conditions with the moved camera": MOVED, ", the two with the turned camera": [*TURNED.values()]})
NEW, OTHERS = "candidate 8", "round 6"
MORE = "plant/claim8.json", "plant/plan8.json", "plant/jobs/r8/candidate8.json"            # what the text quotes, besides the code
HERE = sys.modules[__name__]                                                # this plan, for the functions of claimed6
DECISION = ("The gate of candidate 8 was missed, in two of its seven bars. Those bars were the lead's own filter for spending unseen requests, and the owner decided on 2 January 2027 to spend them and to claim candidate 8 all the same. "
            "The order of the comparisons was changed on that day, after the gate was read and before a set was drawn: firstbuild-turned stood second before")
RULES = [
    "Nobody reads a set before all of them have finished, with no tool.",
    "A job without a result after one retry counts against the candidate: not delivered if it is the candidate's, delivered if it is round 6's, in each of its conditions and in every column.",
    "A program that breaks inside a finished job is a failure of its side. It is named, and the comparisons are printed a second time as if those of round 6 had delivered.",
    "Every request that is lost against round 6 is named with its cause.",
    "Beside each number: simulated, one generator of rooms, what sight and reread take for granted, 22 N on round articles, 11 N on dishes, 16 N on bins, 20 N on cartons, nothing can break, and the count with the turned camera.",
    "Reported as reached or missed and no test: the targets, and whether delivered runs above 10 N are not more than those of round 6 over the four conditions with the moved camera. Everything else is secondary."]
STEPS = dict(dry="palmbrush", carton="handoff", loft="scrubber", bins="bin")         # the other steps that changed a run on fresh requests, and the one task on which each acts
TASKS = 15
DRAWS, SEED = 20000, 8

# The claim, by the track orders of 2 January 2027, 05:45 UTC
SAY = (f"Sets {listing(SETS)} read together, 600 requests, camera controller, body outboard155, common hand broad, two-sided sign test (McNemar exact) over the 600 pairs of each comparison, level 5 percent, candidate 8 "
       "against the candidate of round 6, in this fixed order; the first comparison that is not significant, or is significant the wrong way round, ends the list, and what stands behind it is not claimed: "
       + "; ".join(f"({n}) {c}, {what}" for n, (c, what) in enumerate(ORDER, 1)) + ". firstbuild-turned has the same errors at the article as firstbuild, from a camera that is turned and not moved, and its count stands "
       "beside (1) in the same sentence. Candidate 8 missed two of the seven bars of its gate, firstbuild-turned and mid, and is claimed all the same by the decision of the owner of 2 January 2027. The targets, mid at least 540 and "
       "firstbuild at least 450 of 600 of the brief and firstbuild at least 510 of our own, are reported as reached or missed by the count, with the 95 percent interval beside it, and are no test. Everything else (none, "
       "firstbuild-high, mid-turned, presses, delivered, strict, by set, by room, by task) is reported beside it as secondary and never as the claim.")


def jobs(name):
    """Round 6 runs with the turned camera as well. Both cameras give it the same picture, but then the claim need not rest on that."""
    if name not in SETS:
        raise ValueError(f"The claim is about {listing(SETS)}")
    for index in range(REQUESTS):
        for side in ("round6", "candidate"):
            yield dict(set=name, index=index, controller="camera", conditions=CONDITIONS["camera"], contacts="all", **SIDES[side]["camera"])


# --- the chances ----------------------------------------------------------------------------------------
def changes(a, b):
    """[[+1, 0 or -1 for each comparison of ORDER], ...] of the requests of two arms."""
    from score import verdict
    good = lambda r, what: r["ok"] and not ("no press" in what and (r["press"] or 0.) > verdict.PRESS_N)
    base = {v: c for c, v in candidate8.TURNED.items()}
    at = lambda side, k, c: side.get((*k, c)) or side[(*k, base[c])]                 # an arm without a second look has run once for both cameras
    return [[good(at(b, k, c), what) - good(at(a, k, c), what) for c, what in ORDER] for k in sorted({k[:2] for k in b})]


def trials(kind="first"):
    """{step: (how many fresh requests were looked at, how many had no plan, changes of those that ran)}"""
    out = {}
    for step, tool in dict(sight=trial8, bins=trial8, dry=trial7, carton=trial7, loft=trial7).items():
        z = tool.known(step)
        out[step] = z["looked"], z["refused"]["b"], changes(*tool.rows(step, z["batch"] if kind == "first" else z["again"]["batch"], kind))
    return out


CELLS = np.array(np.meshgrid(*[[-1, 0, 1]] * len(ORDER), indexing="ij")).reshape(len(ORDER), -1).T         # every way in which a request can change
where = lambda x: ((np.asarray(x) + 1) * 3 ** np.arange(len(ORDER))[::-1]).sum(axis=-1)
SUM = where(np.clip(CELLS[:, None] + CELLS[None], -1, 1))                                                    # two changes of one request


def shares(z, rng=None):
    """The share of each of CELLS among the requests of a new set. rng: with the shares of the trials drawn again."""
    def cells(some):
        weight = rng.dirichlet(np.ones(len(some))) if rng else np.full(len(some), 1 / len(some))
        return np.bincount(where(some), weight, len(CELLS))
    part = lambda k, n: rng.beta(k + .5, n - k + .5) if rng else k / n
    still = np.eye(len(CELLS))[where([0] * len(ORDER))]
    looked, refused, some = z["sight"]
    none = part(refused, looked)
    sight, out = (1 - none) * cells(some) + none * still, still / TASKS                                      # the last one is the shelf
    for step in STEPS:
        looked, _, some = z[step]
        acts = part(len(some), looked)
        both = np.bincount(SUM.ravel(), np.outer(sight, cells(some)).ravel(), len(CELLS))
        out = out + ((1 - acts) * sight + acts * both) / TASKS
    return out + (TASKS - 1 - len(STEPS)) / TASKS * sight


def rates(p):
    """[(share won, share lost)] for each comparison."""
    return [(float(p[CELLS[:, n] > 0].sum()), float(p[CELLS[:, n] < 0].sum())) for n in range(len(ORDER))]


def comes_out(n):
    """table[won, lost]: is this significant in favour of the candidate, of n requests? Up to 200 changes, which is far more than there are."""
    most = min(n, 200) + 1
    return np.array([[w > l and compare.sign_test(w, l) < LEVEL for l in range(most)] for w in range(most)])


def chance(draw, n, less=1.):
    """draw(rng) gives shares. less: so much of each gain is left -> [(alone, in order)] for each comparison"""
    rng, table, alone, order = np.random.default_rng(SEED), comes_out(n), np.zeros(len(ORDER)), np.zeros(len(ORDER))
    for _ in range(DRAWS):
        p = draw(rng)
        got, still = rng.multinomial(n, p / p.sum()), True
        for k, (w, l) in enumerate(rates(p)):
            won, lost = got[CELLS[:, k] > 0].sum(), got[CELLS[:, k] < 0].sum()
            if less < 1 and w > l:
                won = rng.binomial(won, (less * (w - l) + l) / w)
            good = table[min(won, 200), min(lost, 200)]
            still &= good
            alone[k] += good
            order[k] += still
    return [(round(float(a) / DRAWS, 2), round(float(b) / DRAWS, 2)) for a, b in zip(alone, order)]


def size(kind="gate", *batches):
    """-> dict(counts: of what, of_1000: the rates, chances, and by the gate ``changes``: [[how a request changed in each comparison, how many did]])"""
    more = {}
    if kind in ("gate", "open"):
        if kind == "open":
            gate = {**candidate8.results(batches[0], candidate8.full())["r8"], **candidate8.results(batches[1], candidate8.turned())["r8"]}
            had = np.bincount(where(changes(candidate8.candidate7.stored(), gate)), minlength=len(CELLS))
        else:
            had = np.zeros(len(CELLS), int)
            for how, many in json.loads(FILE.read_text())["chance_by_the_gate"]["changes"]:
                had[where(how)] = many
        seen = np.flatnonzero(had)
        weights = lambda rng: np.bincount(seen, rng.dirichlet(had[seen]) if rng else had[seen] / had.sum(), len(CELLS))
        count = {"the four open sets, which the authors know": dict(looked=int(had.sum()), won=[int(had[CELLS[:, k] > 0].sum()) for k in range(len(ORDER))], lost=[int(had[CELLS[:, k] < 0].sum()) for k in range(len(ORDER))])}
        more = dict(changes=[[CELLS[i].tolist(), int(had[i])] for i in seen])
    elif kind in ("first", "again"):
        z = trials(kind)
        weights = lambda rng: shares(z, rng)
        count = {k: dict(looked=v[0], no_plan=v[1], ran=len(v[2]), won=[sum(x[n] > 0 for x in v[2]) for n in range(len(ORDER))], lost=[sum(x[n] < 0 for x in v[2]) for n in range(len(ORDER))]) for k, v in z.items()}
    else:
        raise ValueError(f"size, size first, size again, or size open with the two lists of the gate, not {kind}")
    p, n = weights(None), REQUESTS * len(SETS)
    exact = [compare.power(n, w + l, w - l) if w + l else 0. for w, l in rates(p)]
    out = {"as counted": chance(lambda rng: p, n), "two thirds": chance(lambda rng: p, n, 2 / 3), "unsure": chance(weights, n)}
    if any(abs(a[0] - b) > .01 + 2 / DRAWS ** .5 for a, b in zip(out["as counted"], exact)):
        raise ValueError(f"The drawn chances {out['as counted']} are not the exact ones {exact}")
    return dict(requests=n, counts=count, of_1000=[dict(won=round(1e3 * w, 1), lost=round(1e3 * l, 1)) for w, l in rates(p)], chances=out, **more)


def show(z):
    for k, v in z["counts"].items():
        print(f"{k}: {v}")
    print(f"\n{z['requests']} requests: chance that the comparison comes out alone / in the fixed order")
    for k, (c, what) in enumerate(ORDER):
        r = z["of_1000"][k]
        print(f"  ({k + 1}) {c}, {what}: of 1,000 requests {r['won']:g} won and {r['lost']:g} lost; " + ", ".join(f"{name} {x[k][0]:.2f} / {x[k][1]:.2f}" for name, x in z["chances"].items()))


def plan(*batches):
    """batches: the two lists of the gate. Without them what the gate counted is taken from FILE."""
    n = REQUESTS * len(SETS)
    return dict(about="The plan of the claim about candidate 8 against round 6, camera. Written by plant/claimed8.py, which reads the claim and says how the chances are reckoned. Everything simulated",
                decision=DECISION, gate=gate()["bar"], sides={k: z["camera"] for k, z in SIDES.items()}, order=[dict(number=n, condition=c, column=what, candidate="candidate", against="round6") for n, (c, what) in enumerate(ORDER, 1)],
                test="sign test by request (McNemar exact), two-sided, 5 percent, in this order; the first that is not significant, or is significant the wrong way round, ends the list",
                sets=dict(names=SETS, batches=BATCHES, requests=n, jobs=2 * n, runs=2 * n * len(CONDITIONS["camera"])), say=SAY, targets=[dict(condition=c, at_least=round(share * n), whose=whose) for c, share, whose in TARGETS],
                job=dict(entry="score.run:one", timeout=7200, priority=26, conditions=CONDITIONS["camera"], contacts="all"), rules=RULES,
                chance_by_the_gate=size("open", *batches) if batches else size(), chance_by_fresh_trials=size("first"), chance_by_the_same_requests_with_other_errors=size("again"),
                missing=["a separate reading of plan and reader", "the sets, which only the lead draws, claims and opens"])


# --- reading --------------------------------------------------------------------------------------------
def gate():
    """What plant/candidate8.py wrote down of the gate, read once on 1 January 2027."""
    return candidate8.noted()["gate"]


def twice(found):
    """FOR THE DRY RUN ALONE, by claimed6.gather: the runs of round 6 once more under the names of the turned camera, where it has none. Each says that it is a copy, and no count of runs holds it."""
    for x in found["round6", "camera"].values():
        for c, turned in TURNED.items():
            if c in x and turned not in x:
                x[turned] = dict(x[c], condition=conditions.CONDITIONS[turned].record(), copy=True)


def test(found, condition, what=TOUCH, **more):
    return claimed.test(found, "camera", "round6", condition, by=BY[what], **more)


def primary(found, kinds):
    """-> (lines, [the comparisons that stand, by number], {number: comparison}), as claimed6.primary"""
    compared = lambda found, n: test(found, *ORDER[n - 1])
    all_ = {n: compared(found, n) for n in range(1, len(ORDER) + 1)}
    won, turned = claimed6.by_name(compared, found, kinds), {n: seen(found, n) for n in all_}
    lines, stands = claimed.in_order(all_, lambda n: f"({n}) {', '.join(ORDER[n - 1])}, {NEW} against {WORDS['round6']}" + f", {turned[1]}, and with the moved one" * (n == 1) + ": ",
                                     lambda n, z: won(n, z) + f"; {turned[n]}" * bool(n > 1 and turned[n]))
    return lines, stands, all_


def seen(found, n):
    """The count of comparison n with the turned camera, which stands beside every count of sight; "" where n has that camera itself."""
    c, what = ORDER[n - 1]
    if c not in TURNED:
        return ""
    z = test(found, TURNED[c], what)
    return f"with the turned camera {z['a']} -> {z['b']} of {z['n']}, won {z['gains']}, lost {z['losses']}"


def secondary(found, kinds):
    """-> [(title, [(what, comparison)])]. None of it is the claim."""
    every, parts = CONDITIONS["camera"], {k: claimed6.only(found, k) for k in kinds}
    return [(TOUCH, [(c, test(found, c)) for c in every if (c, TOUCH) not in ORDER]),
            (GENTLE, [(c, test(found, c, GENTLE)) for c in every if (c, GENTLE) not in ORDER]),
            *((column, [(c, claimed6.by_column(found, "round6", c, column)) for c in every]) for column in ("delivered", "strict")),
            *((f"({n}) {c}, {what}, by set", [(k, test(parts[k], c, what)) for k in kinds]) for n, (c, what) in enumerate(ORDER, 1)),
            *((f"({n}) {c}, {what}, by rooms", [(rooms, test(found, c, what, rooms=rooms)) for rooms in ("familiar", "unfamiliar")]) for n, (c, what) in enumerate(ORDER, 1))]


def losses(found):
    """{condition: [every request that round 6 delivers and candidate 8 does not, with what the record of candidate 8 says about it]}"""
    a, b, out = found["round6", "camera"], found["candidate", "camera"], {}
    for c in CONDITIONS["camera"]:
        out[c] = []
        for k in sorted(b):
            if a[k][c]["delivered_with_touch"] and not b[k][c]["delivered_with_touch"]:
                r, gone = candidate8.row(b[k][c]), b[k][c]["metrics"].get("broke") == "job"
                out[c].append(dict(set=k[0], index=k[1], task=r["task"], familiar=r["familiar"], cause="no result" if gone else r["refusal"] or r["cause"], first="the job has no result" if gone else r["first"],
                                   acts=[s for s, on in r["steps"].items() if on]))
    return out


def stopped(found):
    """[(side, set, index, condition)] of the runs that the controller cut short, without having broken."""
    return [(side, *k, c) for (side, _), z in found.items() for k, x in z.items() for c, r in x.items() if r["cause"] == "controller" and "broke" not in r["metrics"] and not r.get("copy")]


def targets(rows, n):
    """Reached or missed by the count, and no test."""
    z = {c: rows["candidate", "camera", c, "all"] for c in CONDITIONS["camera"]}
    return [dict(condition=c, whose=whose, target=round(share * n), delivered=z[c]["with_touch"], turned=z[TURNED[c]]["with_touch"], n=n, reached=z[c]["with_touch"] >= round(share * n), wilson95=z[c]["wilson95"], tasks95=z[c]["tasks95"])
            for c, share, whose in TARGETS]


def report(names):
    """-> (text, what --out keeps)"""
    _, found, kinds, claims, *_ = gathered = claimed6.gather(names, HERE, twice)
    above, kept = claimed6.head(names, gathered, HERE)
    first, stands, all_ = primary(found, kinds)
    more, gone, cut, n = secondary(found, kinds), losses(found), stopped(found), REQUESTS * len(kinds)
    table_, rows, hard = claimed6.tables(found, kinds, HERE)
    aims, missed = targets(rows, n), [x.removeprefix("MISSED: ") for x in gate()["bar"] if x.startswith("MISSED")]
    presses = {words.strip(", "): [sum(hard[f"{side} camera {c}"] for c in some) for side in ("round6", "candidate")] for words, some in TOGETHER["camera"].items()}
    old, new = presses[next(iter(presses))]
    again = sorted(k for k, x in found["candidate", "camera"].items() if any(candidate8.acted(r).get("spoon") for r in x.values()))                 # where the switch reread gave a plan
    rest = {who: {k: x for k, x in z.items() if k not in again} for who, z in found.items()}
    without = {k: test(rest, *x) for k, x in enumerate(ORDER, 1)} if again else {}
    copies = sum(bool(r.get("copy")) for x in found["round6", "camera"].values() for r in x.values())
    taken, drawn = table.assumed([r for x in found["candidate", "camera"].values() for r in x.values()]), candidate8.noted()["drawn"]["against_round6"]["none"]
    percent = lambda xs: "-" if not xs else "{:.0f} to {:.0f}%".format(*(100 * x for x in xs))
    title = lambda n: f"({n}) {', '.join(ORDER[n - 1])}"
    text = [*above[:-1], *[f"THE TURNED CAMERA OF ROUND 6 IS NO RUN OF ITS OWN HERE: {copies} of its runs at {listing([*TURNED])} stand there a second time, because both cameras give it the same picture. In a claim that is refused"] * bool(copies),
            f"{DECISION}. Missed: {'; '.join(missed)}. Met: {len(gate()['bar']) - len(missed)} of {len(gate()['bar'])}", "",
            "PRIMARY, in the fixed order", *first, f"What stands: {', '.join(f'({k})' for k in stands) or 'nothing'}" + ("" if claims else ". As a claim nothing does, because of the sets"), "",
            f"REACHED OR MISSED, by the count and no test: camera, {NEW}, delivered with touch",
            *(f"  {z['condition']:12s}{z['delivered']} of {z['n']} (turned camera {z['turned']}), target {z['target']}, {z['whose']}: {'REACHED' if z['reached'] else 'MISSED'}. 95% by request {percent(z['wilson95'])}, by task {percent(z['tasks95'])}" for z in aims),
            f"  delivered runs above 10 N over {next(iter(presses))}: {old} -> {new} of {n * len(MOVED)}, not more than round 6: {'REACHED' if new <= old else 'MISSED'}", "",
            f"LOST: every request that round 6 delivers and {NEW} does not, with its cause, condition by condition",
            *(line for c, xs in gone.items() for line in [f"{c}: {len(xs)} of {n}", *(f"  LOST {x['task']} {x['set']} {x['index']}{''.join(f', {s} acts' for s in x['acts']) or ', no step acts'}. Now: {x['cause']}, {x['first']}" for x in xs)]),
            "Runs that the controller cut short without breaking: " + ("; ".join(f"{side}, {name} {i}, {c}" for side, name, i, c in cut) or "none"),
            *["No program of round 6 broke, so the comparisons are not printed a second time"] * (kept["stands_if_broken_had_delivered"] is None), "",
            f"SECONDARY, never the claim; p is not corrected for the many comparisons. Camera, {NEW} against {WORDS['round6']}",
            *(f"{title(k)}, not claimed: {numbers(z)}" + "".join(f"; {x}" for x in [seen(found, k)] if x) for k, z in all_.items() if k not in stands)]
    for what, some in more:
        text += [what, *(f"  {c:20s}{numbers(z)}" for c, z in some)]
    text += [f"without the {len(again)} requests on which reread acted ({', '.join(f'{name} {i}' for name, i in again)})", *(f"  {title(k)}: {numbers(z)}" for k, z in without.items())] if again else ["reread acted on no request"]
    text += ["", *table_, "", *(f"ASSUMED, camera, {NEW}: {x}" for x in taken), trial8.PLAN["beside"].replace(" in brackets", ""),
             f"ON THE ROBOT AS DRAWN, which is no part of this claim, {NEW} delivers fewer without injected errors: {drawn['touch'][0]} -> {drawn['touch'][1]} of {drawn['of']} development requests",
             f"Beside every number: {candidate8.SAID}. A load cell in each hand, and a deliberate fingertip touch on the supporting surface up to 10 N is allowed. Delivered and strict count it as a collision. {candidate6.LIMITS}"]
    return "\n".join(text), dict(kept, decision=DECISION, gate=gate()["bar"], stands=stands, comparisons=[dict(z, number=k, column=ORDER[k - 1][1]) for k, z in all_.items()], targets=aims, lost=gone, cut_short=cut, copies=copies,
                                 secondary=[dict(z, group=what, what=c) for what, some in more for c, z in some], without_reread=dict(requests=again, comparisons=[dict(z, number=k) for k, z in without.items()]),
                                 pressed_above_10_N=hard, pressed_together=presses, assumes=taken)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("say", "jobs", "size", "read", "write"))
    ap.add_argument("names", nargs="*", help="jobs: one of the four sets; read: the batches of all four; size and write: see above")
    ap.add_argument("--out", type=Path, help="read: also the numbers, as JSON")
    a = ap.parse_args()
    try:
        if a.do == "say":
            print(SAY)
        elif a.do == "jobs":
            if len(a.names) != 1:
                raise ValueError(f"The list of which set, {' or '.join(SETS)}?")
            print("\n".join(map(json.dumps, jobs(*a.names))))
        elif a.do == "size":
            show(size(*a.names))
        elif a.do == "write":
            FILE.write_text("{\n" + ",\n".join(f" {json.dumps(k)}: {json.dumps(v)}" for k, v in plan(*a.names).items()) + "\n}\n")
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
