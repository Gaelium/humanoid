"""Study 22, the third and last form of sight: which requests, and into which half each goes. Simulated, camera controller, USED requests only.

    python -m study22.lists names                 the groups and halves, names only
    python -m study22.lists jobs GROUP [HALF]     the jobs, GROUP: built, gate. Entry study22.loop:one, --track pkg3 --priority 25 --timeout 7200

WRITTEN DOWN AND COMMITTED ON 1 JANUARY 2027 BEFORE A LINE OF THE THIRD FORM WAS WRITTEN. The two lists of the gate of candidate 8 (p3r-r8, p3r-r8-turned) had been read by then, by the lead and by the author of this file.
loses       every request of the four open sets that candidate 8 delivers without errors and doesn't deliver under mid, firstbuild or firstbuild-turned. Without the four shelves, which get no sight, and without the four
            hand-overs of which every lost run was let go 25 to 35 mm from the goal of the scorer (once03 70, 85, 130, 145): by the orders of the lead those are no losses to mend. 45 requests
delivers    as many that candidate 8 delivers in all six conditions: for each of loses one of the same task and, where there is one left, of the same kind of room, in the order of sha256("study22|SET|INDEX")
built       requests of study 18 and of round 9 on which the form is built and its faults are looked for: the bowls and plates with a hand that feels beside them whose stored runs have both older forms, and one hand-over. They belong
            to neither half and no count over them is one
THE HALVES go by requests: loses and delivers each by themselves, by task and then by sha256("study22|SET|INDEX"), alternately into find and check.
THE BAR, written on 1 January 2027 before one run of the third form in the loop had ended: counted once on the half check of loses and delivers together (22 and 22 requests, each in six conditions, beside the stored runs of candidate 8) the form
has to win more runs than it loses in the conditions with injected errors, none of the two cameras, moved and turned, may come out with fewer delivered runs than candidate 8, and delivered runs above 10 N may not be more.
What it does on the other half is told beside it and decides nothing. 44 requests of which half were picked because candidate 8 loses them lean towards a win by chance: a run that hangs on a hair falls the other way in any change.
A SECOND READING, written after the half find was read (s22-find) and before a run of the half check (s22-check) had begun: on find the form won 18 runs and lost 4 on articles other than bowls and plates, and on these two it won 4 and lost 13, 10 of
these because the dish slips between hands that stand right while it is carried. So the half check is read a second time without bowls and plates, which then keep the sight of candidate 8. It is a second look at the same data and no bar: the bar above
is read on all requests.
WHAT CAME OUT, read once on 1 January 2027 (s22-check; python -m study22.where bar s22-check). THE BAR IS MET: with errors 25 runs won and 2 lost, moved camera 108 to 123 of 132 delivered, turned camera 60 to 68 of 88, above 10 N 21 to 18 of all.
The half find would have MISSED the same bar: won 22, lost 17, moved 117 to 115 of 138, turned 68 to 75 of 92, above 10 N 30 to 33. Without errors 44 to 43 of 44 and 46 to 46 of 46: lost is cup once03 15.
The second reading, without bowls and plates: won 20, lost 1, but above 10 N 4 to 7, so by the words of the bar it would be missed by its presses, as on find (8 to 14). On bowls and plates both halves together won 9 and lost 14.
All 47 runs won belong to the group loses, which was picked for its losses; in the group delivers, 45 of 490 requests, nothing can be won, and the form lost 5 of 225 runs with errors. What it would do on all 600 requests is not known (where.py gate is an estimate).
The stored looks of study 18 keep their own halves (study18/lists.py), those of round 9 go by the same rule as above.
"""
import functools
import hashlib
import json
import sys

from plant import candidate8

SIX = ["none", "mid", "firstbuild", "firstbuild-high", "mid-turned", "firstbuild-turned"]
LOST = "mid", "firstbuild", "firstbuild-turned"
GOAL = {("once03", i) for i in (70, 85, 130, 145)}
STORED = "p3r-r8", "p3r-r8-turned"
BUILT = {("fresh7", 43): "s18-second1", ("fresh7", 23): "r9-try", ("homesfour", 128): "r9-second", ("fresh7", 88): "r9-second", ("fresh7", 106): "r9-second", ("homesthree", 160): "r9-second"}


def sha(name, index):
    return hashlib.sha256(f"study22|{name}|{index}".encode()).hexdigest()


@functools.lru_cache(None)
def gate():
    """{(set, index): {condition: row of plant.candidate8}} of the two lists of the gate"""
    out = {}
    for batch in STORED:
        for p, _, _, _, rows in candidate8.lines(batch):
            out.setdefault((p["set"], p["index"]), {}).update(rows)
    return out


def groups():
    """{"loses" or "delivers": {(set, index): task}}"""
    all_ = gate()
    task = {k: v["none"]["task"] for k, v in all_.items()}
    order = sorted(all_, key=lambda k: sha(*k))
    loses = [k for k in order if all_[k]["none"]["ok"] and not all(all_[k][c]["ok"] for c in LOST) and task[k] != "shelf" and k not in GOAL]
    good, taken = [k for k in order if all(all_[k][c]["ok"] for c in SIX)], []
    for k in loses:
        some = [x for x in good if task[x] == task[k] and x not in taken]
        taken.append(next((x for x in some if all_[x]["none"]["familiar"] == all_[k]["none"]["familiar"]), some[0]))
    return dict(loses={k: task[k] for k in loses}, delivers={k: task[k] for k in taken})


def halves(some):
    """{(set, index): task} -> {(set, index): "find" or "check"}"""
    return {k: ("find", "check")[n % 2] for n, k in enumerate(sorted(some, key=lambda k: (some[k], sha(*k))))}


if __name__ == "__main__":
    what, *more = sys.argv[1:] or ["help"]
    if what == "names":
        for group, some in groups().items():
            half = halves(some)
            for h in ("find", "check"):
                print(f"{group}, {h}, {sum(v == h for v in half.values())}: " + ", ".join(f"{some[k]} {k[0]} {k[1]}" for k in half if half[k] == h))
    elif what == "jobs":
        from . import loop
        for p in loop.jobs(*more):
            print(json.dumps(p))
    else:
        print(__doc__)
