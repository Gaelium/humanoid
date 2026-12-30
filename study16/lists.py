"""The job lists of study 16 and how they are read. Entry score.run:one, --timeout 7200. Everything simulated, camera, body outboard155, the four open development sets.

    python -m study16.lists keep BATCH          writes study16/acts.json from the finished list of study16.arms: on which requests each step acts, and the program of candidate 7 there
    python -m study16.lists alone|five|over|only|other|bundle|level|lean|rest|mugs        prints the jobs
    python -m study16.lists read ARM BATCH ...  won and lost by name and condition, presses above 10 N, refusals, thinking and seconds, against the stored runs of round 6
    python -m study16.lists same BATCH          do the runs of candidate 7 on bowls, plates, bins, mugs and refused requests (p3l-r7) end as those of round 6? It may be unfinished
    python -m study16.lists sofar ARM BASE BATCH ...    an estimate of what gate prints, before BASE is finished
    python -m study16.lists gate ARM BASE BATCH ...     the 600 requests: runs of BASE (p3l-r7) where the arm changes nothing, its own runs where it does. BASE has to be finished

WHICH RUNS, fixed on 29 December 2026 after the planning list and before any of them ran. A run is worth a job only where program, squeeze or place to feel differ from candidate 7, so:
  alone    far on its 10 requests, near on its 18, both and shelf on every request without a plan that they plan. Decides whether each step wins more than it loses on its own
  five     all five without the settings of press2, on the requests where they do together what none of them does alone. Elsewhere the run of the one step that acts is the run of the five. Decides whether
           they disturb each other
  over     over on its 43 requests
           Asked for in two parts, because the queue is long: the 27 on which over alone is all that the five do (``only``), which the count of the five needs, and the other 16 later (``other``)
  bundle   the five with the settings of press2, on every request on which one of the five acts
  level    the five and of press only the part for bowls in level hands (LEVEL in study16/arms.py), on every bowl in level hands. Added on 29 December before any run of this study had a result. Decides whether far can
           stand without the rest of press2. EXPECTED: the deliveries of the five, and above 10 N half as many as they have on these bowls
  lean     that without over, where over changes what the others do. Added on 30 December, after over, five and level had been read, so it is chosen with the runs known. Decides whether over belongs into a
           bundle. EXPECTED: the deliveries of the five with level give or take 2 of 32 runs, and as many above 10 N give or take 3. Where near and over both act, near alone stands for it; on the plates that only both plans, both alone
  rest     the settings of press2 where none of the five acts: dishes and bins that no stored run with these settings covers, and those of CONTROLS that one covers, to see that it still holds. For the gate count alone
  mugs     the same for mugs, on which press2 only drives in 2 s slower. Asked for last
EXPECTED, written before any run, delivered with touch, runs won less lost, none / mid / firstbuild / firstbuild-high: far 0 / +5 / +8 / +2 and about 11 more runs above 10 N; near 0 / 0 / +4 / +1; over 0 / 0 / +2 / 0 and
about 6 fewer above 10 N; both +3 / +3 / +1 / +3; shelf +3 / +3 / +3 / +3; the five together +6 / +10 / +15 / +8, about 10 more above 10 N; with press2 the same deliveries give or take 2, and far fewer above 10 N. That is less
than the sums, because over and near win the same plates.
"""
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

from plant import candidate7, trial7
from robot.home_layout import FULL

from . import arms

ACTS = Path(__file__).resolve().parent / "acts.json"
HOME = lambda i: FULL[i % len(FULL)]
CONTROLS = ("bowl", 2), ("plate", 2), ("mug", 1), ("bin", 1)       # requests in ``rest`` that a stored run covers already
# stored lists with the settings of press or press2 on the open sets. Bowls, plates and mugs do with press2 what they did with press (plant/plan7.json), bins only with the settings of press2
COVERED = dict(dish=("p3k-press-after", "p3k-press-after2"), bin=("p3n-tr5",))


def keep(batch):
    from simq import store
    lines = [*store.results(batch)]
    if bad := [x["status"] for x in lines if x["status"] != "done"]:
        raise ValueError(f"{len(bad)} jobs of {batch} have no result: {bad}")
    rows = sorted((r for x in lines for r in x["record"]["plans"]), key=lambda r: (r["set"], r["index"]))
    for r in rows:                              # the arm "both" of arms.FEELS is far and over together, so what all five do
        if r.get("feels"):
            r["feels"]["five"] = r["feels"].pop("both")
    if {(r["set"], r["index"]) for r in rows} != {k for _, k in arms.asked()}:
        raise ValueError(f"{batch} is not the whole list")
    def own(r):
        """Do all five together do something else than the one step that acts? far with over looks farther out than over alone, and a dish that only both can plan is felt for beside it like any other."""
        f = r.get("feels") or {}
        return len(r["acts"]) > 1 or bool(r["acts"]) and f.get("five") != f.get(r["acts"][0] if r["acts"][0] in ("far", "over") else "c7")
    slim = [dict({k: r.get(k) for k in ("set", "index", "task", "familiar", "refusal", "holds", "path", "acts", "five")}, own=own(r)) for r in rows]
    ACTS.write_text("[\n" + ",\n".join(" " + json.dumps(r) for r in slim) + "\n]\n")
    print({k: sum(k in r["acts"] for r in slim) for k in arms.FIVE}, len(slim))


def acts():
    """{(set, index): [steps that act]}"""
    return {(r["set"], r["index"]): r["acts"] for r in json.loads(ACTS.read_text()) if r["acts"]}


def alike():
    """{(set, index)} on which the five together do what the one step that acts does alone."""
    return {(r["set"], r["index"]) for r in json.loads(ACTS.read_text()) if r["acts"] and not r["own"]}


def job(name, key):
    return dict(set=key[0], index=key[1], controller="camera", conditions=list(candidate7.CONDITIONS), contacts="all", **arms.arm(name))


def covered(kind):
    """{(set, index)} of the open sets with a stored run of the settings of press2, whole in four conditions."""
    out = set()
    for batch in COVERED[kind]:
        for p, status, _, _, runs in candidate7.lines(batch):
            if status == "done" and p["set"] in arms.SETS and len(runs) == 4 and (HOME(p["index"]) == "bin") == (kind == "bin"):
                out.add((p["set"], p["index"]))
    return out


def rest():
    planned = {k[:2] for k, r in candidate7.stored().items() if not r["refusal"]}
    hit, have = acts(), covered("dish") | covered("bin")
    pool = sorted(k for k in planned if HOME(k[1]) in ("bowl", "plate", "bin", "mug") and k not in hit)
    old = [k for task, n in CONTROLS for k in [x for x in pool if x in have and HOME(x[1]) == task][:n]]
    return old + [k for k in pool if k not in have]


def level():
    return [(r["set"], r["index"]) for r in json.loads(ACTS.read_text()) if r["task"] == "bowl" and str(r["holds"]).startswith("level")]


def lean():
    """Where over acts and no run of one step alone stands for the others: bowls in level hands, and where far and near act both."""
    return [k for k, on in acts().items() if "over" in on and (k in level() or {"far", "near"} <= set(on))]


def alone():
    return [(s, k) for s in ("far", "near", "both", "shelf") for k, on in acts().items() if s in on]


LISTS = dict(alone=lambda: [job(s, k) for s, k in alone()], over=lambda: [job("over", k) for k, on in acts().items() if "over" in on], only=lambda: [job("over", k) for k, on in acts().items() if on == ["over"] and k in alike()],
             other=lambda: [job("over", k) for k, on in acts().items() if "over" in on and not (on == ["over"] and k in alike())], five=lambda: [job("five", k) for k in acts() if k not in alike()],
             level=lambda: [job("five+level", k) for k in level()], bundle=lambda: [job("five+press2", k) for k in acts()], rest=lambda: [job("press2", k) for k in rest() if HOME(k[1]) != "mug"],
             lean=lambda: [job("lean+level", k) for k in lean()], mugs=lambda: [job("press2", k) for k in rest() if HOME(k[1]) == "mug"])


# --- reading ------------------------------------------------------------------------------------------
def side(p):
    """The name of the arm that a job ran."""
    text = lambda a: json.dumps([a["options"], a["planner"]], sort_keys=True)
    return next((n for n in arms.ARMS if text(json.loads(json.dumps(arms.arm(n)))) == text(p)), None)


def runs(*batches):
    """{arm: {(set, index, condition): row}}. A job without a result is told, not counted."""
    out = defaultdict(dict)
    for batch in batches:
        for p, status, tries, commit, got in candidate7.lines(batch):
            if status != "done":
                print(f"NO RESULT: {batch} {p['set']} {p['index']} {side(p)} {status} after {tries} tries")
            out[side(p)].update({(p["set"], p["index"], c): r for c, r in got.items()})
    return out


def whole(name, got):
    """The runs of an arm on every request on which one of its steps acts: its own, and for the five those of the single step where only that one acts."""
    out = dict(got.get(name, {}))
    if name in ("five", "five+level"):          # LEVEL changes nothing but the bowls of the list level, which are all among the 59
        out = dict(got.get("five", {}))
        for k, on in acts().items():
            if k in alike():
                out.update({(*k, c): r for (s, i, c), r in got.get(on[0], {}).items() if (s, i) == k})
        out.update(got.get(name, {}))
    if name == "lean+level":
        out = {}
        for k, on in acts().items():
            on = [x for x in on if x != "over"]
            source = "lean+level" if k in lean() else "five+level" if k in level() else on[0] if len(on) == 1 else "five" if on else None
            out.update({(*k, c): r for (s, i, c), r in got.get(source, {}).items() if (s, i) == k})
    if name == "four":                          # the five without far. Where near and over both act beside far (2 plates) nobody ran the two together: near alone stands for them
        out = {k: r for k, r in whole("five", got).items() if "far" not in acts()[k[:2]]}
        for k, on in acts().items():
            rest = [x for x in on if x != "far"]
            if len(rest) < len(on) and rest:
                out.update({(*k, c): r for (s, i, c), r in got[rest[-1] if "near" not in rest else "near"].items() if (s, i) == k})
    return out


def show(name, a, b):
    """a, b: stored runs and those of the arm. Prints and returns the counts."""
    keys = sorted(k for k in b if k in a)
    call = lambda k: f"{b[k]['task']} {k[0]} {k[1]}"
    print(f"\n{name}: {len({k[:2] for k in keys})} requests, {Counter(b[k]['task'] for k in keys if k[2] == 'none')}, familiar {len({k[:2] for k in keys if b[k]['familiar']})}")
    total = [0, 0]
    for c in candidate7.CONDITIONS:
        z = candidate7.count(a, b, [k for k in keys if k[2] == c])
        total = [x + y for x, y in zip(total, z["above_10N"])]
        print(f"  {c}: with touch {z['touch'][0]} -> {z['touch'][1]} of {z['of']}, above 10 N {z['above_10N'][0]} -> {z['above_10N'][1]}; won {', '.join(map(call, z['won'])) or '-'}; LOST "
              + (", ".join(f"{call(k)} ({b[k]['refusal'] or b[k]['cause']}: {b[k]['first']})" for k in z["lost"]) or "-"))
    both = [k for k in keys if a[k]["ok"] and b[k]["ok"]]
    new = [k for k in keys if b[k]["refusal"] and not a[k]["refusal"]]
    think = lambda z: sum(z[k]["think_s"] for k in keys) / max(1, len(keys))
    print(f"  above 10 N in sum {total[0]} -> {total[1]} of {len(keys)} runs; newly refused {len(new)}; broken {sum(bool(b[k]['broke']) for k in keys)}; thinking {think(a):.1f} -> {think(b):.1f} s, most {max((b[k]['think_s'] for k in keys), default=0):.0f}; "
          + (f"where both deliver ({len(both)} runs) {sum(b[k]['end_s'] - a[k]['end_s'] for k in both) / len(both):+.1f} s, longest run {max(b[k]['end_s'] for k in both):.0f} s" if both else ""))


def same(batch):
    old, new = candidate7.stored(), runs(batch)["c7"]
    keys = [k for k in new if HOME(k[1]) in ("bowl", "plate", "bin", "mug") or old[k]["refusal"]]
    odd = [k for k in keys if (old[k]["final"], old[k]["ok"], old[k]["refusal"]) != (new[k]["final"], new[k]["ok"], new[k]["refusal"])]
    print(f"{len(keys) - len(odd)} of {len(keys)} runs of {batch} on these requests end as in round 6; others: {odd}")


def elsewhere(got):
    """What the settings of press2 do where none of the five acts, from the stored runs and the list ``rest``. Mugs without a run stay as they are."""
    out = {}
    for kind, names in COVERED.items():
        for batch in names:
            for p, status, _, _, x in candidate7.lines(batch):
                if status == "done" and p["set"] in arms.SETS and HOME(p["index"]) in (("bin",) if kind == "bin" else ("bowl", "plate", "mug")):
                    out.update({(p["set"], p["index"], c): r for c, r in x.items()})
    return {**out, **got.get("press2", {})}


def ran(p):
    """Does this job of a study run candidate 7 on the open request, as far as its task goes? Its steps touch one task each, so a run of round 6 with the step of that task is one of candidate 7."""
    o, q = p.get("options") or {}, p["planner"] if isinstance(p.get("planner"), dict) else {}
    part = lambda x, k: x.get(k) if isinstance(x, dict) else None
    return dict(palmbrush=q.get("dry") is True, handoff=part(o.get("centre"), "share") == .03 and part(q.get("force"), "box") == 20, scrubber=bool(q.get("loft")), cup=bool(q.get("deeper")), mug=bool(q.get("deeper")),
                spoon=bool(q.get("handle") and q.get("reread"))).get(HOME(p["index"]), False)


STUDIES = "s10-first", "s10-way", "p3k-hits-share", "p3k-hits-loft3", "p3l-step7a", "p3l-step7c"       # the runs of candidate 7's steps on open requests, in the form that it has


def sofar(name, base, *batches):
    """The same count while the list of the base isn't finished: its finished runs, then those of STUDIES, then those of round 6. An estimate, and no gate."""
    old, got = candidate7.stored(), runs(*batches)
    b, new = dict(old), {}
    for batch in STUDIES:
        for p, status, _, _, x in candidate7.lines(batch):
            if status == "done" and p.get("set") in arms.SETS and ran(p):
                new.update({(p["set"], p["index"], c): r for c, r in x.items()})
    done = runs(base)["c7"]
    print(f"\nESTIMATE. Candidate 7: {len({k[:2] for k in done})} requests from {base}, {len({k[:2] for k in new} - {k[:2] for k in done})} more from the studies of its steps, the others as in round 6")
    b.update(new)
    b.update(done)
    for what, c in (("candidate 7", b), (name, {**b, **(elsewhere(got) if name == "five+press2" else {}), **whole(name, got)})):
        candidate7.compare(old, c, candidate7.CONDITIONS, title=f"{what}, all four sets, ")
        for good, text in candidate7.judge(old, c):
            print(f"  {'met   ' if good else 'MISSED'} {text}")


def gate(name, base, *batches):
    """The bars of the lead, from runs. Every request on which the arm changes nothing keeps its run of candidate 7."""
    old, a, got = candidate7.stored(), runs(base)["c7"], runs(*batches)
    if len(a) != 2400:
        raise ValueError(f"{base} is not finished: {len(a)} of 2400 runs")
    b = {**a, **(elsewhere(got) if name == "five+press2" else {})}
    mine = whole(name, got)
    lack = [k for k in acts() if (*k, "none") not in mine]
    b.update(mine)
    print(f"\n{name} on the 600 requests, put together from runs: {len({k[:2] for k in mine})} requests from its own lists, {len(lack)} on which it acts have no run {lack or ''}")
    candidate7.compare(old, b, candidate7.CONDITIONS, title="all four sets, ")
    for good, text in candidate7.judge(old, b):
        print(f"  {'met   ' if good else 'MISSED'} {text}")


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    if what in LISTS:
        for x in LISTS[what]():
            print(json.dumps(x))
    elif what == "keep":
        keep(*given)
    elif what == "read":
        old, got = candidate7.stored(), runs(*given[1:])
        for n in given[0].split(","):
            show(n, old, whole(n, got))
    elif what in ("same", "gate", "sofar"):
        dict(same=same, gate=gate, sofar=sofar)[what](*given)
    else:
        print(__doc__)
