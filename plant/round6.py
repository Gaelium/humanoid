"""Round 6, the camera's failures: which requests each step is tried on, what was expected before any of them ran, and how its lists are read. Development only, everything simulated.

    python -m plant.round6 used               writes plant/jobs/used-g7-27dec.json: every public request that a job of the queue, of any track, or attempts.jsonl names (plant/unseen.py)
    python -m plant.round6 jobs STEP SIDE     the list of a step, one job per request and four conditions. SIDE is before or after. Entry score.run:one
    python -m plant.round6 plans STEP [known] planning alone on once01 and dev150, the tasks that the step can act on, five requests per job. Entry plant.round6:plans
    python -m plant.round6 same BATCH [B ...] these plans against the stored runs of the candidate of round 4 (p3h-r4, once01-r4): way, places to feel at, squeeze, seconds of thinking.
                                              B: the plans of steps that are kept already, which take the place of the stored ones
    python -m plant.round6 changed STEP SIDE BATCH [B ...]   the list of the requests that differ there
    python -m plant.round6 fresh STEP         planning alone on the requests drawn for a step, before and after. Entry plant.round6:plans
    python -m plant.round6 newly STEP BATCH   the list of those that are refused before and planned after
    python -m plant.round6 read BEFORE AFTER  what a step won and lost, by condition and by name

THE RULE OF THE DRAWS, written down on 27 December 2026 before any request was drawn. From the public sets homesthree (from index 60 on), homesfour and homesfive: drop every request in
used-g7-27dec.json, every one that an earlier step of this round took, and those in ELSEWHERE, which another study took. Order the rest of a task by sha256("round6|STEP|SET|INDEX") and take as
many as STEPS says, from the rooms it says. Nothing about a room, a program or a result goes into it. A request that is refused or fails for another reason stays in.

THE RULE FOR KEEPING A STEP, from the brief of 27 December 2026. Before and after run from one commit, conditions none, mid, firstbuild and firstbuild-high, delivered with touch. A step stays if it
wins more fresh requests than it loses at mid and firstbuild together and loses none at none. If it changes fewer than 3 fresh requests it is "not shown" and stays only when the plans on once01 and
dev150 change nowhere but where they should. BEFORE a step is the candidate of round 4 with the steps kept so far, AFTER the same with the step.
"""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

from . import candidate, unseen

USED = Path(__file__).resolve().parent / "jobs/used-g7-27dec.json"
FAMILIAR, UNFAMILIAR = ("same", "item"), ("room", "both")
ANY = FAMILIAR + UNFAMILIAR
STORED = dict(dev150="p3h-r4", once01="once01-r4")
ELSEWHERE = ()          # [(set, index), ...] of the study of plans of two hands against the sideways error

BOTH = "camera", "known"

# step: (switch, [(tasks, how many of each, rooms)], tasks that it can act on, controllers that it can act on)
STEPS = dict(
    force=(dict(force=True), [(("mug",), 8, ANY), (("shelf", "bowl", "plate", "bin"), 4, FAMILIAR), (("sink", "rack", "cup"), 4, ANY)], ("cup", "mug", "shelf", "sink", "rack", "bowl", "plate", "bin"), ("camera",)),
    unfold=(dict(unfold=True), [(("bowl", "plate", "bin"), 5, UNFAMILIAR), (("bowl", "plate", "bin"), 2, FAMILIAR)], ("bowl", "plate", "bin"), BOTH),
    stroke=(dict(stroke=True), [(("scrubber",), 8, ANY), (("palmbrush",), 4, ANY)], ("scrubber", "palmbrush"), BOTH),
    walls=(dict(walls=True), [(("mug",), 6, FAMILIAR)], ("cup", "bowl", "plate", "bin", "mug", "spoon", "block", "sink", "rack", "scrubber", "palmbrush", "handoff"), ("camera",)),
    stem=(dict(wide=dict(near=True, stem=True)), [(("spoon",), 13, UNFAMILIAR), (("spoon",), 8, FAMILIAR)], ("spoon",), ("camera",)),      # it could act with known too, and fell out there: p3j-stemdev
    force2=(dict(force=True), [(("bowl", "plate"), 4, FAMILIAR)], ("bowl", "plate"), ("camera",)),
    force3=(dict(force=True), [(("bowl", "plate"), 4, FAMILIAR)], ("bowl", "plate"), ("camera",)),
)
AGAIN = dict(force2="force", force3="force")        # a second and a third attempt of a step, after a repair, on requests of its own
KEPT = ("force", "unfold", "stroke", "walls", "stem")       # the steps that stay, in their order. A step stands here before its list has been read, so that the next one is tried on top of it, and goes when it falls out

EXPECTED = dict(
    force="""Written before the draw. 36 requests: 8 mugs, 4 each of sink, rack and cup, and 4 each of shelf, bowl, plate and bin in familiar rooms: in the others no shelf plans, and the unused dishes there are
kept for the next step. The way, the places to feel at and the seconds of thinking stay the same in all 36, so refused ones stay refused. Without errors nothing changes, 0 or 1 won. Of the mugs 3 to 5 fail today as a first build, and 2 or 3 of
them are won, one or two at mid as well. Of the other 28 one or two are won over mid and firstbuild together. Lost: none at none, at most one at mid or firstbuild. About two thirds of the 36
stay as they are. "No press above 10 N" rises with the mugs and may fall by one or two with dishes and bins, whose support is pressed harder.""",
    unfold="""Written before the draw. 21 requests: 5 each of bowl, plate and bin in unfamiliar rooms and 2 each in familiar ones, which should stay as they are. At least 15 of the 45 unused ones in
unfamiliar rooms stay for others. Of the 15 the camera refuses 5 to 9 today. Of these 4 to 7 plan now, all with a drive in, and 3 to 5 are won without errors, 3 to 5 at mid and 2 to 4 as a
first build. Lost: none. Nothing that plans today gets another way, but rounding in the compiled distances may change one. Seconds of thinking: about 11 to 22 for a dish that was refused, and fewer
than today for the others, whose checks are compiled now. On once01 the camera plans 2, 11, 47, 63, 71, 108, 116 and 137 new and dev150 116; a few with known as well.""",
    stroke="""Written before the draw. 12 requests, 8 scrubbers and 4 brushes. Nearly all of them get another plan, 160 mm of wiping in place of 136 or 150: of 23 development requests that were
looked at all planned it. Today 1 to 3 of the scrubbers miss the 120 mm as a first build, by slip and play. One or two of them are won over mid and firstbuild together, none without errors.
Brushes stay as they are, 8 of 8 over both conditions or the same as before. Lost: none; if one is lost, then because the longer way meets a canister. Runs get 1 to 5 s longer.""",
    walls="""Written before the draw. First planning alone, the 240 requests of once01 and dev150 whose tasks it can act on, familiar rooms and others. In most familiar rooms one or both partitions are
found now, but the way changes in at most 15 of the 240: they stand out of the way of nearly every plan. No place to feel at goes, no squeeze changes, nothing that plans is refused. once01 134
gets another way and is won. Then the requests that changed, before and after, and 6 fresh mugs in familiar rooms, of which 5 or 6 stay as they are. So few fresh changes that the step will most
likely be "not shown", and stay or go by the plans.""",
    stem="""Written before the draw. 21 spoons, the 13 unused ones in unfamiliar rooms and 8 in familiar ones, planned before and after; only those that are refused before and planned after are
simulated. The camera refuses 2 to 5 of them today, and 1 to 3 of these plan now. Nothing that plans today changes. It stays if at least one in three of the simulated ones is delivered at
mid. On once01 it plans 79 and 109 new, on dev150 nothing. It costs 20 to 100 s of standing still where it is asked.""",
    force2="""Written after p3j-force0 and p3j-force1 were read (cup homesthree 121 won, bowl homesfour 69 lost, presses up on dishes) and before this draw. The landing now eases the squeeze in the
same 0.13 s as before. 8 new dishes in familiar rooms, before and after, and the 8 dishes and bins of the first list once more after. bowl 69 is delivered again as a first build, and the presses of
plates homesfive 252 and homesfour 132 fall from 33 and 15 N to under 12. Of the 8 new ones 0 or 1 is won and none lost, and no more of them press above 10 N than before.""",
    force3="""Written after p3j-ease0, p3j-ease1 and p3j-ease1old were read (the faster ease changed nothing: 8 of 8 to 8 of 8 in all four conditions, no press above 10 N 4 to 2 as a first build,
bowl homesfour 69 still lost) and before this draw. The presses came from the grip, not from the landing. Now the squeeze is the usual one while the dish stands on something and 11 N in the air. 8 new
dishes in familiar rooms, before and after, and once more bowl homesfour 69 and once01 62. 69 is delivered again, 62 is won. Of the 8 none changes, and as many as before stay under 10 N, one more
or less.""",
)


def drawn(step):
    """[(set, index), ...] of a step. The steps before it in STEPS draw first."""
    from fable import g7
    from score.sets import G7
    gone, out = {(n, i) for n, x in json.loads(USED.read_text()).items() for i in x} | {tuple(x) for x in ELSEWHERE}, []
    every = [(n, r) for n in unseen.SETS for r in g7.requests(blocks=[G7.index(n)]) if r["index"] >= unseen.FROM.get(n, 0)]
    for name in STEPS:
        out = []
        for tasks, count, cells in STEPS[name][1]:
            for task in tasks:
                pool = sorted((hashlib.sha256(f"round6|{name}|{n}|{r['index']}".encode()).hexdigest(), n, r["index"]) for n, r in every
                              if r["task"] == task and r["cell"] in cells and (n, r["index"]) not in gone)
                out += [x[1:] for x in pool[:count]]
        gone |= set(out)
        if name == step:
            return out
    raise ValueError(f"No step {step}")


def planner(steps, controller="camera"):
    """The planner switches of round 4 with those of these steps that act there."""
    out = dict(candidate.PLANNER[controller])
    for name in steps:
        if controller in STEPS[name][3]:
            out.update(STEPS[name][0])
    return out


def sides(step, controller="camera"):
    step = AGAIN.get(step, step)
    done = [k for k in STEPS if k in KEPT and [*STEPS].index(k) < [*STEPS].index(step)]
    return dict(before=planner(done, controller), after=planner([*done, step], controller))


def jobs(step, side, these=None):
    for name, index in these if these is not None else drawn(step):
        yield dict(set=name, index=index, controller="camera", conditions=candidate.CONDITIONS, contacts="all", options=candidate.OPTIONS, planner=sides(step)[side])


def fresh(step, controller="camera", each=3):
    from score import sets
    for name in unseen.SETS:
        mine = sorted(i for n, i in drawn(step) if n == name)
        for task in STEPS[step][2]:
            these = [i for i in mine if sets.request(name, i)["task"] == task]
            for planned in sides(step, controller).values():
                for k in range(0, len(these), each):
                    yield dict(set=name, indices=these[k:k + each], task=task, controller=controller, planner=planned)


def newly(step, batch):
    from simq import store
    before, plan = sides(step)["before"], {}
    for x in store.results(batch):
        for r in x["record"]["plans"]:
            plan[x["params"]["set"], r["index"], x["params"]["planner"] == before] = r["refusal"]
    return sorted((n, i) for n, i, first in plan if first and plan[n, i, True] and plan[n, i, False] is None)


def planning(step, controller="camera", each=5):
    from robot.home_layout import FULL
    for name in STORED:
        for task in STEPS[step][2]:
            mine = [i for i in range(150) if FULL[i % 15] == task]
            for k in range(0, len(mine), each):
                yield dict(set=name, indices=mine[k:k + each], task=task, controller=controller, planner=sides(step, controller)["after"])


def plans(p):
    """Plans the requests of a job as score.run does, and says what came out. Nothing is simulated, and no error is drawn but the noise of the camera."""
    import time
    import bodies
    from score import conditions, controllers, run, sets
    out = []
    with bodies.using("outboard155"):
        for index in p["indices"]:
            q = sets.request(p["set"], index)
            if q["task"] != p["task"]:
                raise ValueError(f"{p['set']} {index} is a {q['task']}")
            case, t = controllers.brief(q, bodies.settings("outboard155", "broad"), 0), time.process_time()
            if p["controller"] == "camera":
                case["camera_mount"] = controllers.MOUNT
                given = controllers.picture(case, q["room"], conditions.hidden(sets.salt(p["set"]), q, "camera"))
            else:
                given = controllers.anonymous(q["room"]),
            t = time.process_time()
            x = getattr(controllers, p["controller"])(case, *given, **p["planner"])
            notes = x.prog.notes if x.prog is not None else {}
            out.append(dict(index=index, cell=q["cell"], refusal=x.refusal, path=run.sha(x.prog.recipe()) if x.prog is not None else None, effort=x.prog and float(x.prog.effort),
                            edge=(x.info.get("edge") or {}).get("places") if (x.info.get("edge") or {}).get("on") else None, think_s=notes.get("think_s"), seconds=x.prog and round(float(x.prog.duration), 2),
                            cpu_s=round(time.process_time() - t, 1), notes={k: v for k, v in notes.items() if k != "edge"}, info={k: v for k, v in x.info.items() if k not in ("ample", "edge")}))
    return dict(plans=out)


def stored(name, controller):
    """{index: (refusal, way, places to feel at, seconds of thinking)} of the candidate of round 4."""
    from simq import store
    out = {}
    for x in store.results(STORED[name]):
        p = x["params"]
        if p["set"] == name and p["controller"] == controller and p.get("planner") == candidate.PLANNER[controller]:
            r = x["record"]["runs"][0]
            m, edge = r["metrics"], r["metrics"].get("edge") or {}
            out[p["index"]] = dict(refusal=r["refusal"], path=r["hashes"].get("path"), edge=edge.get("places") if edge.get("on") else None, think_s=(m.get("notes") or {}).get("think_s"))
    return out


def same(batch, *kept, show=True):
    """-> [(set, index)] of the requests that are planned otherwise."""
    from simq import store
    old, count, rows, moved = {}, Counter(), 0, []
    for name in kept:
        for x in store.results(name):
            for r in x["record"]["plans"]:
                key = x["params"]["set"], x["params"]["controller"]
                if key not in old:
                    old[key] = stored(*key)
                old[key][r["index"]] = r
    for x in store.results(batch):
        p = x["params"]
        key = p["set"], p["controller"]
        if key not in old:
            old[key] = stored(*key)
        for new in (x["record"] or {}).get("plans", ()):
            was, rows = old[key][new["index"]], rows + 1
            differs = [k for k in ("refusal", "path", "edge") if was[k] != new[k]]
            slower = (new["think_s"] or 0.) - (was["think_s"] or 0.)
            count.update(differs), count.update(["squeeze"] * bool((new["info"].get("force") or {}).get("on")))
            moved += [(p["set"], new["index"])] * bool(differs)
            if show and (differs or abs(slower) > .02):
                print(*key, new["index"], p["task"], new["cell"], *(f"{k}: {str(was[k])[:12]} -> {str(new[k])[:12]};" for k in differs), f"thinks {was['think_s']} -> {new['think_s']} s,", f"squeeze {new['effort']}")
    if show:
        print(f"{rows} requests planned again. Other than stored: {dict(count) or 'nothing'}")
    return sorted(moved)


def read(before, after):
    """By condition: with touch and gentle before and after, won and lost by name, and what else moved."""
    from score import compare
    a, b = (compare.runs_of(n) for n in (before, after))
    keys = sorted(a.keys() & b.keys(), key=str)
    name = lambda k: f"{next(iter(b[k].values()))['request']['task']} {next(iter(b[k].values()))['request']['set']} {next(iter(b[k].values()))['request']['index']}"
    print(f"simulated, camera, {len(keys)} requests in both ({len(a)} and {len(b)})")
    for n in candidate.CONDITIONS:
        there = [k for k in keys if n in a[k] and n in b[k]]
        won = [[compare.judged(z[k][n], by=by) for k in there] for by in ("touch", "gentle") for z in (a, b)]
        print(f"{n:16s} with touch {sum(won[0])} -> {sum(won[1])} of {len(there)}, no press above 10 N {sum(won[2])} -> {sum(won[3])}; won: {', '.join(name(k) for k, x, y in zip(there, *won[:2]) if y > x) or '-'}; "
              f"lost: {', '.join(name(k) for k, x, y in zip(there, *won[:2]) if x > y) or '-'}")
    for z, side in ((a, "before"), (b, "after")):
        runs = [r for k in keys for r in z[k].values()]
        think = [(r["metrics"].get("notes") or {}).get("think_s", 0.) for r in runs if r["executed"]]
        print(f"{side:7s} refused {sum(r['refusal'] is not None for r in runs)} of {len(runs)} runs, longest run {max(r['metrics'].get('end_s') or 0. for r in runs):.0f} s, stands still {sum(think) / max(1, len(think)):.1f} s on average, {max(think, default=0.):.0f} s at most")
    moved = [name(k) for k in keys if next(iter(a[k].values()))["hashes"].get("path") != next(iter(b[k].values()))["hashes"].get("path")]
    print(f"another way in {len(moved)}: {', '.join(moved) or '-'}")


if __name__ == "__main__":
    what, *given = sys.argv[1:]
    if what == "used":
        USED.write_text(json.dumps(unseen.used()) + "\n")
    elif what in ("jobs", "plans", "fresh", "changed", "newly"):
        lists = dict(jobs=jobs, plans=planning, fresh=fresh, changed=lambda step, side, *batches: jobs(step, side, same(*batches, show=False)), newly=lambda step, batch: jobs(step, "after", newly(step, batch)))
        for job in lists[what](*given):
            print(json.dumps(job))
    else:
        dict(same=same, read=read)[what](*given)
