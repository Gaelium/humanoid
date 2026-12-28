"""The second candidate of package 3: the one of round 4 (plant/candidate.py, verified on once01, and not changed here) with the steps of round 6 that were kept (plant/round6.py). Its lists and
how the full one is read. For the camera only: known keeps the planner of round 4. The claim about it, its lists and its reader stand in plant/claimed6.py. Everything simulated.

    python -m plant.candidate6 full           camera, once01 and dev150, four conditions, 300 jobs
    python -m plant.candidate6 known          the same requests with known and what was TRIED there, unfold and stroke, mid and firstbuild, 300 jobs. That was p3j-r6k: 1 run won and 3 lost of
                                              600, so the lead put known back to round 4 (28 December 2026). force and walls answer what only the camera does not know, and stem fell out with known
    python -m plant.candidate6 read BATCH [known]    p3j-r6, or p3j-r6k known, against the stored runs of round 4 (once01-r4, p3h-r4): by set, condition, room and task, won and lost by name, and the gates of the brief of 27 December 2026
    python -m plant.candidate6 say            what stands beside every number of this candidate, SAY below

What the fresh requests showed, camera, before and after from one commit (attempts.jsonl has all counts): unfold is shown. force, stroke, walls and stem changed fewer than three of them each, so they
are NOT SHOWN and stay because the plans on once01 and dev150 change nowhere but where they should. stem rests on three development spoons alone, of which one was delivered at mid.

What stands beside every number: SAY and the sentences of ASSUMES in score/controllers.py that the record of a run names.
"""
from collections import Counter
import json
import sys

from . import candidate, round6

NAME = "p3j-r6"
PLANNER = dict(camera=dict(candidate.PLANNER["camera"], force=True, unfold=True, stroke=True, walls=True, wide=dict(near=True, stem=True)),
               known=candidate.PLANNER["known"])
TRIED = dict(known=dict(candidate.PLANNER["known"], unfold=True, stroke=True))      # in p3j-r6k, and not kept
RAN = dict(PLANNER, **TRIED)                    # what the lists full and known ask for
SETS = "once01", "dev150"
CONDITIONS = dict(camera=candidate.CONDITIONS, known=["mid", "firstbuild"])
GATES = dict(once01=dict(mid=133, firstbuild=122), dev150=dict(mid=134, firstbuild=125))        # delivered with touch of 150, camera: under any of these no claim is asked for
LIMITS = ("The force reading is an ideal one, and the part of the simulated wrist that tilts weighs 92 g. The drawn wrist is heavier: hardware/hand/manifest.json, wrist, pitching. "
          "No article can break in the simulation, so 22 N on a thin cup is untested. The wipe of 160 mm answers the scorer's limit of 120 mm. The tops of side counters are taken as level where the picture "
          "does not show them, and the ends of the worktop and the place of the draining board are the measures of the simulated kitchens. Partitions beside the back wall are taken as flat and upright, as "
          "this generator draws them, and the switch walls looks for them up to 0.92 m from the middle. In 22 of the 300 development rooms, all familiar, they stand farther out, up to 0.96 m, and it does not "
          "look for those.")
SAY = ("Simulated, one generator of rooms, body outboard155, both sets known to the authors of every step. Delivered runs in which the article was pressed on its support with more than 10 N went from "
       "60 to 110 of 1200 on these two sets, camera, four conditions. " + LIMITS)


def jobs(controller="camera"):
    for name in SETS:
        for index in range(150):
            yield dict(set=name, index=index, controller=controller, conditions=CONDITIONS[controller], contacts="all", options=candidate.OPTIONS, planner=RAN[controller])


def stored(name, controller):
    """{(index, condition): run} of the candidate of round 4."""
    from score import table
    runs, _ = table.load([round6.STORED[name]], table.ODD)
    return {(r["request"]["index"], r["condition"]["name"]): r for r in runs
            if r["request"]["set"] == name and r["controller"] == controller and r["options"].get("planner") == candidate.PLANNER[controller]}


def read(batch, controller="camera"):
    from score import compare, table
    runs, bad = table.load([batch], table.ODD)
    print(f"{batch}: {len(runs)} runs, {len(bad)} jobs without a result, commits {sorted({r['commit'][:9] for r in runs})}, {controller}, simulated")
    good = True
    for name in SETS:
        new, old = {(r["request"]["index"], r["condition"]["name"]): r for r in runs
                    if r["request"]["set"] == name and r["controller"] == controller and r["options"].get("planner") == RAN[controller]}, stored(name, controller)
        for n in CONDITIONS[controller]:
            keys = sorted(k for k in new if k[1] == n and k in old)
            a, b = ({k: compare.judged(z[k], by="touch") for k in keys} for z in (old, new))
            soft = [sum(compare.judged(z[k], by="gentle") for k in keys) for z in (old, new)]
            task = lambda k: new[k]["request"]["task"]
            change = Counter()
            for k in keys:
                change[task(k)] += b[k] - a[k]
            label = lambda ks: ", ".join(f"{task(k)} {k[0]}" for k in ks) or "-"
            homes = ["+".join(str(sum(z[k] for k in keys if (new[k]["request"]["cell"] in round6.FAMILIAR) == home)) for home in (True, False)) for z in (a, b)]
            gate = GATES[name].get(n) if controller == "camera" else None
            print(f"\n{name} {n}: with touch {sum(a.values())} -> {sum(b.values())} of {len(keys)} (familiar+unfamiliar {homes[0]} -> {homes[1]}), no press above 10 N {soft[0]} -> {soft[1]}"
                  + (f", gate {gate}: {'met' if sum(b.values()) >= gate else 'MISSED'}" if gate else ""))
            print(f"  won  {label([k for k in keys if b[k] > a[k]])}\n  lost {label([k for k in keys if a[k] > b[k]])}")
            print(f"  by task {', '.join(f'{t} {v:+d}' for t, v in sorted(change.items()) if v) or 'no change'}")
            if n == "none" and min(change.values(), default=0) < 0:
                good = False
                print("  GATE MISSED: a task delivers less without errors")
            good &= not gate or sum(b.values()) >= gate
        for z, side in ((old, "round 4"), (new, "round 6")):
            ran = [r for k, r in z.items() if k in new and k in old and r["executed"]]
            think = [(r["metrics"].get("notes") or {}).get("think_s", 0.) for r in ran]
            print(f"  {name} {side}: longest run {max(r['metrics'].get('end_s') or 0. for r in ran):.0f} s, stands still {sum(think) / len(think):.1f} s on average, {max(think):.0f} s at most, {len(ran)} runs that moved")
    if controller == "camera":
        print(f"\nall gates {'met' if good else 'NOT met'}")


if __name__ == "__main__":
    what, *given = sys.argv[1:]
    if what == "say":
        print(SAY)
    elif what in ("full", "known"):
        for job in jobs("camera" if what == "full" else "known"):
            print(json.dumps(job))
    else:
        read(*given)
