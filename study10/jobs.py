"""Job lists of this study: camera, the candidate of round 6 (plant/candidate6.py) with one switch more, four conditions, entry score.run:one. "before" is the stored run of round 6, which has the same
program bit for bit where the switch is off: p3j-r6, once02-r6 and once03-r6.

    python -m study10.jobs first > jobs.jsonl

first, fixed on 28 December 2026 before any of its runs but three smoke runs of dry (once03 59 at firstbuild and firstbuild-high, dev150 59 at firstbuild: delivered). DECIDES whether two switches go to the next round.
  dry     every palm brush whose program changes, found by planning alone: 11 of 40. Stored: delivered at firstbuild 5 of 11, everywhere else 11 of 11. EXPECTED at firstbuild 10 or 11, nothing lost.
  far     every dish that has no place to feel today and gets one: 9 of 10. Stored: firstbuild 0 of 9, mid 4, none 9, firstbuild-high 7. EXPECTED at firstbuild 6 to 8, at mid 8. dev150 3 and once02 3 run
          into the table on the way in at firstbuild before anything is felt, so maybe not those two. The seven others that were not in int-study9 are fresh for this idea: once03 2, 47, 62, 107, 137.

second, fixed after eight smoke runs at firstbuild (deeper: dev150 45, dev150 105, once02 105 delivered, once03 45 as before; near with 16 N: once02 62 lost at mid and firstbuild, once03 48 delivered). DECIDES
whether deeper and over go to the next round.
  deeper  every level hold on a round article with the ends of the pads: 9 of the 10 among 600 requests (dev150 84 fails for a cabinet it doesn't see). Stored: firstbuild 6 of 9, firstbuild-high 6, none and mid 9.
          EXPECTED 9 of 9 everywhere.
  over    with far, so both as the next round would take them. 43 of the 77 dishes that feel today go another way or to another place. Here: all five of them that are lost at firstbuild, once01 3, once02 48 (the feeling
          hand pushes the plate with 90 N), once03 48 (slips), 63 (palm on a partition), 138 (64 N); the five that are delivered after a press above 10 N on the way to the place, once02 63, 78, 123, once03 93,
          dev150 137; the four others that get another place, once01 48, 63, 108, 137; and two that rise to the same place and had nothing wrong, once01 2, dev150 48. EXPECTED once02 48 and once03 138 won, fewer
          presses, nothing lost. Before this list one smoke run each of once03 138 (delivered) and once01 3 (lost as before), and one of once02 48 that led to the rule for hands that can't rise.

again, fixed while "second" was waiting and after six smoke runs of its requests at firstbuild. Entry study10.again:one, which draws other hidden errors for the same request. DECIDES whether the steps win because of
the errors that they were built on. The requests that round 6 loses at firstbuild and that a smoke run or the first list wins with the switch, for dry one of each set: 17, each before and after, under firstbuild,
          firstbuild-high and rough (15 mm and 9 mm). EXPECTED at firstbuild and firstbuild-high at least 14 of 17 after, 5 to 9 before; at rough after at least 8.
"""
import json
import sys

from plant import candidate, candidate6

CONDITIONS = ["none", "mid", "firstbuild", "firstbuild-high"]
DRY = [("dev150", 14), ("dev150", 59), ("dev150", 74), ("once01", 59), ("once01", 74), ("once02", 74), ("once02", 149), ("once03", 14), ("once03", 59), ("once03", 74), ("once03", 149)]
FAR = [("dev150", 47), ("once01", 47), ("once03", 2), ("once03", 47), ("once03", 62), ("once03", 107), ("once03", 137), ("dev150", 3), ("once02", 3)]
DEEPER = [("dev150", 45), ("dev150", 105), ("dev150", 106), ("once01", 129), ("once02", 46), ("once02", 105), ("once02", 136), ("once03", 9), ("once03", 45)]
OVER = [("once01", 3), ("once02", 48), ("once03", 48), ("once03", 63), ("once03", 138), ("once02", 63), ("once02", 78), ("once02", 123), ("once03", 93), ("dev150", 137), ("once01", 48), ("once01", 63), ("once01", 108),
        ("once01", 137), ("once01", 2), ("dev150", 48)]
AGAIN = [(x, "dry") for x in DRY if x in (("dev150", 59), ("once01", 59), ("once02", 74), ("once03", 59))] + [(x, "far") for x in FAR if x != ("dev150", 3)] + [(x, "deeper") for x in DEEPER if x[1] == 105 or x == ("dev150", 45)] + \
        [(x, "over") for x in (("once02", 48), ("once03", 138))]
NEAR = [("dev150", 2), ("dev150", 3), ("dev150", 107), ("once01", 3), ("once01", 48), ("once01", 62), ("once01", 63), ("once01", 138), ("once02", 3), ("once02", 47), ("once02", 48), ("once02", 62), ("once02", 137), ("once02", 138),
        ("once03", 3), ("once03", 48), ("once03", 63), ("once03", 138)]      # all dishes of the 600 whose hands stand 135 or 158 degrees apart. Written down, never submitted: only smoke runs so far
WAYS = dict(near=dict(planner=dict(force=dict(near=22.))), dry=dict(planner=dict(dry=True)), far=dict(feel=dict(far=True)), deeper=dict(planner=dict(deeper=True)), over=dict(feel=dict(over=True)))


def job(name, index, *ways, conditions=CONDITIONS):
    planner, options = dict(candidate6.PLANNER["camera"]), json.loads(json.dumps(candidate.OPTIONS))
    for w in ways:
        planner.update(WAYS[w].get("planner", {}))
        options.update({k: dict(options[k], **v) if isinstance(options.get(k), dict) else v for k, v in WAYS[w].items() if k != "planner"})
    return dict(set=name, index=index, controller="camera", conditions=conditions, contacts="all", options=options, planner=planner)


def again():
    other = dict(conditions=["firstbuild", "firstbuild-high", "rough"])
    return [dict(j, draw=1) for x, w in AGAIN for j in (job(*x, **other), job(*x, *(("far", "over") if w == "over" else (w,)), **other))]


LISTS = dict(near=lambda: [job(*x, "near") for x in NEAR], again=again, first=lambda: [job(*x, "dry") for x in DRY] + [job(*x, "far") for x in FAR], second=lambda: [job(*x, "deeper") for x in DEEPER] + [job(*x, "far", "over") for x in OVER])

if __name__ == "__main__":
    for x in LISTS[sys.argv[1]]():
        print(json.dumps(x))
