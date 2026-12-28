"""Job lists of this study: camera, the candidate of round 6 (plant/candidate6.py) with one switch more, four conditions, entry score.run:one. "before" is the stored run of round 6, which has the same
program bit for bit where the switch is off: p3j-r6, once02-r6 and once03-r6.

    python -m study10.jobs first > jobs.jsonl

first, fixed on 28 December 2026 before any of its runs but three smoke runs of dry (once03 59 at firstbuild and firstbuild-high, dev150 59 at firstbuild: delivered). DECIDES whether two switches go to the next round.
  dry     every palm brush whose program changes, found by planning alone: 11 of 40. Stored: delivered at firstbuild 5 of 11, everywhere else 11 of 11. EXPECTED at firstbuild 10 or 11, nothing lost.
  far     every dish that has no place to feel today and gets one: 9 of 10. Stored: firstbuild 0 of 9, mid 4, none 9, firstbuild-high 7. EXPECTED at firstbuild 6 to 8, at mid 8. dev150 3 and once02 3 run
          into the table on the way in at firstbuild before anything is felt, so maybe not those two. The seven others that were not in int-study9 are fresh for this idea: once03 2, 47, 62, 107, 137.
"""
import json
import sys

from plant import candidate, candidate6

CONDITIONS = ["none", "mid", "firstbuild", "firstbuild-high"]
DRY = [("dev150", 14), ("dev150", 59), ("dev150", 74), ("once01", 59), ("once01", 74), ("once02", 74), ("once02", 149), ("once03", 14), ("once03", 59), ("once03", 74), ("once03", 149)]
FAR = [("dev150", 47), ("once01", 47), ("once03", 2), ("once03", 47), ("once03", 62), ("once03", 107), ("once03", 137), ("dev150", 3), ("once02", 3)]
WAYS = dict(dry=dict(planner=dict(dry=True)), far=dict(feel=dict(far=True)))


def job(name, index, *ways, conditions=CONDITIONS):
    planner, options = dict(candidate6.PLANNER["camera"]), json.loads(json.dumps(candidate.OPTIONS))
    for w in ways:
        planner.update(WAYS[w].get("planner", {}))
        options.update({k: dict(options[k], **v) if isinstance(options.get(k), dict) else v for k, v in WAYS[w].items() if k != "planner"})
    return dict(set=name, index=index, controller="camera", conditions=conditions, contacts="all", options=options, planner=planner)


LISTS = dict(first=lambda: [job(*x, "dry") for x in DRY] + [job(*x, "far") for x in FAR])

if __name__ == "__main__":
    for x in LISTS[sys.argv[1]]():
        print(json.dumps(x))
