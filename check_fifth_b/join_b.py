"""Does the committed join make the very rows of the new base03 again from base02 and the two scans? Nothing is written."""
import copy

from check_fifth.rows import rows, runs
from score import grazes

old, new = runs("base02"), runs("base03")
found, lost = grazes.scanned(["pkg2-r4graze", "pkg2-r6finger"])
same = 0
for k, r in old.items():
    z, known = grazes.rejudge(copy.deepcopy(r), found.get(grazes.key(r)))
    same += z == new[k] and known
print("rows equal to base03:", same, "of", len(old), "| scan jobs lost", lost)
late = {(z["controller"], z["index"], z["condition"]): z for x in rows("pkg2-r6finger").values() for z in x["record"]["grazes"]}
print("second scan:", len(late), "runs,", len({k[:2] for k in late}), "jobs, final as base02", sum(z["final"] == old[k]["hashes"]["final"] for k, z in late.items()))
first = {(z["controller"], z["index"], z["condition"]): z for x in rows("pkg2-r4graze").values() for z in x["record"]["grazes"]}
pair = lambda z: any(y["part"][2:] == "pad" == y["thing"][2:] for y in z["kept"])
f = {k for k, z in first.items() if pair(z)}
print("first scan: runs with finger on finger", len(f), "in", len({k[:2] for k in f}), "jobs | of these jobs not scanned again:", {k[:2] for k in f} - {k[:2] for k in late}, "| lists cut in the first scan", sum(len(z["kept"]) < sum(z["number"].values()) for z in first.values()))
