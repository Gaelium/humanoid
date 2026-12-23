"""Fifth check: does the join of the last commit (52965fc) still make the very rows of base03, which an earlier commit wrote? Nothing is written."""
import copy

from score import grazes

from .rows import runs

old, new = runs("base02"), runs("base03")
found, lost = grazes.scanned(["pkg2-r4graze"])
same = 0
for k, r in old.items():
    before = copy.deepcopy(r)
    z, known = grazes.rejudge(r, found.get(grazes.key(r)))
    same += z == new[k] and known and r == before
print("rows equal to base03:", same, "of", len(old), "| scan jobs lost", lost)
