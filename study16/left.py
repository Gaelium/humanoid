"""How many public requests nobody has run yet, by task, for a trial of far, near, over, both and shelf. Counted by names alone: nothing is planned, drawn or run here.

    python -m study16.left

What counts as run, and the counting, stand in plant/unused.py since round 8. Beside it stands how many of those left were planned in a trial of round 7, by the lists of the queue: their plans are known to a file,
their results to nobody.
"""
from collections import Counter

from plant.unused import left, planned, pool, run          # noqa: F401  run is read by others

TASKS = "bowl", "plate", "bin", "mug", "shelf", "cup", "sink", "rack", "block"


if __name__ == "__main__":
    every, free, seen = pool(), left(), planned()
    for home in ("fresh7", "homes"):
        mine = lambda k: (k[0] == "fresh7") == (home == "fresh7")
        print(f"{home}: task, left of all (familiar + unfamiliar), of those left already planned in round 7")
        for t in TASKS:
            some = [k for k in free if mine(k) and free[k][0] == t]
            n = Counter(free[k][1] for k in some)
            print(f"  {t:6s} {len(some)} of {sum(mine(k) and v[0] == t for k, v in every.items())} ({n[True]} + {n[False]}), planned {sum(k in seen for k in some)}")
