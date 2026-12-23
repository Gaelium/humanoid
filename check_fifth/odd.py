"""Fifth check: which rows of base03 differ from my own list of hits, and in what do the job lines differ from base02? No simulation."""
from .rows import rows, runs

a, b = rows("base02"), rows("base03")
key = lambda x: (x["params"]["controller"], x["params"]["index"])
print("job ids", list(a)[:3], list(b)[:3], "| lines", len(a), len(b))
x, y = {key(v): v for v in a.values()}, {key(v): v for v in b.values()}
print("same jobs", x.keys() == y.keys(), "| params equal", sum(x[k]["params"] == y[k]["params"] for k in x), "of", len(x))
k = next(iter(x))
print("fields of a line, only old", x[k].keys() - y[k].keys(), "only new", y[k].keys() - x[k].keys(), "changed", {n for k in x for n in x[k].keys() & y[k].keys() if n != "record" and x[k][n] != y[k][n]})
print("replay and the rest of the record equal", sum({n: v for n, v in x[k]["record"].items() if n != "runs"} == {n: v for n, v in y[k]["record"].items() if n != "runs"} for k in x))
new = runs("base03")
for s in rows("pkg2-r4graze").values():
    for g in s["record"]["grazes"]:
        k = g["controller"], g["index"], g["condition"]
        mine = [z for z in g["kept"] if z["kind"] != "tip" and z["peak_N"] > 10.]
        his = new[k]["metrics"]["hits"]
        p = lambda z: (z["part"], z["thing"], z["start"], z["peak_N"])
        if [p(z) for z in mine] != [p(z) for z in his]:
            print(k, len(mine), len(his), new[k]["metrics"]["hit_count"], "same set", set(map(p, mine)) == set(map(p, his)), [(p(u), p(v)) for u, v in zip(mine, his) if p(u) != p(v)][:2])
