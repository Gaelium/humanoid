"""How the lists of check_round6/lists.py are read: from the raw lines of the queue, without score.table and plant/round6.py. Simulated.

    python -m check_round6.read new        before against after, by condition, with names
    python -m check_round6.read again      chk4g-full against p3j-r6, chk4g-off against once01-r4 and p3h-r4: final states and every measured field but computing times
    python -m check_round6.read air        chk4g-air against p3j-force0
    python -m check_round6.read rough      chk4g-rough"""
import json
import sys

from simq import store

CLOCKS = {"plan_s", "sim_s", "make_s", "step_max_ms", "step_max_at", "steps_s"}
CONDITIONS = "none", "mid", "firstbuild", "firstbuild-high"


def runs(batch, planner=None, wanted=None):
    out, last = {}, {}
    with open(store.HOME / "results" / (batch + ".jsonl")) as f:            # once01-r4 has 213 MB: line by line
        for line in f:
            x = json.loads(line)
            if planner and x["params"].get("planner") not in planner or wanted and (x["params"]["set"], x["params"]["index"]) not in wanted:
                continue
            last[x["job"]] = x
    for x in last.values():
        assert x["status"] == "done", (batch, x["job"], x["status"])
        for r in x["record"]["runs"]:
            out[r["request"]["set"], r["request"]["index"], r["controller"], r["condition"]["name"]] = r
    return out


def bare(x):
    return {k: bare(v) for k, v in x.items() if k not in CLOCKS} if isinstance(x, dict) else [bare(v) for v in x] if isinstance(x, list) else x


def gentle(r):
    return r["delivered_with_touch"] and (not r["executed"] or ((r["metrics"].get("press") or {}).get("peak_N") or 0.) <= 10.)


def name(k, r):
    return f"{r['request']['task']} {k[0]} {k[1]}{'' if r['request']['familiar'] else ' (unfamiliar)'}"


def pair(a, b):
    for c in CONDITIONS:
        ks = sorted(k for k in b if k[3] == c)
        t = lambda z, q: sum(bool(q(z[k])) for k in ks)
        w = lambda r: r["delivered_with_touch"]
        rows = [("with touch", w), ("no press above 10 N", gentle), ("any touch fails", lambda r: r["delivered"]), ("strict", lambda r: r["strict"]), ("refused", lambda r: r["refusal"])]
        print(f"{c} of {len(ks)}:", ", ".join(f"{n} {t(a, q)} -> {t(b, q)}" for n, q in rows))
        print("   won ", "; ".join(f"{name(k, b[k])} [{a[k]['cause']}{' ' + a[k]['refusal'] if a[k]['refusal'] else ''}]" for k in ks if w(b[k]) and not w(a[k])) or "-")
        print("   lost", "; ".join(f"{name(k, b[k])} [{b[k]['cause']}]" for k in ks if w(a[k]) and not w(b[k])) or "-")
        print("   not delivered after:", "; ".join(f"{name(k, b[k])} [{b[k]['cause']}{' ' + b[k]['refusal'] if b[k]['refusal'] else ''}]" for k in ks if not w(b[k])) or "-")
    for z, side in ((a, "before"), (b, "after")):
        ran = [z[k] for k in b if z[k]["executed"]]
        think = [(r["metrics"].get("notes") or {}).get("think_s", 0.) for r in ran]
        print(f"{side}: {len(ran)} runs moved, longest {max(r['metrics']['end_s'] for r in ran):.0f} s, stands still {sum(think) / len(think):.1f} s on average, {max(think):.0f} at most; "
              f"delivered with a press above 10 N {sum(bool(r['delivered_with_touch'] and not gentle(r)) for r in ran)}, the hardest {max(((r['metrics'].get('press') or {}).get('peak_N') or 0.) for r in ran if r['delivered_with_touch']):.1f} N")


def main(what):
    from plant import candidate, candidate6
    if what == "new":
        pair(runs("chk4g-new0"), runs("chk4g-new1"))
    elif what == "air":
        b = runs("chk4g-air")
        pair({k: r for k, r in runs("p3j-force0").items() if k in b}, b)
        first = runs("p3j-force1")
        for k in sorted(b):
            if k[3] == "firstbuild":
                print(name(k, b[k]), *(f"{(r['metrics'].get('press') or {}).get('peak_N')} N" for r in (first[k], b[k])))
    elif what == "again":
        b = runs("chk4g-full")
        a = runs("p3j-r6", wanted={k[:2] for k in b})
        same("chk4g-full against p3j-r6", a, b)
        b, a = runs("chk4g-off"), {}
        for n in ("once01-r4", "p3h-r4"):
            a.update(runs(n, planner=[*candidate.PLANNER.values()], wanted={k[:2] for k in b}))
        for c in ("camera", "known"):
            same(f"{c}, chk4g-off against once01-r4 and p3h-r4", a, {k: r for k, r in b.items() if k[2] == c})
    else:
        for k, r in sorted(runs("chk4g-rough").items()):
            m = r["metrics"]
            print(name(k, r), k[3], r["delivered_with_touch"], r["cause"], r["refusal"], r["events"][:4], [(z["thing"], z["part"], z["phase"], round(z["peak_N"])) for z in m.get("hits") or ()][:3])


def same(title, a, b):
    both = [k for k in b if k in a]
    ran = [k for k in both if b[k]["executed"]]
    fields = [k for k in both if bare(a[k]["metrics"]) == bare(b[k]["metrics"]) and a[k]["events"] == b[k]["events"]]
    print(f"{title}: {len(both)} of {len(b)} runs found in both, {len(ran)} moved. Same final state {sum(a[k]['hashes'].get('final') == b[k]['hashes'].get('final') for k in ran)} of {len(ran)}, "
          f"same way {sum(a[k]['hashes'].get('path') == b[k]['hashes'].get('path') for k in both)}, same verdicts {sum(all(a[k][v] == b[k][v] for v in ('delivered_with_touch', 'delivered', 'strict', 'refusal', 'cause')) for k in both)}, "
          f"every measured field but computing times {len(fields)}")
    for k in both:
        if k not in fields:
            x, y = bare(a[k]["metrics"]), bare(b[k]["metrics"])
            print("   other:", k, [q for q in {*x, *y} if x.get(q) != y.get(q)][:8])


if __name__ == "__main__":
    main(*sys.argv[1:])
