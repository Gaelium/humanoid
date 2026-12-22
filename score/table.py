"""The baseline table from finished batches: counts of requests with Wilson 95% intervals, and the ranking of causes.

    python -m score.table BATCH [BATCH ...]                 simq batches or files of result lines
    python -m score.table BATCH --out score/results/X.json  also the numbers and one compact row per run

Every request is counted, refused ones too. "doubt" counts delivered runs in which the contact model overlapped by
more than 5 mm (deep_contact). "touch" is delivered_with_touch at the limit of score/verdict.py; --touch-n recomputes it.
"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

from fable.compare import wilson

from . import verdict

ROOMS = (("familiar", (True,)), ("unfamiliar", (False,)), ("all", (True, False)))


def lines(name):
    if Path(name).is_file():
        return [json.loads(x) for x in Path(name).read_text().splitlines() if x.strip()]
    from simq import store
    return store.results(name)


def load(names):
    """-> (runs, jobs without a result). A run that appears twice is an error, not an average."""
    runs, bad, seen = [], [], set()
    for name in names:
        for x in lines(name):
            if x["status"] != "done":
                bad.append(dict(params=x["params"], status=x["status"], error=(x.get("error") or "")[-300:]))
                continue
            for r in x["record"]["runs"]:
                key = (who(r), r["condition"]["name"], r["request"]["set"], r["request"]["index"])
                if key in seen:
                    raise ValueError(f"{key} is there twice")
                seen.add(key)
                runs.append(dict(r, commit=x.get("commit"), machine=x.get("machine")))
    return runs, bad


def who(r):
    more = [f"{k}={json.dumps(v)}" for k, v in sorted(r["options"].items())]
    more += [r["body"]] * (r["body"] != "outboard155") + [r["hand"]] * (r["hand"] != "broad")
    return " ".join([r["controller"], *more])


def cell(rs):
    n = len(rs)
    out = dict(n=n, ran=sum(r["executed"] for r in rs), delivered=sum(r["delivered"] for r in rs),
               strict=sum(r["strict"] for r in rs), touch=sum(r["delivered_with_touch"] for r in rs),
               doubt=sum(r["delivered"] and "deep_contact" in r["events"] for r in rs))
    return dict(out, wilson95=[round(x, 4) for x in wilson(out["delivered"], n)], causes=dict(Counter(
        r["cause"] for r in rs if not r["delivered"]).most_common()))


def summary(runs):
    groups = defaultdict(list)
    for r in runs:
        groups[who(r), r["condition"]["name"]].append(r)
    out = []
    for (name, condition), rs in groups.items():
        for rooms, kinds in ROOMS:
            part = [r for r in rs if r["request"]["familiar"] in kinds]
            if part:
                tasks = {t: cell([r for r in part if r["request"]["task"] == t]) for t in dict.fromkeys(r["request"]["task"] for r in part)}
                out.append(dict(controller=name, condition=condition, rooms=rooms, **cell(part), tasks=tasks))
    return out


def ranking(rows):
    """Causes over all runs of one controller, with the number of runs that went wrong."""
    total = defaultdict(Counter)
    for z in rows:
        if z["rooms"] == "all":
            total[z["controller"]].update(z["causes"])
    return {k: dict(v.most_common()) for k, v in total.items()}


def text(rows, runs, bad):
    commits = sorted({(r["commit"] or "?")[:9] for r in runs})
    out = [f"{len(runs)} simulated runs, sets {sorted({r['request']['set'] for r in runs})}, commits {commits}, "
           f"{len(bad)} jobs without a result", "",
           f"{'controller':22s}{'condition':17s}{'rooms':12s}{'delivered':>10s}  {'95%':11s}{'strict':>8s}{'touch':>8s}{'doubt':>6s}{'refused':>8s}  causes of the rest"]
    for z in rows:
        lo, hi = z["wilson95"]
        causes = ", ".join(f"{k} {v}" for k, v in z["causes"].items())
        out.append(f"{z['controller'][:21]:22s}{z['condition']:17s}{z['rooms']:12s}{z['delivered']:>5d}/{z['n']:<4d}  "
                   f"{100 * lo:3.0f}-{100 * hi:<3.0f}%   {z['strict']:>7d}{z['touch']:>8d}{z['doubt']:>6d}{z['n'] - z['ran']:>8d}  {causes}")
    out += ["", "delivered of n by task, familiar + unfamiliar rooms"]
    heads = list(dict.fromkeys((z["controller"], z["condition"]) for z in rows))
    find = {(z["controller"], z["condition"], z["rooms"]): z["tasks"] for z in rows}
    for i, h in enumerate(heads):
        out.append(f"  [{i + 1}] {h[0]}, {h[1]}")
    out.append(f"{'':11s}" + "".join(f"{f'[{i + 1}]':>14s}" for i in range(len(heads))))
    for t in dict.fromkeys(r["request"]["task"] for r in runs):
        parts = []
        for h in heads:
            z = [find.get((*h, rooms), {}).get(t) for rooms in ("familiar", "unfamiliar")]
            parts.append(" + ".join(f"{x['delivered']}/{x['n']}" if x else "-" for x in z).rjust(14))
        out.append(f"{t:11s}" + "".join(parts))
    out += ["", "ranking of causes over all conditions listed"]
    out += [f"  {k}: " + ", ".join(f"{c} {n}" for c, n in v.items()) for k, v in ranking(rows).items()]
    return "\n".join(out)


def compact(r):
    m, seen = r["metrics"], r["metrics"].get("observed") or {}
    return dict(controller=who(r), condition=r["condition"]["name"], **{k: r["request"][k] for k in ("set", "index", "task", "cell")},
                **{k: r[k] for k in ("executed", "delivered", "strict", "delivered_with_touch", "cause", "refusal", "events")},
                stage=m.get("stage"), end_mm=m.get("end_mm"), touch_N=(seen.get("touch") or {}).get("peak_N"),
                drop_mm=(seen.get("drop") or {}).get("fall_mm"), interference=m.get("interference"), final=r["hashes"].get("final"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--touch-n", type=float, help="another fingertip limit in N")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    runs, bad = load(a.batches)
    if a.touch_n is not None:
        verdict.TOUCH_N = a.touch_n
        for r in runs:
            r["delivered_with_touch"] = verdict.delivered_with_touch(r)
    rows = summary(runs)
    print(text(rows, runs, bad))
    for x in bad:
        print("NO RESULT", x)
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        data = dict(batches=a.batches, commits=sorted({r["commit"] or "" for r in runs}), machines=sorted({r["machine"] or "" for r in runs}),
                    touch_limit_N=verdict.TOUCH_N, simulated=True, table=rows, causes=ranking(rows), jobs_without_result=bad)
        body = json.dumps(data, indent=1)[:-2] + ',\n "runs": [\n' + ",\n".join(json.dumps(compact(r)) for r in runs) + "\n]}\n"
        json.loads(body)
        a.out.write_text(body)


if __name__ == "__main__":
    main()
