"""The body decision table, built from data files only.

    python -m bodies.table                                      costs, planning screen, no success yet
    python -m simq results BATCH > runs.jsonl
    python -m bodies.table --runs runs.jsonl [--condition NAME] with delivered success of the comparison
    python -m bodies.table --json

Delivered success stays empty until runs of every body exist. The rule of the brief is applied only then:
recommend the cheapest body that costs less than the best one, delivers within 5 points of it and lands under
5,000 dollars with a 10 percent reserve. A planning screen is never used in its place.
Buying is the owner's decision.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

from . import BODIES, cost
from .model import DATA, SPEC

WAITING = "waiting for the comparison runs"


def runs(lines, condition=None):
    """run/1 records from simq result lines, or bare ones."""
    for line in lines:
        row = json.loads(line)
        answer = row.get("record", row) or {}
        for r in answer.get("runs", [answer]):
            if r.get("format") == "run/1" and (condition is None or r["condition"]["name"] == condition):
                yield r


def delivered(records):
    """Per body: delivered / asked, by familiarity and task. A refusal counts as not delivered."""
    seen = {}
    for r in records:
        if r["source"] != "sim":
            raise ValueError("Real and simulated runs do not go into one table")
        if r["refusal"] == "other" and r["metrics"].get("body", {}).get("no_dynamics"):
            raise ValueError(f"{r['body']} has a plan for {r['request']['task']} {r['request']['index']} but no physics model")
        q = r["request"]
        key = (r["condition"]["name"], q["set"], q["index"])
        mine = seen.setdefault(r["body"], {})
        if key in mine:
            raise ValueError(f"{r['body']} has two results for {key}: choose one batch, controller and condition")
        mine[key] = r
    setups = {(r["controller"], json.dumps(r["options"], sort_keys=True), r["hand"]) for b in seen.values() for r in b.values()}
    if len(setups) > 1:
        raise ValueError(f"Bodies ran with different controllers, options or hands: {sorted(setups)}")
    asked = [set(b) for b in seen.values()]
    if any(a != asked[0] for a in asked):
        raise ValueError("Bodies ran different requests")
    out = {}
    for body, rows in seen.items():
        count = lambda keep: [sum(r["delivered"] for r in rows.values() if keep(r)), sum(1 for r in rows.values() if keep(r))]
        out[body] = dict(delivered=count(lambda r: True), strict=[sum(r["strict"] for r in rows.values()), len(rows)],
                         familiar=count(lambda r: r["request"]["familiar"]), unfamiliar=count(lambda r: not r["request"]["familiar"]),
                         refusals=dict(Counter(r["refusal"] for r in rows.values() if r["refusal"])),
                         never={t: n for t in sorted({r["request"]["task"] for r in rows.values()})
                                for k, n in [count(lambda r: r["request"]["task"] == t)] if not k})
    return out


def rule(rows, points, ceiling):
    """(name or None, reason) under the brief's rule. ``rows``: body -> dict(rate, delivered_usd, with_reserve)."""
    if any(r["rate"] is None for r in rows.values()):
        return None, WAITING
    best = max(rows, key=lambda b: (rows[b]["rate"], -rows[b]["delivered_usd"]))
    near = [b for b, r in rows.items() if b != best and r["delivered_usd"] < rows[best]["delivered_usd"]
            and 100. * (rows[best]["rate"] - r["rate"]) <= points + 1e-9 and r["with_reserve"] < ceiling]
    if not near:
        return None, f"no cheaper body is within {points} points of {best} and under {ceiling} dollars with the reserve"
    pick = min(near, key=lambda b: rows[b]["delivered_usd"])
    return pick, f"cheaper than {best}, within {points} points of it and under {ceiling} dollars with the reserve"


def build(records=()):
    rates = cost.rates()
    success = delivered(records)
    unknown = set(success) - set(BODIES)
    if unknown:
        raise ValueError(f"Unknown bodies {sorted(unknown)}")
    path = DATA / "screen.json"
    screen = json.loads(path.read_text()) if path.exists() else dict(bodies={})
    rows = {}
    for body in BODIES:
        money, plan = cost.total(body), screen["bodies"].get(f"{body}/broad", {})
        found = success.get(body)
        rows[body] = dict(
            title=SPEC[body]["title"], commercial_use=SPEC[body]["commercial_use"], success=found,
            rate=found["delivered"][0] / found["delivered"][1] if found else None,
            planned=[plan["planned"], plan["asked"]] if plan else None, cannot_plan=plan.get("cannot"),
            cannot_reach=plan.get("cannot_even_without_weight"),
            delivered_usd=float(money["delivered"]), with_reserve=float(money["with_reserve"]), under_ceiling=money["under"],
            unconfirmed=[money["unconfirmed_lines"], money["lines"], float(money["unconfirmed_usd"])],
            no_confirmed_price=[r["id"] for r in cost.lines(body) if r["basis"] != "listing"])
    pick, why = rule(rows, rates["points_from_best"], rates["ceiling_usd"])
    if pick and not rows[pick]["commercial_use"]:
        why += "; its licence bans commercial use, so only if the design is never sold"
    return dict(rows=rows, recommend=pick, why=why, screen={k: v for k, v in screen.items() if k != "bodies"},
                scope=rates["scope"], tax=float(rates["sales_tax"]), duty_china=float(rates["duty_china"]),
                reserve=float(rates["reserve"]))


def show(t):
    share = lambda x: "-" if not x else f"{x[0]}/{x[1]}"
    print(f"{'body':17} {'delivered':>10} {'familiar':>9} {'unfamiliar':>10} {'planned':>8} {'cost':>9} {'+reserve':>9} "
          f"{'unconfirmed':>11}  no plan for")
    for body, r in t["rows"].items():
        s = r["success"] or {}
        print(f"{body:17} {share(s.get('delivered')):>10} {share(s.get('familiar')):>9} {share(s.get('unfamiliar')):>10} "
              f"{share(r['planned']):>8} {r['delivered_usd']:>9,.2f} {r['with_reserve']:>9,.2f} "
              f"{r['unconfirmed'][0]:>4}/{r['unconfirmed'][1]:<3} l.  {' '.join(r['cannot_plan'] or []) or '-'}"
              f"{'' if r['commercial_use'] else '  [no commercial use]'}")
    print(f"Recommendation: {t['recommend'] or 'none'} ({t['why']})")
    print(f"Simulation only. Cost with {t['tax']:.0%} tax, {t['duty_china']:.1%} duty on lines from China; reserve {t['reserve']:.0%}.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs")
    ap.add_argument("--condition")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    t = build(list(runs(Path(a.runs).read_text().splitlines(), a.condition)) if a.runs else ())
    print(json.dumps(t, indent=1)) if a.json else show(t)


if __name__ == "__main__":
    main()
