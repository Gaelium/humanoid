"""The body decision table, built from data files only.

    python -m bodies.table                                      costs, planning screen, no success yet
    python -m simq results BATCH > runs.jsonl
    python -m bodies.table --runs runs.jsonl --condition mid --controller known       with delivered success of the comparison
    python -m bodies.table --hand-usd 144                       the common hand and wrist of the bill of December, with another price for the goods of the pair of hands
    python -m bodies.table --json

Success is package 2's headline, delivered with touch: a deliberate fingertip touch on the support is allowed up to
the force limit of score/verdict.py. Plain delivered and strict stand beside it. All three stay empty until runs of
every body exist, and a planning screen is never used in their place. All bodies are judged by one rule for hard hits, and the output says
by which (``one_rule``). The rule of the brief is applied only then:
of the bodies cheaper than the present one, recommend the cheapest that is within 5 points of the best body and
lands under 5,000 dollars with a 10 percent reserve. Buying is the owner's decision.
Costs are those of the robot as it is drawn (bodies/cost.py), also beside runs of the simpler robot with the common hand and wrist.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

from . import ROBOTS, cost
from .model import DATA, SPEC

WAITING = "waiting for the comparison runs"
STRAIGHT = ("The planner drives the base straight ahead only, in every plan on every body. That costs the five-axis arm of xlerobot most, because it "
            "cannot choose the heading of its hand: in the separate check 4 of 10 hand poses it was refused came within reach once the base could "
            "turn by up to 34 degrees (single poses, collisions not checked). So its count of plans is partly the planner's.")
PRESENT = "outboard155"


def runs(lines, condition=None, controller=None):
    """run/1 records from simq result lines, or bare ones."""
    for line in lines:
        row = json.loads(line)
        answer = row.get("record", row) or {}
        for r in answer.get("runs", [answer]):
            if r.get("format") == "run/1" and condition in (None, r["condition"]["name"]) and controller in (None, r["controller"]):
                yield r


def one_rule(runs, compared=None):
    """One rule on every side, as score.compare has it. When one of the runs that are ``compared`` (all, unless named) was made before hard hits or pushes counted
    and does not know its own, every run is judged without that rule (score/verdict.py). -> (runs, a sentence that says by which)"""
    from score import table, verdict
    runs = list(runs)
    compared = runs if compared is None else compared
    (_, old), rule = table.even(compared), table.newest(compared)
    runs = [verdict.by(r, rule) for r in runs]
    if not rule:
        return runs, old
    z = table.hard(compared)
    where = "; ".join(f"{k}: {', '.join(map(str, v))}" for k, v in z["taken_from"].items())
    return runs, f"Hits above {z['limit_N']:g} N, however short, count on every side: they took {z['taken']} of {z['runs']} executed runs from the headline" + f" ({where})" * bool(where) + f". {old}" * bool(old)


def success(records):
    """Per body: runs that made it / asked, by familiarity and task. A refusal counts as a miss."""
    seen = {}
    for r in records:
        if r["source"] != "sim":
            raise ValueError("Real and simulated runs do not go into one table")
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
        count = lambda keep, what="delivered_with_touch": [sum(r[what] for r in rows.values() if keep(r)),
                                                           sum(1 for r in rows.values() if keep(r))]
        everything = lambda r: True
        out[body] = dict(with_touch=count(everything), delivered=count(everything, "delivered"), strict=count(everything, "strict"),
                         familiar=count(lambda r: r["request"]["familiar"]), unfamiliar=count(lambda r: not r["request"]["familiar"]),
                         refusals=dict(Counter(r["refusal"] for r in rows.values() if r["refusal"])),
                         never={t: n for t in sorted({r["request"]["task"] for r in rows.values()})
                                for k, n in [count(lambda r: r["request"]["task"] == t)] if not k})
    return out


def rule(rows, points, ceiling, present=PRESENT):
    """(name or None, reason) under the brief's rule. ``rows``: body -> dict(rate, delivered_usd, with_reserve)."""
    if any(r["rate"] is None for r in rows.values()):
        return None, WAITING
    best = max(rows, key=lambda b: (rows[b]["rate"], -rows[b]["delivered_usd"]))
    near = [b for b, r in rows.items() if r["delivered_usd"] < rows[present]["delivered_usd"]
            and 100. * (rows[best]["rate"] - r["rate"]) <= points + 1e-9 and r["with_reserve"] < ceiling]
    if not near:
        return None, f"no body cheaper than {present} is within {points} points of {best} and under {ceiling} dollars with the reserve"
    pick = min(near, key=lambda b: rows[b]["delivered_usd"])
    where = "the best body" if pick == best else f"within {points} points of {best}"
    return pick, f"cheaper than {present}, {where} and under {ceiling} dollars with the reserve"


def build(records=(), hand_usd=None):
    rates, records = cost.rates(), list(records)
    records, hits = one_rule(records) if records else (records, None)
    results = success(records)
    unknown = set(results) - set(ROBOTS)
    if unknown:
        raise ValueError(f"Unknown bodies {sorted(unknown)}")
    path = DATA / "screen.json"
    screen = json.loads(path.read_text()) if path.exists() else dict(bodies={})
    rows = {}
    for body in ROBOTS:
        money, plan = cost.total(body, hand_usd, drawn=hand_usd is None), screen["bodies"].get(f"{body}/broad", {})
        found = results.get(body)
        rows[body] = dict(
            **{k: SPEC[body][k] for k in ("title", "commercial_use", "licence", "licence_link", "licence_read")},
            licence_duties=SPEC[body].get("licence_duties", []), licence_by_repository=SPEC[body].get("licence_by_repository", []),
            flatters=SPEC[body]["flatters"], success=found,
            rate=found["with_touch"][0] / found["with_touch"][1] if found else None,
            planned=[plan["planned"], plan["asked"]] if plan else None, cannot_plan=plan.get("cannot"),
            cannot_reach=plan.get("cannot_even_without_weight"),
            delivered_usd=float(money["delivered"]), with_reserve=float(money["with_reserve"]), under_ceiling=money["under"],
            reserve_range=[float(x) for x in money["reserve_range"]],
            unconfirmed=[money["unconfirmed_lines"], money["lines"], float(money["unconfirmed_usd"])],
            no_confirmed_price=[r["id"] for r in cost.lines(body, drawn=hand_usd is None) if not r["confirmed"]])
    pick, why = rule(rows, rates["points_from_best"], rates["ceiling_usd"])
    if pick and not rows[pick]["commercial_use"]:
        why += "; its licence bans commercial use, so only if the design is never sold"
    return dict(rows=rows, recommend=pick, why=why, base=STRAIGHT, hits=hits, cost_rules=rates["rules"], screen={k: v for k, v in screen.items() if k != "bodies"},
                hand_usd=hand_usd, points=rates["points_from_best"], ceiling=rates["ceiling_usd"], scope=rates["scope"], tax=float(rates["sales_tax"]), duty_china=float(rates["duty_china"]),
                duty_range=[float(rates["duty_low"]), float(rates["duty_high"])],
                reserve=float(rates["reserve"]))


def show(t):
    share = lambda x: "-" if not x else f"{x[0]}/{x[1]}"
    print(f"{'body':17} {'with touch':>10} {'delivered':>9} {'strict':>7} {'planned':>8} {'cost':>9} {'+reserve':>9} "
          f"{'unconfirmed':>11}  {'may be sold':11}  no plan for")
    for body, r in t["rows"].items():
        s = r["success"] or {}
        print(f"{body:17} {share(s.get('with_touch')):>10} {share(s.get('delivered')):>9} {share(s.get('strict')):>7} "
              f"{share(r['planned']):>8} {r['delivered_usd']:>9,.2f} {r['with_reserve']:>9,.2f} "
              f"{r['unconfirmed'][0]:>4}/{r['unconfirmed'][1]:<3} l.  {'yes' if r['commercial_use'] else 'NO':11}  "
              f"{' '.join(r['cannot_plan'] or []) or '-' if r['planned'] else 'screen not run'}")
    if t["hits"]:
        print(t["hits"])
    for body, r in t["rows"].items():
        if r["licence_link"]:
            print(f"Licence of {body}: {r['licence']} {r['licence_link']} (read {r['licence_read']})")
        for text in r["licence_duties"]:
            print(f"Licence of {body}, duty: {text}")
        for x in r["licence_by_repository"]:
            print(f"Licence of {body}, {x['name']}: {x['says']} {x['link']}")
    for body, r in t["rows"].items():
        for text in r["flatters"]:
            print(f"Simulation flatters {body}: {text}")
    print(f"Base: {t['base']}")
    for text in t["cost_rules"]:
        print(f"Cost rule: {text}")
    print(f"Recommendation: {t['recommend'] or 'none'} ({t['why']})")
    print(f"Rule: cheaper than {PRESENT}, within {t['points']} points of the best body, under {t['ceiling']:,} dollars with the {t['reserve']:.0%} reserve.")
    ends = "; ".join(f"{b} {r['reserve_range'][0]:,.0f} to {r['reserve_range'][1]:,.0f}" for b, r in t["rows"].items())
    print("Costs of the robots as drawn: hands, force sensors, wrist." if t["hand_usd"] is None else "Costs with the common hand and wrist of the bill of December, and another price for the hands.")
    print(f"Simulation only. Cost with {t['tax']:.0%} tax and {t['duty_china']:.1%} duty on lines from China. With the reserve and "
          f"{t['duty_range'][0]:.1%} on the servos alone or {t['duty_range'][1]:.1%} on every line: {ends}.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs")
    ap.add_argument("--condition")
    ap.add_argument("--controller", choices=("known", "camera"))
    ap.add_argument("--hand-usd", type=float)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    t = build(list(runs(Path(a.runs).read_text().splitlines(), a.condition, a.controller)) if a.runs else (), a.hand_usd)
    print(json.dumps(t, indent=1)) if a.json else show(t)


if __name__ == "__main__":
    main()
