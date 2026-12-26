"""The owner's decision table: which body, at what price, and what not to buy yet.

    python -m bodies.decision                          the table as a first build, with the recommendation
    python -m bodies.decision --condition none         the same without injected errors (also tuned, mid)
    python -m bodies.decision --json
    python -m bodies.decision gather                   writes data/compared.csv again from the finished lists named in data/decision.json

Counts come from data/compared.csv, one line per list and request, with "delivered with touch" under each condition. All lists of the comparison are
judged by one rule (bodies/trial.py). The two later lists, base04 and steps04, are outboard155 with and without the controller of package 3; they are
judged by the newer rules and are only compared with each other. Prices come from bodies/cost.py, the words from data/decision.json.

Two intervals stand beside each difference: by request, which answers for more requests of these 15 tasks, and by task, which draws whole tasks again
(score/compare.py). A body counts as near only by the rule of the brief: its count is within 5 points of the best one, it costs less than outboard155,
and it lands under 5,000 dollars with a reserve of 10 percent. The rule looks at the count and not at the interval.
"""
import argparse
import csv
import json

from . import ROBOTS, cost, table
from .model import DATA, SPEC

CONDITIONS = "none", "tuned", "mid", "firstbuild"
PAIRS = "bowl", "plate", "bin", "handoff"               # the tasks that need two arms
TIP = 30.                                               # mm, the scorer's limit
FIELDS = ("list", "body", "index", "task", "familiar", *CONDITIONS, "refusal", *(f"tip_{c}" for c in ("none", "firstbuild")))


def gather():
    from score.table import unfinished
    from simq import store
    from . import trial
    doc = json.loads((DATA / "decision.json").read_text())
    read = lambda batch: [r for r in table.runs(map(json.dumps, store.results(batch))) if r["controller"] == "known"]
    chosen = dict(doc["lists"])
    for body, batch in doc["newer"].items():
        rows = store.results(batch)
        wanted = 150 if body in ROBOTS else 1
        if len(rows) >= wanted and all(r["status"] == "done" for r in rows) and not unfinished([batch]):
            chosen[body] = batch
        else:
            print(f"{batch} is not finished: {body} keeps {chosen.get(body, 'no list')}")
    names = list(chosen.values())
    base, others, rule = trial.one_rule(read(names[0]), [read(n) for n in names[1:]])
    lists = dict(zip(names, [base, *others]))
    first, (second,), later = trial.one_rule(read(doc["later"]["base"]), [read(doc["later"]["steps"])])
    lists.update({doc["later"]["base"]: first, doc["later"]["steps"]: second})
    with open(DATA / "compared.csv", "w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(FIELDS)
        for name, runs in lists.items():
            rows = {}
            for r in runs:
                if r["stepper"] != "c":
                    raise ValueError(f"{name}: a run on the stepper {r['stepper']}")
                rows.setdefault(r["request"]["index"], {})[r["condition"]["name"]] = r
            for index, by in sorted(rows.items()):
                r = by["none"]
                tip = [by[c]["metrics"].get("tip_mm") if by[c]["executed"] else None for c in ("none", "firstbuild")]
                out.writerow([name, r["body"], index, r["request"]["task"], int(r["request"]["familiar"]), *(int(by[c]["delivered_with_touch"]) for c in CONDITIONS),
                              r["refusal"] or "", *("" if t is None else round(t, 1) for t in tip)])
    print(rule, later, sep="\n")


def compared():
    """{list: {request: row}}. The first column names the list."""
    out = {}
    with open(DATA / "compared.csv", newline="") as f:
        for r in csv.DictReader(f):
            row = dict(r, index=int(r["index"]), familiar=r["familiar"] == "1", **{c: int(r[c]) for c in CONDITIONS})
            out.setdefault(r["list"], {})[row["index"]] = row
    return out


def lists_of(doc, lists):
    """{body: its list}: the newer one where gather found it finished."""
    return {b: doc["newer"].get(b) if doc["newer"].get(b) in lists else doc["lists"].get(b) for b in {**doc["lists"], **doc["newer"]}}


def share(rows, condition):
    """Count of n with both intervals of the rate."""
    from fable.compare import wilson
    from score import compare
    rows = list(rows)
    won, tasks = sum(r[condition] for r in rows), {}
    for r in rows:
        z = tasks.setdefault(r["task"], [0, 0])
        z[0] += r[condition]
        z[1] += 1
    inside = wilson(won, len(rows))
    return dict(won=won, n=len(rows), by_request=inside, by_task=compare.over_tasks(*zip(*tasks.values()), inside, 0.),
                familiar=sum(r[condition] for r in rows if r["familiar"]), unfamiliar=sum(r[condition] for r in rows if not r["familiar"]))


def against(base, other, condition):
    """Request by request: gains, losses and the difference of the two rates with both intervals."""
    from score import compare
    if base.keys() != other.keys():
        raise ValueError("The two lists hold different requests")
    tasks, gains, losses = {}, 0, 0
    for k, r in other.items():
        change = r[condition] - base[k][condition]
        gains, losses = gains + (change > 0), losses + (change < 0)
        z = tasks.setdefault(r["task"], [0, 0])
        z[0] += change
        z[1] += 1
    inside = tuple(map(float, compare.interval(len(other), gains, losses)))
    return dict(gains=gains, losses=losses, by_request=inside, by_task=compare.over_tasks(*zip(*tasks.values()), inside))


def tipping(rows, condition):
    """[runs whose support came closer than the limit to the edge, runs], and the middle value in mm. None without a run."""
    found = sorted(float(r[f"tip_{condition}"]) for r in rows if r.get(f"tip_{condition}"))
    return ([sum(x < TIP for x in found), len(found)], found[len(found) // 2]) if found else None


def build(condition="firstbuild"):
    doc, lists, rates = json.loads((DATA / "decision.json").read_text()), compared(), cost.rates()
    used = lists_of(doc, lists)
    ours = lists[used["outboard155"]]
    screen = json.loads((DATA / "screen.json").read_text())["bodies"]
    hand, rows = doc["hand_usd"], {}
    for body in ROBOTS:
        mine = lists[used[body]]
        now, new = cost.total(body), cost.total(body, hand)
        plan = screen[f"{body}/broad"]
        rows[body] = dict(success=share(mine.values(), condition), paired=None if mine is ours else against(ours, mine, condition), planned=[plan["planned"], plan["asked"]],
                          tipping=tipping(mine.values(), condition), price=float(now["delivered"]), reserve=float(now["with_reserve"]),
                          price_new_hand=float(new["delivered"]), reserve_new_hand=float(new["with_reserve"]), duty_range=[float(x) for x in new["reserve_range"]],
                          unconfirmed=[new["unconfirmed_lines"], new["lines"]], commercial_use=SPEC[body]["commercial_use"], licence=SPEC[body]["licence"],
                          licence_link=SPEC[body]["licence_link"], **doc["bodies"][body])
    count = {b: dict(rate=r["success"]["won"] / r["success"]["n"], delivered_usd=r["price_new_hand"], with_reserve=r["reserve_new_hand"]) for b, r in rows.items()}
    pick, why = table.rule(count, rates["points_from_best"], rates["ceiling_usd"])
    best = max(r["success"]["won"] for r in rows.values())
    later = {k: lists[v] for k, v in doc["later"].items()}
    alone = lambda rs: sum(r[condition] for r in rs.values() if r["task"] not in PAIRS)
    versions = []
    for v in doc["versions"]:
        t = cost.total(v["base"], v["hand_usd"], None, v["change"])
        z = dict(name=v["name"], price=float(t["delivered"]), reserve=float(t["with_reserve"]), under=bool(t["under"]), effect=v["effect"], open=v["open"])
        if v.get("one_arm"):
            z["at_most"] = dict(plain=[alone(ours), best, len(ours)], steps=[alone(later["steps"]), sum(r[condition] for r in later["steps"].values()), len(later["steps"])])
        versions.append(z)
    steps = dict(base=share(later["base"].values(), condition), steps=share(later["steps"].values(), condition), paired=against(later["base"], later["steps"], condition))
    light = lists.get(used["xlerobot_light"], {})
    ceiling = json.loads((DATA / "xlerobot_ceiling.json").read_text())
    return dict(condition=condition, rows=rows, lists=used, rule=dict(pick=pick, why=why), versions=versions, new_controller=steps,
                xlerobot=dict(light=[sum(r[condition] for r in light.values()), len(light)], ceiling={k: dict(v["counts"], asked=v["asked"]) for k, v in ceiling.items() if k != "about"}),
                **{k: doc[k] for k in ("compared", "explained", "turn", "recommendation", "not_yet", "sources")})


def show(t):
    points = lambda x: f"{100 * x[0]:.0f} to {100 * x[1]:.0f}" if x else "-"
    print(f"Delivered with touch, condition {t['condition']}, simulated, exact room given\n")
    print(f"{'body':17}{'count':>8} {'95% by request':>15} {'by task':>10}   {'against outboard155, points':34}{'price':>8} {'+10%':>7}   {'package 5 hand':>14} {'+10%':>7}  may be sold")
    for body, r in t["rows"].items():
        s, p = r["success"], r["paired"]
        change = "-" if not p else f"+{p['gains']} -{p['losses']}: {points(p['by_request'])}, by task {points(p['by_task'])}"
        print(f"{body:17}{s['won']:>4}/{s['n']} {points(s['by_request']):>15} {points(s['by_task']):>10}   {change:34}{r['price']:>8,.0f} {r['reserve']:>7,.0f}   "
              f"{r['price_new_hand']:>14,.0f} {r['reserve_new_hand']:>7,.0f}  {'yes' if r['commercial_use'] else 'NO'}")
    for body, r in t["rows"].items():
        s, tip = r["success"], r["tipping"]
        print(f"\n{body}")
        print(f"  rooms        familiar {s['familiar']}, unfamiliar {s['unfamiliar']}. Planned without errors {r['planned'][0]} of {r['planned'][1]} in the wider screen")
        for key in ("payload", "reach"):
            print(f"  {key:12} {r[key]}")
        print(f"  stability    " + (f"{tip[0][0]} of {tip[0][1]} runs came within {TIP:.0f} mm of tipping, middle value {tip[1]:.0f} mm" if tip else "nothing ran"))
        print(f"  price        8% tax and duty in it. With the hand of package 5, a 10% reserve and the lowest or highest duty {r['duty_range'][0]:,.0f} to {r['duty_range'][1]:,.0f}. "
              f"{r['unconfirmed'][0]} of {r['unconfirmed'][1]} lines unconfirmed")
        print(f"  left out     {r['left_out']}")
        print(f"  building     {r['effort']}")
        print(f"  risk         {r['risk']}")
        print(f"  licence      {r['licence']} {r['licence_link'] or ''}")
    print("\nCheaper versions of outboard155")
    for v in t["versions"]:
        print(f"  {v['name']:42} {v['price']:>6,.0f}, with 10% {v['reserve']:>6,.0f}  {'under' if v['under'] else 'OVER'}")
        print(f"    effect: {v['effect']}\n    open: {v['open']}")
        if "at_most" in v:
            for name, (won, best, n) in v["at_most"].items():
                print(f"    {'plain controller' if name == 'plain' else 'controller of package 3'}: at most {won} of {n}, best two-arm count {best}: {100 * (best - won) / n:.1f} points behind")
    z = t["new_controller"]
    print(f"\nController of package 3 on outboard155 (steps04 against base04, newer rules): {z['steps']['won']} against {z['base']['won']} of {z['base']['n']}, "
          f"difference {points(z['paired']['by_request'])} points by request, {points(z['paired']['by_task'])} by task")
    print("Lists: " + ", ".join(f"{b} {n}" for b, n in t["lists"].items() if n))
    if t["lists"]["xlerobot"] in ("p6-cmp-xlerobot-known",):
        print("The count of xlerobot is from before the repair of our search. After it 9 of 150 are planned, so it can't be above 9 in any condition (p6-xle2-known, not finished). "
              "Its 47 of 1500 in the wider screen are from before the repair too (p6-xle2-screen, not finished).")
    if t["xlerobot"]["light"][1]:
        print("xlerobot_light: {} of the {} requests that it can plan delivered; the other {} are refused".format(*t["xlerobot"]["light"], 150 - t["xlerobot"]["light"][1]))
    for title, key in (("What was compared", "compared"), ("Why XLeRobot fails", "explained"), ("Could the new controller turn the order round", "turn"),
                       ("Recommendation", "recommendation"), ("Don't buy yet", "not_yet")):
        print(f"\n{title}")
        for text in t[key]:
            print(f"  {text}")
    print(f"\nBy the rule of the brief, on these counts: {t['rule']['pick'] or 'none'} ({t['rule']['why']})")
    for text in t["sources"]:
        print(f"Source: {text}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", nargs="?", choices=("show", "gather"), default="show")
    ap.add_argument("--condition", choices=CONDITIONS, default="firstbuild")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    if a.what == "gather":
        return gather()
    t = build(a.condition)
    print(json.dumps(t, indent=1, default=str)) if a.json else show(t)


if __name__ == "__main__":
    main()
