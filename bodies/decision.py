"""The owner's decision table: which body, at what price, and what not to buy yet.

    python -m bodies.decision                          one screen, as a first build: what is recommended, counts, prices, licences, what would change it, what the counts don't show
    python -m bodies.decision --all                    that screen and everything behind it: every condition, intervals, what was written before the result, prices, each body, cheaper versions, sources
    python -m bodies.decision --condition none         the counts without injected errors (also tuned, mid). The recommendation rests on firstbuild
    python -m bodies.decision --json
    python -m bodies.decision gather                   writes data/compared.csv again from the finished lists named in data/decision.json

Counts come from data/compared.csv, one line per list and request, with "delivered with touch" under each condition. Two controllers are compared, each on one body against the other and never one against the
other. The plain one ran on all four bodies (lists); those runs are judged by one older rule (bodies/trial.py), because base02 kept no list of hard hits. The candidate of package 3, round 4, ran on our own body,
the flat forearm and AhaRobot (round4) and is judged by the newer rules. Its lists finished on 29 December 2026. What each result would mean was written into data/decision.json before there was one; those words stay
as they were, each with its date, and what was written afterwards stands apart (round4, result). base04 and steps04 (later) are outboard155 without and with the steps of package 3 before round 4. gather takes
a list as soon as all its jobs are done. Prices come from bodies/cost.py, the words from data/decision.json; bodies/tests/test_cost.py compares the numbers in the words with those worked out here.

Two intervals stand beside each difference: by request, which answers for more requests of these 15 tasks, and by task, which draws whole tasks again
(score/compare.py). A body counts as near only by the rule of the brief: its count is within 5 points of the best one, it costs less than outboard155,
and it lands under 5,000 dollars with a reserve of 10 percent. The rule looks at the count and not at the interval, and it is meant for two arms (the lead, 29 December 2026). It is asked again for every known
price of the servo that all bodies share (servo_prices in data/rates.json). Cheaper versions are made with the same cuts on outboard155 and on aharobot.

EVERY PRICE HERE IS THAT OF THE ROBOT AS IT IS DRAWN (bodies/cost.py, drawn): printed hands, a force sensor in each wrist, yoke and drives. Until 28 December 2026 the sums left out sensor unit, yoke and drives.
The counts belong to simpler robots: the common hand, a wrist of 92 g in the part that pitches, a perfect sensor.
"""
import argparse
import csv
import json
import textwrap
from decimal import ROUND_CEILING, Decimal as D
from math import ceil

from . import ROBOTS, cost, table
from .model import DATA, SPEC

CONDITIONS = "none", "tuned", "mid", "firstbuild"
PAIRS = "bowl", "plate", "bin", "handoff"               # the tasks that need two arms
TIP = 30.                                               # mm, the scorer's limit
WIDE = 118                                              # columns of what is printed
ERRORS = dict(none="without injected errors", tuned="with the errors of a tuned robot", mid="with middle errors", firstbuild="with the errors assumed for a first build")
FIELDS = ("list", "body", "index", "task", "familiar", *CONDITIONS, "refusal", *(f"tip_{c}" for c in ("none", "firstbuild")))


def finished(batch, wanted=150):
    """Has every job of this list ended well?"""
    from score.table import unfinished
    from simq import store
    rows = store.results(batch)
    return len(rows) >= wanted and all(r["status"] == "done" for r in rows) and not unfinished([batch])


def round4_lists(doc, read, done):
    """({list: its runs} of the controller of round 4, as far as they are finished, all by one rule, a sentence that says by which, [lists that are open]). ValueError when a list ran
    with other options or other hidden errors than the one on outboard155."""
    from . import trial
    z = doc["round4"]
    names = [n for n in z["lists"].values() if done(n)]
    base, others, rule = trial.one_rule(read(z["base"]), [read(n) for n in names])
    for other in others:
        trial.paired(base, other)
    return {z["base"]: base, **dict(zip(names, others))}, rule, [n for n in z["lists"].values() if n not in names]


def gather():
    from simq import store
    from . import trial
    doc = json.loads((DATA / "decision.json").read_text())
    read = lambda batch: [r for r in table.runs(map(json.dumps, store.results(batch))) if r["controller"] == "known"]
    chosen = dict(doc["lists"])
    for body, batch in doc["newer"].items():
        if finished(batch):
            chosen[body] = batch
        else:
            print(f"{batch} is not finished: {body} keeps {chosen[body]}")
    names = list(chosen.values())
    base, others, rule = trial.one_rule(read(names[0]), [read(n) for n in names[1:]])
    lists = dict(zip(names, [base, *others]))
    first, (second,), later = trial.one_rule(read(doc["later"]["base"]), [read(doc["later"]["steps"])])
    lists.update({doc["later"]["base"]: first, doc["later"]["steps"]: second})
    newest, rule4, waiting = round4_lists(doc, read, finished)
    lists.update(newest)
    for batch in waiting:
        print(f"{batch} is not finished: nothing is said about that body under the controller of round 4")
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
                out.writerow([name, r["body"], index, r["request"]["task"], int(r["request"]["familiar"]), *(int(by[c]["delivered_with_touch"]) if c in by else "" for c in CONDITIONS),
                              r["refusal"] or "", *("" if t is None else round(t, 1) for t in tip)])
    print(rule, later, rule4, sep="\n")


def compared():
    """{list: {request: row}}. The first column names the list. None for a condition that the list didn't ask for."""
    out = {}
    with open(DATA / "compared.csv", newline="") as f:
        for r in csv.DictReader(f):
            row = dict(r, index=int(r["index"]), familiar=r["familiar"] == "1", **{c: int(r[c]) if r[c] else None for c in CONDITIONS})
            out.setdefault(r["list"], {})[row["index"]] = row
    return out


def lists_of(doc, lists):
    """{body: its list}: the newer one where gather found it finished."""
    return {b: doc["newer"][b] if doc["newer"].get(b) in lists else name for b, name in doc["lists"].items()}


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


def change(body, cuts, keep=(), servo=None):
    """The ``cuts`` of data/decision.json on the lines that this body buys as drawn, as cost.lines takes them. Lines in ``keep`` stay. ``servo``: one price for all its servos."""
    buys, out = {r["id"]: r["qty"] for r in cost.lines(body, drawn=True)}, {}
    for cut in cuts:
        for key, z in cut.items():
            if key in buys and key not in keep:
                mine = out.setdefault(key, dict(qty=buys[key]))
                mine["qty"] = mine["qty"] * D(str(z.get("times", 1))) - z.get("less", 0)
                mine.update({k: v for k, v in z.items() if k not in ("times", "less")})
    for key in cost.rates()["servo_lines"] if servo else ():
        out.setdefault(key, dict(qty=buys[key])).update(servo)
    return out


def one_hand(body, once):
    """``change`` for one hand, one sensor and one wrist of the drawing: half of what is bought for two, packs whole, and what is bought ``once`` for both stays."""
    half = lambda q: (q / 2).to_integral_value(ROUND_CEILING)
    return {r["id"]: dict(qty=half(r["qty"])) for r in cost.lines(body, drawn=True) if r["why"] == "hardware/hand/parts.csv" and r["id"] not in once}


def unit_and_yoke(body):
    """The lines of the drawn wrist without the two load cells and converters: sensor units, yokes and drives."""
    return [r for r in cost.lines(body, drawn=True) if r["group"] in ("sensor", "wrist") and r["id"] not in ("cell", "bridge")]


def wrist_may_cost(body, servo):
    """(goods of both sensor units, yokes and drives today, what they may cost at most so that this body meets the ceiling at this servo price), dollars before tax. Below 0: not even for nothing."""
    rate, rows = cost.rates(), unit_and_yoke(body)
    bare = cost.total(body, change=dict(change(body, [], servo=servo), **{r["id"]: dict(qty=0) for r in rows}), drawn=True)["with_reserve"]
    return float(sum(r["usd"] for r in rows)), float((rate["ceiling_usd"] - bare) / (1 + rate["sales_tax"]) / (1 + rate["reserve"]))


def own_wrist(doc):
    """AhaRobot with the wrist of its makers, one servo for each axis, and so without a force sensor: with the reserve, at the dearest and the cheapest servo. No run of ours has such a robot."""
    gone = {r["id"]: dict(qty=0) for r in cost.lines("aharobot", drawn=True) if r["group"] in ("sensor", "wrist")}
    return [float(cost.total("aharobot", change=dict(change("aharobot", [doc["own_wrist"]["cut"]], servo=s["price"]), **gone), drawn=True)["with_reserve"]) for s in (cost.servos()[0], cost.servos()[-1])]


def switch(dear, cheap, reserves, ceiling):
    """The servo price at which the sum with the reserve meets the ceiling, or None. It is a straight line in that price."""
    price = dear - (reserves[0] - ceiling) * (dear - cheap) / (reserves[0] - reserves[1])
    return price if 0 < price < dear else None


def needed(best, n, points):
    """The least count that is within so many points of the best one."""
    return ceil(best - points * n / 100 - 1e-9)


def at_every_price(rates):
    """The rule of the brief for every known price of the servo, dearest first. ``rates``: {body: share delivered}. The robots as drawn."""
    out = []
    for s in cost.servos():
        sums = {b: cost.total(b, change=change(b, [], servo=s["price"]), drawn=True) for b in rates}
        pick, why = table.rule({b: dict(rate=rates[b], delivered_usd=float(t["delivered"]), with_reserve=float(t["with_reserve"])) for b, t in sums.items()},
                               cost.rates()["points_from_best"], cost.rates()["ceiling_usd"])
        if pick and not SPEC[pick]["commercial_use"]:
            why += "; only if the robot is never sold, by its licence"
        out.append(dict(s["price"], usd=float(s["price"]["usd"]), who=s["who"], confirmed=s["confirmed"], reserve={b: float(t["with_reserve"]) for b, t in sums.items()},
                        duty_range={b: [float(x) for x in t["reserve_range"]] for b, t in sums.items()}, pick=pick, why=why))
    return out


def turns(asked, body):
    """The servo price under which this body falls under the ceiling, or None. ``asked``: from at_every_price."""
    return switch(asked[0]["usd"], asked[-1]["usd"], (asked[0]["reserve"][body], asked[-1]["reserve"][body]), cost.rates()["ceiling_usd"])


def round4(doc, lists, condition):
    """The controller of round 4 on the three bodies that may still be chosen. ``found`` says whether AhaRobot is within the points of the rule, and stays None until all three have run,
    because each of them can raise the count that the others have to come near to."""
    z, points = doc["round4"], cost.rates()["points_from_best"]
    names = dict(outboard155=z["base"], **z["lists"])
    out = dict(lists=names, waiting=[n for n in names.values() if n not in lists], found=None, **{k: z[k] for k in ("about", "decides", "written", "means", "smoke", "options", "result")})
    ran = {b: lists[n] for b, n in names.items() if n in lists and all(r[condition] is not None for r in lists[n].values())}
    ours = ran.get("outboard155")               # p3h-r4 has no runs under "tuned", so there the two others stand without a comparison
    out["rows"] = {b: dict(success=share(rs.values(), condition), paired=None if ours is None or rs is ours else against(ours, rs, condition), tipping=tipping(rs.values(), condition)) for b, rs in ran.items()}
    if ours is not None:
        out["needed"] = needed(max(r["success"]["won"] for r in out["rows"].values()), len(ours), points)
    asked = at_every_price({b: out["rows"][b]["success"]["won"] / out["rows"][b]["success"]["n"] if b in out["rows"] else None for b in names})           # without all three: prices alone
    out.update(servo=asked, switch=turns(asked, "aharobot"))
    if out["rows"].keys() == names.keys():
        out["found"] = "within" if out["rows"]["aharobot"]["success"]["won"] >= out["needed"] else "not within"
    return out


def every_condition(doc, lists, used):
    """[one row for each list: controller, body, list, {condition: count, or None where it didn't run}]"""
    names = [("plain", b, n) for b, n in used.items()] + [("round 4", b, n) for b, n in dict(outboard155=doc["round4"]["base"], **doc["round4"]["lists"]).items()]
    count = lambda rows, c: None if any(r[c] is None for r in rows) else sum(r[c] for r in rows)
    return [dict(controller=who, body=b, list=n, of=len(lists[n]), won={c: count(lists[n].values(), c) for c in CONDITIONS}) for who, b, n in names if n in lists]


def build(condition="firstbuild"):
    doc, lists, rates = json.loads((DATA / "decision.json").read_text()), compared(), cost.rates()
    used = lists_of(doc, lists)
    ours = lists[used["outboard155"]]
    screen = json.loads((DATA / "screen.json").read_text())["bodies"]
    rows = {}
    for body in ROBOTS:
        mine = lists[used[body]]
        now, new, guess = cost.total(body), cost.total(body, drawn=True), cost.span(body)
        plan = screen[f"{body}/broad"]
        rows[body] = dict(success=share(mine.values(), condition), paired=None if mine is ours else against(ours, mine, condition), planned=[plan["planned"], plan["asked"]],
                          tipping=tipping(mine.values(), condition), price=float(now["delivered"]), reserve=float(now["with_reserve"]),
                          price_drawn=float(new["delivered"]), reserve_drawn=float(new["with_reserve"]), low=float(guess[0]), high=float(guess[1]),
                          guessed=float(new["guessed_usd"] / (new["goods"] + new["freight"])), without_servos=float(cost.total(body, change=change(body, [], servo=dict(usd=0, link="", checked="", **{"class": "estimate"})), drawn=True)["with_reserve"]),
                          duty_range=[float(x) for x in new["reserve_range"]],
                          unconfirmed=[new["unconfirmed_lines"], new["lines"]], commercial_use=SPEC[body]["commercial_use"], licence=SPEC[body]["licence"],
                          licence_link=SPEC[body]["licence_link"], **doc["bodies"][body])
    servos, points, most = cost.servos(), rates["points_from_best"], rates["ceiling_usd"]
    asked = at_every_price({b: r["success"]["won"] / r["success"]["n"] for b, r in rows.items()})
    dear, cheap = asked[0], asked[-1]
    for b, r in rows.items():
        r.update(reserve_cheap_servo=cheap["reserve"][b], duty_range_cheap_servo=cheap["duty_range"][b], switch=turns(asked, b))
    best = max(r["success"]["won"] for r in rows.values())
    later = {k: lists[v] for k, v in doc["later"].items()}
    alone = lambda rs: sum(r[condition] for r in rs.values() if r["task"] not in PAIRS)
    versions = {b: [] for b in ("outboard155", "aharobot")}
    for body, made in versions.items():
        for v in doc["versions"]:
            cuts, keep = [doc["cuts"][k] for k in v["cuts"]], v.get("keep", {}).get(body, ())
            extra = dict(one_hand(body, doc["once"]), ballast=dict(qty=1)) if v.get("one_arm") else {}
            sums = [cost.total(body, change=dict(extra, **change(body, cuts, keep, s["price"])), drawn=True) for s in (servos[0], servos[-1])]
            both = [float(t["with_reserve"]) for t in sums]
            z = dict(name=v["name"], price=float(sums[0]["delivered"]), reserve=both[0], under=bool(sums[0]["under"]), reserve_cheap_servo=both[1], under_cheap_servo=bool(sums[1]["under"]),
                     switch=switch(dear["usd"], cheap["usd"], both, most), effect=v["effect"][body], open=v["open"][body])
            if v.get("one_arm"):
                mine = lists[used[body]]
                z["at_most"] = dict(plain=[alone(mine), best, len(mine)])
                if body == "outboard155":           # the only body that the later lists hold
                    z["at_most"]["steps"] = [alone(later["steps"]), sum(r[condition] for r in later["steps"].values()), len(later["steps"])]
            made.append(z)
    newest = round4(doc, lists, condition)
    for body, made in versions.items():         # the same ceiling for one arm under the controller of round 4
        if body in newest["rows"] and "outboard155" in newest["rows"]:
            both = max(r["success"]["won"] for r in newest["rows"].values())
            for v in made:
                if "at_most" in v:
                    v["at_most"]["round4"] = [alone(lists[newest["lists"][body]]), both, len(ours)]
    steps = dict(base=share(later["base"].values(), condition), steps=share(later["steps"].values(), condition), paired=against(later["base"], later["steps"], condition))
    ceiling = json.loads((DATA / "xlerobot_ceiling.json").read_text())
    return dict(condition=condition, rows=rows, own_wrist=own_wrist(doc), wrist_may_cost={b: [wrist_may_cost(b, s["price"]) for s in (servos[0], servos[-1])] for b in versions}, lists=used, servo=asked, servo_note=rates["servo_note"], versions=versions, new_controller=steps, round4=newest,
                counts=every_condition(doc, lists, used),
                xlerobot=dict(older_list=doc["older_list"], needed=needed(best, len(ours), points), ceiling={k: dict(v["counts"], asked=v["asked"]) for k, v in ceiling.items() if k != "about"}),
                ceiling=most, **{k: doc[k] for k in ("first", "compared", "explained", "turn", "cheaper_wrist", "recommendation", "not_yet", "sources")})


def points(x):
    return f"{100 * x[0]:.0f} to {100 * x[1]:.0f}" if x else "-"


def say(text, first="  ", rest=None):
    """One paragraph, broken at WIDE columns."""
    print(textwrap.fill(text, WIDE, initial_indent=first, subsequent_indent=" " * len(first) if rest is None else rest, break_long_words=False, break_on_hyphens=False))


def head(text):
    print(f"\n{text.upper()}")


def table_of(rows):
    """One line for each body: the count, both intervals, the pairs against our own body, and how near it came to tipping over."""
    print(f"  {'body':17}{'count':>7} {'rooms':>7} {'95%':>9} {'by task':>9}  {'against outboard155, points':40}near tipping")
    for b, r in rows.items():
        s, p, tip = r["success"], r["paired"], r["tipping"]
        moved = "-" if not p else f"+{p['gains']} -{p['losses']}: {points(p['by_request'])}, by task {points(p['by_task'])}"
        near = f"{tip[0][0]} of {tip[0][1]}, middle {tip[1]:.0f} mm" if tip else "-"
        print(f"  {b:17}{s['won']:>3}/{s['n']} {s['familiar']:>3}+{s['unfamiliar']:<3} {points(s['by_request']):>9} {points(s['by_task']):>9}  {moved:40}{near}")


def show_round4(z, condition):
    head(f"The controller of round 4, {condition}")
    say(z["about"])
    table_of(z["rows"])
    for b, name in z["lists"].items():
        if name in z["waiting"]:
            say(f"{b}: {name} is not finished. python -m bodies.decision gather takes it when all its jobs are done")
        elif b not in z["rows"]:
            say(f"{b}: {name} has no runs under {condition}")
    if "needed" in z:
        say(f"Within 5 points of the best of them: {z['needed']} of 150" + " or more, once all have run" * bool(z["waiting"]))
    if z["found"]:
        prices, picks = [f"{s['usd']:.2f}" for s in z["servo"]], {s["pick"] for s in z["servo"]}
        say(f"AhaRobot is {z['found'].upper()} 5 points under {condition}. " + (f"The rule says {picks.pop() or 'none'} at every known price of the servo ({', '.join(prices)})" if len(picks) == 1 else
                                                                             " ".join(f"At {usd} dollars a servo the rule says {s['pick'] or 'none'}." for usd, s in zip(prices, z["servo"]))))
        print(f"  Written after the result, on {z['result']['date']}")
        for text in z["result"]["says"]:
            say(text, "    - ")
    print("  Written before there was a result, and left as it was" + (f". It decides under {z['decides']}, not under {condition}" if condition != z["decides"] else ""))
    for key, text in z["means"].items():
        there = z["found"] and condition == z["decides"] and key == z["found"]
        say(f"{key} ({z['written'][key]}): {text}", " => " if there else "    ", "      ")
    say(f"smoke runs ({z['written']['smoke']}): {z['smoke']}", "    ", "      ")
    print(f"  What each switch and option means on the other bodies ({z['written']['options']}). Nothing was tuned again")
    for o in z["options"]:
        say(f"{o['option']}: {o['says']}", "    ", "      ")


def show(t):
    """The first screen."""
    f, newest, condition = t["first"], t["round4"], t["condition"]
    print(f"WHICH BODY TO BUILD, {f['date']}. Everything is simulated or calculated. No body was built, bought or measured.\n")
    say(f["recommended"], "RECOMMENDED: ")
    say(f["because"], " " * 13)
    print(f"\n  {'delivered of 150':17}{'controller of round 4':>23}{'plain one':>12}{'price':>10}   may be sold, licence")
    for body, r in t["rows"].items():
        s = newest["rows"].get(body, {}).get("success")
        print(f"  {body:17}{'not run' if not s else '{won} ({familiar} + {unfamiliar})'.format(**s):>23}{r['success']['won']:>12}{'$' + format(r['reserve_drawn'], ',.0f'):>10}   {r['licence_short']}")
    say(f"Counts: delivered with touch, {ERRORS[condition]} ({condition}), 150 development requests (dev150), the exact room given; in brackets familiar + unfamiliar rooms. "
        "Prices: the robot as drawn, with hands, force sensors, wrist, tax, duty and a 10% reserve.")
    if condition != newest["decides"]:
        say(f"The recommendation and every word below rest on {newest['decides']}, not on {condition}.")
    for title, key in (("Why no other body", "others"), ("What would change this", "change"), ("What the counts don't show", "not_shown")):
        head(title)
        for text in f[key]:
            say(text, "  - ")
    print()
    say("python -m bodies.decision --all prints the rest: every condition, intervals, the words written before the result, prices, sources", "")


def show_prices(t):
    dear, cheap = t["servo"][0], t["servo"][-1]
    head("Prices of the robots as drawn, in dollars, with tax and duty")
    print(f"  {'':17}{'before':>8}{'with':>8}{'lowest to':>16}{'servo ' + format(cheap['usd'], '.2f'):>13}{'lowest to':>16}{'as it':>8}{'lines not':>12}{'guessed':>9}{'every guess':>16}")
    print(f"  {'':17}{'reserve':>8}{'reserve':>8}{'highest duty':>16}{'with reserve':>13}{'highest duty':>16}{'ran':>8}{'confirmed':>12}{'':9}{'low to high':>16}")
    ends = lambda x: f"{x[0]:,.0f} to {x[1]:,.0f}"
    for b, r in t["rows"].items():
        print(f"  {b:17}{r['price_drawn']:>8,.0f}{r['reserve_drawn']:>8,.0f}{ends(r['duty_range']):>16}{r['reserve_cheap_servo']:>13,.0f}{ends(r['duty_range_cheap_servo']):>16}{r['reserve']:>8,.0f}"
              f"{'{} of {}'.format(*r['unconfirmed']):>12}{r['guessed']:>9.0%}{ends((r['low'], r['high'])):>16}")
    say("Tax is 8%. From the third column on every sum holds the reserve. As it ran: with the common hand and wrist of the simulated robot. Guessed: share of the money before tax and duty. "
        "Every guess low or high: every unconfirmed price, servo and duty at that end.")
    print(f"\n  With the reserve, for every known price of the servo\n  {'servo':>6} {'confirmed':9} {'who, read on':63}" + "".join(f"{b.removeprefix('outboard155_') or b:>12}" for b in t["rows"]))
    for z in t["servo"]:
        print(f"  {z['usd']:>6.2f} {'yes' if z['confirmed'] else 'no':9} {z['who'] + ', ' + z['checked']:63}" + "".join(f"{x:>12,.0f}" for x in z["reserve"].values()))
    for who, asked in (("plain controller", t["servo"]), ("controller of round 4", t["round4"]["servo"])):
        if len({(z["pick"], z["why"]) for z in asked}) == 1:
            say(f"The rule of the brief, {who}, at each of these prices: {asked[0]['pick'] or 'none'}, {asked[0]['why']}")
        else:
            say(f"The rule of the brief, {who}: " + "; ".join(f"at {z['usd']:.2f} {z['pick'] or 'none'}, {z['why']}" for z in asked))
    for body, r in t["rows"].items():
        if r["switch"] and r["switch"] >= cheap["usd"]:
            say(f"{body} falls under the ceiling below {r['switch']:.2f} dollars a servo")
    over = {b: r["without_servos"] for b, r in t["rows"].items() if r["without_servos"] >= t["ceiling"]}
    if over:
        say("Over the ceiling at every price of the servo, even with servos for nothing: " + ", ".join(f"{b} {usd:,.0f}" for b, usd in over.items()))
    for body, both in t["wrist_may_cost"].items():
        say(f"{body}: sensor units, yokes and drives of two arms cost {both[0][0]:,.0f} dollars before tax. " + (f"Without them it is still over {t['ceiling']:,}" if all(most < 0 for _, most in both) else f"To land under {t['ceiling']:,} "
            + " and ".join(f"with the servo at {s['usd']:.2f} " + (f"they may cost {most:,.0f}" if most >= 0 else "it would have to do without them and more") for (_, most), s in zip(both, (dear, cheap)))))
    say(t["servo_note"])


def show_versions(t):
    dear, cheap = t["servo"][0], t["servo"][-1]
    head("Cheaper versions, the same cuts on both bodies")
    print(f"  With the reserve, {'servo ' + format(dear['usd'], '.2f') + ' and ' + format(cheap['usd'], '.2f'):28}" + "".join(f"{b:>30}" for b in t["versions"]))
    print(f"  {'OVER or under ' + format(t['ceiling'], ',') + ' dollars':46}")
    label = dict(plain="plain controller", steps="controller of package 3 (steps04)", round4="controller of round 4")
    for both in zip(*t["versions"].values()):
        cell = lambda v: f"{v['reserve']:,.0f} {'under' if v['under'] else 'OVER':5} {v['reserve_cheap_servo']:>7,.0f} {'under' if v['under_cheap_servo'] else 'OVER':5}"
        print(f"  {both[0]['name']:46}" + "".join(f"{cell(v):>30}" for v in both))
        for what in ("effect", "open"):
            texts = [v[what] for v in both]
            for who, text in [("both", texts[0])] if texts[0] == texts[1] else zip(t["versions"], texts):
                say(f"{what}, {who}: {text}", "      ", "        ")
        for body, v in zip(t["versions"], both):
            if v["switch"] and v["switch"] >= cheap["usd"]:
                say(f"{body} turns at {v['switch']:.2f} a servo", "      ")
            for name, (won, best, n) in v.get("at_most", {}).items():
                say(f"{body}, {label[name]}: at most {won} of {n}, best two-arm count {best}: {100 * (best - won) / n:.1f} points behind", "      ")


def show_all(t):
    """The first screen and everything behind it, each number once where it can be."""
    show(t)
    condition = t["condition"]
    head("Delivered with touch of 150, every condition")
    print(f"  {'controller':12}{'body':18}{'list':32}" + "".join(f"{c:>11}" for c in CONDITIONS))
    for r in t["counts"]:
        print(f"  {r['controller']:12}{r['body']:18}{r['list']:32}" + "".join(f"{'-' if r['won'][c] is None else r['won'][c]:>11}" for c in CONDITIONS))
    z = t["new_controller"]
    say(f"Controller of package 3 before round 4, on outboard155 (steps04 against base04, newer rules), {condition}: {z['steps']['won']} against {z['base']['won']} of {z['base']['n']}, "
        f"difference {points(z['paired']['by_request'])} points by request, {points(z['paired']['by_task'])} by task")
    head(f"The plain controller, {condition}")
    table_of(t["rows"])
    say(f"Rooms: familiar + unfamiliar. 95%: interval of the share in percent, by request, and by task when whole tasks are drawn again. Near tipping: runs that came within {TIP:.0f} mm of it, and the middle value of all.")
    show_round4(t["round4"], condition)
    show_prices(t)
    head("Each body")
    for body, r in t["rows"].items():
        print(f"  {body}")
        say(f"planned: {r['planned'][0]} of {r['planned'][1]} without errors in the wider screen", "    ")
        for key, name in (("payload", "payload"), ("reach", "reach"), ("left_out", "left out"), ("effort", "building"), ("risk", "risk")):
            say(f"{name}: {r[key]}", "    ", "      ")
        say(f"licence: {r['licence']} {r['licence_link'] or ''}", "    ", "      ")
    show_versions(t)
    for title, key in (("What was compared", "compared"), ("Why XLeRobot fails", "explained"), ("Did the new controller turn the order round", "turn"), ("Where the drawn wrist could be cheaper", "cheaper_wrist"),
                       ("The recommendation with all its sums", "recommendation"), ("Don't buy yet", "not_yet")):
        head(title)
        if key == "explained":
            say(f"Requests of 150 that its arms could hold at both ends from one stop of the cart, without a planner. It needs {t['xlerobot']['needed']} delivered to be within 5 points of the best body with the plain controller, {condition}")
            print(f"  {'':48}{'any torque':>11} {'stall 2.942':>12} {'1.8 N m':>8} {'rated .981':>11}")
            for name, z in t["xlerobot"]["ceiling"].items():
                hand, place = name.split("/")
                print(f"  {('common hand' if hand == 'common' else 'weight of its own jaw') + ', ' + ('our stops of the base' if place == 'planner' else 'any one stop'):48}"
                      f"{z['clear any']:>11} {z['clear 2.942']:>12} {z['clear 1.8']:>8} {z['clear 0.981']:>11}")
            if t["lists"]["xlerobot"] == "p6-cmp-xlerobot-known":
                say(t["xlerobot"]["older_list"])
        for text in t[key]:
            say(text, "  - ")
    head("Sources")
    for text in t["sources"]:
        say(text, "  - ")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", nargs="?", choices=("show", "gather"), default="show")
    ap.add_argument("--condition", choices=CONDITIONS, default="firstbuild")
    ap.add_argument("--all", action="store_true", help="everything behind the first screen too")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    if a.what == "gather":
        return gather()
    t = build(a.condition)
    print(json.dumps(t, indent=1, default=str)) if a.json else show_all(t) if a.all else show(t)


if __name__ == "__main__":
    main()
