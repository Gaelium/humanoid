"""Cost of every body on one common scope.

    python -m bodies.cost                 totals per body
    python -m bodies.cost --lines BODY    every line with price class, link and date
    python -m bodies.cost --open BODY     lines without a confirmed price, dearest first
    python -m bodies.cost --csv           rewrites data/costs.csv: every line of every body with date, link, confirmed or not
    python -m bodies.cost --bridge        from the two earlier bills to the common scope
    python -m bodies.cost --json

The starting point is the expected case of hardware/cx_cost/reassess.py, recomputed on every call. data/scope.csv
gives the quantity of each line on each body, data/prices.csv newer prices and the lines other bodies add, and
data/rates.json the tax, duty, reserve, the dated exchange rate for prices in yuan and the rules that hold for every body. Price classes: listing = a public price page seen on the date given;
maker_bill = the price in the maker's own parts list; carried = taken over from the earlier bill, never confirmed;
estimate = a judgement. Only a listing counts as confirmed, and even that is not a quotation. Nothing was bought.
The import duty is given as a range (data/rates.json); totals use the rate in force and stand beside both ends. Every body pays the same price for
the same servo. servo_prices in data/rates.json holds what else is asked for it, and ``servos`` gives the change for all bodies.
"""
import argparse
import csv
import json
from decimal import ROUND_HALF_UP, Decimal as D
from functools import lru_cache
from pathlib import Path

from . import ROBOTS
from .model import DATA

OLD = {"fable": "4859.92", "codex": "5380.98"}
GUESSED = "2026-12-15"          # date of the bill whose estimates have no page to look at


def cents(x):
    return D(x).quantize(D("0.01"), rounding=ROUND_HALF_UP)


def read(name):
    with open(DATA / name, newline="") as f:
        return list(csv.DictReader(f))


@lru_cache(1)
def rates():
    return json.loads((DATA / "rates.json").read_text(), parse_float=D)


@lru_cache(1)
def earlier():
    """Both earlier totals from their own scripts, and the expected lines of the later one."""
    from fable import cost as fable_cost
    from hardware.cx_cost import reassess
    report = reassess.report()
    lines = {r["id"]: r for r in report["items"] if r["case"] == "expected" and r["phase"] in ("installed", "freight")}
    return dict(fable=fable_cost.total(fable_cost.load(), "B")["expected"]["total"],
                codex=str(report["cases"]["expected"]["dry"]["total"])), lines


@lru_cache(1)
def first_seen():
    """{line: (link, date)} of the carried prices, from the bill they came from. That bill is of 14 December 2026."""
    from hardware.cx_cost import reassess
    folder = Path(reassess.__file__).parent
    bill = {r["id"]: r for r in json.loads((folder.parents[1] / "fable" / "design" / "bom.json").read_text())["lines"]}
    with open(folder / "reassessment.csv", newline="") as f:
        refs = {r["id"]: bill.get(r["ref"], {}) for r in csv.DictReader(f)}
    return {k: (r.get("url") or "", (r.get("checked") or "2026-12-14")[:10]) for k, r in refs.items()}


@lru_cache(1)
def servos():
    """What is asked for the servo of every arm, dearest first: who, confirmed or not, and the ``price`` as ``lines`` takes it. The first is the one in the sums."""
    out = []
    for z in rates()["servo_prices"]:
        usd = z["usd"] if "usd" in z else cents(z["rmb"] / rates()["rmb_per_usd"])
        out.append(dict(who=z["who"], confirmed=z["class"] == "listing", price=dict({k: z[k] for k in ("class", "link", "checked")}, usd=usd)))
    return out


def lines(body, change=None):
    """Every line of one body, zero quantities left out. ``change``: {line: dict(qty, and usd, link, checked if the price changes too)} for a
    version of the body that isn't one of ROBOTS (data/decision.json)."""
    change = change or {}
    old = earlier()[1]
    new = {r["id"]: r for r in read("prices.csv")}
    out = []
    for s in read("scope.csv"):
        key, other = s["id"], change.get(s["id"], {})
        quantity = D(str(other.get("qty", s[body])))
        if not quantity:
            continue
        if key in new:
            n = new[key]
            usd = cents(D(n["unit_rmb"]) / rates()["rmb_per_usd"]) if n["unit_rmb"] else D(n["unit_usd"])
            row = dict(item=n["item"], unit=n["unit"], unit_usd=usd, basis=n["class"], link=n["link"],
                       checked=n["checked"], note=n["note"], rmb=n["unit_rmb"])
        else:
            o = old[key]
            row = dict(item=o["item"], unit=o["unit"], unit_usd=D(o["price"]), basis=o["basis"], link=o["source"],
                       checked=o["checked_utc"], note=o["evidence"])
            if o["basis"] == "carried":
                row["link"], row["checked"] = first_seen()[key]
        row["checked"] = row["checked"] or GUESSED
        if "usd" in other:
            row.update(unit_usd=D(str(other["usd"])), basis=other["class"], link=other["link"], checked=other["checked"])
        out.append(dict(id=key, group=s["group"], qty=quantity, usd=quantity * row["unit_usd"], china=s["from_china"] == "1",
                        why=s["why"], confirmed=row["basis"] == "listing", **row))
    return out


def total(body, hand_usd=None, duty="duty_china", change=None):
    """Delivered cost. ``hand_usd`` replaces the goods of both common hands and must hold any duty on the new ones.
    ``duty``: the rate of data/rates.json for the lines from China. duty_low is an exclusion for small motors, so it holds for the servos alone,
    and every other line keeps the rate in force. ``change``: as in ``lines``."""
    rate, rows = rates(), lines(body, change)
    if hand_usd is not None:
        rows = [r for r in rows if r["group"] != "hand"]
        rows.append(dict(id="hand", group="hand", qty=D(1), usd=D(str(hand_usd)), china=False, basis="estimate", confirmed=False))
    goods = sum((r["usd"] for r in rows if r["group"] != "freight"), D(0))
    freight = sum((r["usd"] for r in rows if r["group"] == "freight"), D(0))
    of = lambda r: rate["duty_china" if duty == "duty_low" and r["id"] not in rate["servo_lines"] else duty]
    paid = sum((r["usd"] * of(r) for r in rows if r["china"]), D(0))
    tax = goods * rate["sales_tax"]
    delivered = cents(goods + tax + freight + paid)
    basis, group = {}, {}
    for r in rows:
        basis[r["basis"]] = basis.get(r["basis"], D(0)) + r["usd"]
        group[r["group"]] = group.get(r["group"], D(0)) + r["usd"]
    reserved = cents(delivered * (1 + rate["reserve"]))
    ends = [total(body, hand_usd, k, change)["with_reserve"] for k in ("duty_low", "duty_high")] if duty == "duty_china" else []
    return dict(body=body, lines=len(rows), goods=cents(goods), tax=cents(tax), freight=cents(freight), duty=cents(paid),
                delivered=delivered, with_reserve=reserved, ceiling=rate["ceiling_usd"], under=reserved < rate["ceiling_usd"],
                basis={k: cents(v) for k, v in sorted(basis.items())}, groups={k: cents(v) for k, v in sorted(group.items())},
                unconfirmed_lines=sum(not r["confirmed"] for r in rows),
                unconfirmed_usd=cents(sum((r["usd"] for r in rows if not r["confirmed"]), D(0))), reserve_range=ends)


def save():
    """data/costs.csv: one row per line, with the quantity on each body."""
    seen = {}
    for body in ROBOTS:
        for r in lines(body):
            seen.setdefault(r["id"], dict(r, on={}))["on"][body] = r["qty"]
    with open(DATA / "costs.csv", "w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["id", "group", "item", "unit", "unit_usd", "unit_rmb", "confirmed", "class", "date", "link", *ROBOTS, "from_china"])
        for r in seen.values():
            out.writerow([r["id"], r["group"], r["item"], r["unit"], r["unit_usd"], r.get("rmb", ""), "yes" if r["confirmed"] else "no", r["basis"],
                          r["checked"], r["link"] or "none", *(r["on"].get(b, 0) for b in ROBOTS), int(r["china"])])


def bridge():
    """What moved between the later earlier bill and the common scope of the reference body."""
    old = earlier()[1]
    new = total("outboard155")
    repriced = sum((r["usd"] - old[r["id"]]["usd"] for r in lines("outboard155")), D(0))
    tax = rates()["sales_tax"]
    return dict(earlier=earlier()[0], start=D(earlier()[0]["codex"]), repriced_with_tax=cents(repriced * (1 + tax)),
                duty_now_explicit=new["duty"], common_scope=new["delivered"], with_reserve=new["with_reserve"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    what = ap.add_mutually_exclusive_group()
    what.add_argument("--lines", metavar="BODY", choices=ROBOTS)
    what.add_argument("--open", metavar="BODY", choices=ROBOTS)
    what.add_argument("--bridge", action="store_true")
    what.add_argument("--json", action="store_true")
    what.add_argument("--csv", action="store_true")
    ap.add_argument("--hand-usd", type=float)
    a = ap.parse_args()
    if a.csv:
        return save()
    if a.lines or a.open:
        rows = lines(a.lines or a.open)
        if a.open:
            rows = sorted((r for r in rows if not r["confirmed"]), key=lambda r: -r["usd"])
        for r in rows:
            print(f"{r['id']:16} {r['group']:9} {r['qty']:>5} {r['unit']:7} {r['unit_usd']:>9.3f} {r['usd']:>9.2f}  "
                  f"{'confirmed' if r['confirmed'] else 'not conf.'} {r['basis']:10} {r['checked']}  {r['item']}  {r['link'] or 'no link'}")
        return
    if a.bridge:
        print(json.dumps(bridge(), indent=1, default=str))
        return
    table = [total(body, a.hand_usd) for body in ROBOTS]
    if a.json:
        print(json.dumps(table, indent=1, default=str))
        return
    for t in table:
        print(f"{t['body']:18} goods {t['goods']:>8}  tax {t['tax']:>7}  duty {t['duty']:>7}  freight {t['freight']:>7}  "
              f"delivered {t['delivered']:>8}  +10% {t['with_reserve']:>8} ({t['reserve_range'][0]} to {t['reserve_range'][1]})  {'under' if t['under'] else 'OVER':5}  "
              f"unconfirmed {t['unconfirmed_lines']}/{t['lines']} lines, {t['unconfirmed_usd']}")
    for text in rates()["rules"]:
        print(text)


if __name__ == "__main__":
    main()
