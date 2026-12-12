"""US planning estimate. Exact listed currencies, no implied precision on quotes."""
import csv
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

from robot.storage import ROOT

D = Decimal
H = ROOT / "hardware"


def read(name):
    with (H / name).open() as f:
        return list(csv.DictReader(f))


def usd(amount):
    return f"${amount.quantize(D('.01'),rounding=ROUND_HALF_UP):,.2f}"


def breakdown(rows, tax=D(".08"), shipping=D(125)):
    by_group = {}
    uncertain = D(0)
    for row in rows:
        assert row["source"].startswith("https://") and row["availability"]
        amount = int(row["quantity"])*D(row["unit_usd"])
        by_group[row["group"]] = by_group.get(row["group"],D(0))+amount
        if row["price_basis"] == "estimate":
            uncertain += amount
    parts = sum(by_group.values())
    by_group.update(subtotal=parts, tax=tax*parts, freight=shipping,
                    total=parts*(1+tax)+shipping, estimated_lines=uncertain,
                    high=(parts+D(".25")*uncertain)*(1+tax)+shipping+75)
    return by_group


def make():
    standard = read("parts.csv")
    extra = read("belt.csv")
    assert "DM-J4340P" in standard[0]["component"]
    can, belt = breakdown(standard),breakdown(standard[1:]+extra)
    lines = ["# One-build cost · 2026-12-12 USD", "",
             "Planning estimates for US delivery. No purchases, binding quotes or stock reservations.",
             "The belt build is the working choice. CAN replaces all four horizontal drives.",
             "", "| Cost | Belt | CAN |","|---|---:|---:|"]
    for key in belt:
        label = {"estimated_lines":"Of subtotal, estimated lines","high":"Adverse estimate"}.get(key,key.title())
        lines.append(f"| {label} | {usd(belt[key])} | {usd(can[key])} |")
    lines += ["", f"CAN adds {usd(can['total']-belt['total'])} delivered. The belt option has {usd(2500-belt['total'])} nominal room.",
              "Freight includes a pooled import/warehouse allowance. Tax is an assumed 8% on merchandise.",
              "The adverse column calculation adds 25% to unquoted estimates and $75 to freight before",
              "applying merchandise tax. It is a scenario, not a confidence interval. No allowance",
              "for independent certification or contractor labor. Tools, camera, printer access, laptop",
              "and assembly labor are supplied. The laptop remains offboard. The electronics budget covers",
              "local microcontrollers and a radio link. No onboard GPU or second depth camera.",
              "", "## Source ledger", "",
              "Catalog references for estimates identify sourcing channels only. Verify exact fit, pack count,",
              "stock, freight, duties and DC ratings before release. A search or distributor family link",
              "does not constitute a supplier quote. Recalculate with `python -m scripts.bom`.", ""]
    for title, rows in (("Shared parts",standard[1:]),("Belt only",extra),("CAN only",standard[:1])):
        lines += [f"### {title}","","| Item | Qty | Each | Extended | Basis | Availability |",
                  "|---|---:|---:|---:|---|---|"]
        for r in rows:
            qty = int(r["quantity"])
            unit = D(r["unit_usd"])
            lines.append(f"| [{r['component']}]({r['source']}) | {qty} | {usd(unit)} | {usd(qty*unit)} | {r['price_basis']} | {r['availability']} |")
        lines.append("")
    lines += ["## Separate expenses", "",
              "Allow $10–25 for an initial scale if none is available, $15–35 in extra trial filament,",
              "$15–40 in sacrificial belts and pads and $20–60 for a spare test bracket. These are",
              "optional prototype iterations. Reusable build parts stay in the table once.",
              "Plan $4–12 per replacement pad/sleeve set plus ordinary cleaning supplies and the",
              "existing vacuum's consumables. Replacement intervals, electricity and battery life",
              "are unknown pending endurance tests. Optional extra camera and certified safety",
              "equipment have no quote. Safety functions for the proposed supervised prototype",
              "remain in the base subtotal. No consumer deployment is assumed.",""]
    (H/"BOM.md").write_text("\n".join(lines))
    print("Belt",usd(belt["total"]),"CAN",usd(can["total"]))


if __name__ == "__main__":
    make()
