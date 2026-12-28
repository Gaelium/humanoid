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


# Parts replaced after the totals were frozen: hand-cost.md, hardware/cx_cost and their tests count on them. The ledger shows the new part with its price, the totals keep the old one.
REPLACED = {"https://www.adafruit.com/product/4541": dict(
    component="50 kg single point load cell Phidgets 3135 one per wrist", unit_usd="7.00", source="https://www.phidgets.com/?prodid=226",
    availability="40 in stock 27 December 2026. Totals above still hold $7.90 for the cells of the first design")}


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


def make(target=H/"BOM.md"):
    standard = read("parts.csv")
    extra = read("belt.csv")
    assert "DM-J4340P" in standard[0]["component"]
    brakes=read("holding.csv")
    hardware = standard[1:]+extra+brakes
    can,belt = breakdown(standard+brakes),breakdown(hardware)
    r1=breakdown(standard[1:]+extra)
    direct=[]
    for r in hardware:
        amount=r["unit_usd"]
        if "23HE30-2804S" in r["component"]:
            amount="14.09"
        if "DM542T" in r["component"]:
            amount="19.02"
        direct.append(dict(r,unit_usd=amount))
    pooled=breakdown(direct,shipping=D("150"))
    assert sum(int(r["quantity"]) for r in direct if r["unit_usd"]=="14.09")==6
    assert sum(int(r["quantity"]) for r in direct if r["unit_usd"]=="19.02")==8
    lines = ["# One-build cost · 2026-12-12 USD", "",
             "Planning estimates for US delivery. No purchases, binding quotes or stock reservations.",
             "The belt build with added spring brakes is the working choice. CAN replaces all four horizontal drives.",
             "These figures retain the first jaw allowance. See [F39f hand costs](hand-cost.md) before using these totals.",
             "", "| Cost | Belt with US stock | Same belt design, pooled import | CAN |","|---|---:|---:|---:|"]
    for key in belt:
        label = {"estimated_lines":"Of subtotal, estimated lines","high":"Adverse estimate"}.get(key,key.title())
        lines.append(f"| {label} | {usd(belt[key])} | {usd(pooled[key])} | {usd(can[key])} |")
    lines += ["", f"CAN adds {usd(can['total']-belt['total'])} delivered. The US-stock belt case exceeds target by {usd(belt['total']-2500)}.",
              f"Adding the [holding hardware](../design/stops.md) to the {usd(r1['total'])} R1 estimate costs",
              f"{usd(belt['total']-r1['total'])} delivered. Do not drop these functions to save money.",
              "Both belt columns specify the same parts. The second substitutes the supplier’s direct",
              "five-unit prices of $14.09 for six 23HE30 motors and $19.02 for eight DM542Ts.",
              f"Allow $150 pooled shipping and duties. It fits only up to {usd(2500-pooled['total']+pooled['freight'])}",
              "combined freight and duties with all other inputs fixed. The first column uses $125.",
              "Neither allowance is quoted. A higher landed price would erase the savings.",
              "",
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
    for title, rows in (("Shared parts",standard[1:]),("Added spring brakes",brakes),("Belt only",extra),("CAN only",standard[:1])):
        lines += [f"### {title}","","| Item | Qty | Each | Extended | Basis | Availability |",
                  "|---|---:|---:|---:|---|---|"]
        for r in rows:
            r = dict(r, **REPLACED.get(r["source"], {}))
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
              "remain in the base subtotal. No consumer deployment is assumed.","",
              "See [G2 floor reach](access.md) for the three architecture",
              "changes against the provisional full reader scenario. The",
              "outboard alternative adds $29.91 in estimated frame and loom",
              "cost if it reuses the current drive and rail system.",""]
    target.write_text("\n".join(lines))
    print("Belt",usd(belt["total"]),"Pooled",usd(pooled["total"]),"CAN",usd(can["total"]))


if __name__ == "__main__":
    make()
