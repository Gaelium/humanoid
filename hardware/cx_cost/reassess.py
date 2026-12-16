"""Rebuild the quantity and cost bridge without altering any historical bill.

Run python -m hardware.cx_cost.reassess, optionally --bridge, --items or --json.
Only local tracked inputs. All quantities apply to one complete two-arm set.
"""
import argparse
from collections import defaultdict
import csv
from decimal import Decimal as D
import json
import sys

from . import audit

CASES = ("economical", "expected", "conservative")
PHASES = ("installed", "freight", "prototype", "prototype_shipping",
          "tools", "spares", "contingency")
# Assign costs formerly added without a Fable line to the function they serve.
LEAN_REF = dict(finish_arm="c04", finish_hand="c46", inspection="c46",
                shims="c45", enclosure="n06")
FAMILIES = {
    "motion and structure": "c01 c02 c03 c05 c06 c07 c09 c10 c11 c12 c32 c33 c34 c35 c36 c37 n13",
    "frame and guards": "c13 c14 c15 c57 c58 n05 n07 n08 n09 n10 n11",
    "power and deck": "c16 c17 c18 c19 n06 n14",
    "harness": "c20",
    "brakes and stops": "c08 c21 c22 c23 c39 c40 c41 n12",
    "fabrication and hands": "c04 c29 c42 c43 c44 c45 c46 c47 c48 c49 c50 c51 c52 c53 c54 c55 c56",
    "control and fixtures": "c24 c25 c26 c27 c28 c30 c31 c38 n18 n21 n24",
    "onboard compute": "n17",
    "separate reserves": "n22 n23 n26",
    "shipping": "n29",
}
FAMILY = {r: k for k, values in FAMILIES.items() for r in values.split()}


def unique(rows, field):
    table = {}
    for row in rows:
        key = row[field]
        if not key or key in table or None in row or any(v is None for v in row.values()):
            raise ValueError(f"Missing or duplicate record {key}")
        table[key] = row
    return table


def quantity(value, case):
    """Use one count across cases or an explicit ordered triple."""
    parts = value.split("/")
    if len(parts) not in (1, 3):
        raise ValueError(f"Invalid quantity {value}")
    q = D(parts[CASES.index(case)] if len(parts) == 3 else value)
    if not q.is_finite() or q < 0 or q != q.to_integral_value():
        raise ValueError(f"Invalid count {value}")
    return q


def evaluate(row, case, frozen, lean, sources):
    ref, key = row["ref"], row["id"]
    if (ref not in FAMILY and ref != "extra") or row["phase"] not in PHASES:
        raise ValueError(f"Unmapped {key}")
    if not row["item"] or not row["assignment"] or not row["unit"]:
        raise ValueError(f"Undocumented {key}")
    need = quantity(row["required"], case)
    bought = need if row["buy"] == "=" else quantity(row["buy"], case)
    if bought < need:
        raise ValueError(f"Insufficient {key} purchased")
    token = row[case]
    basis, source, checked, note = "estimate", "", "", ""
    if token == "B":
        historical = frozen[ref]
        unit = D(historical["expected"])
        basis = "carried"
        note = "Fable B " + historical["basis"] + " at " + audit.SOURCE
        source = ("https://github.com/Gaelium/humanoid/blob/" + audit.SOURCE +
                  "/fable/design/bom.json")
    elif token == "L":
        old = lean[key]
        if (old["ref"] or LEAN_REF.get(key, "extra")) != ref or old["unit"] != row["unit"]:
            raise ValueError(f"Mismatched prior unit {key}")
        unit = D(old["usd"])
        basis = {"price": "listing", "estimate": "estimate", "carry": "carried"}[old["basis"]]
        source, checked, note = old["source"], old["checked_utc"], old["assumption"]
    elif token.startswith("@"):
        listing = sources[token[1:]]
        pack = D(listing["pack"])
        if pack <= 0 or bought % pack:
            raise ValueError(f"Not a complete pack of {key}")
        unit = D(listing["usd"])/pack
        basis, source, checked = "listing", listing["source"], listing["checked_utc"]
        note = listing["sku"] + " · " + listing["evidence"]
    else:
        # A bare monetary value is always an engineering estimate, even
        # when its numerical value matches a supplier's generic price.
        unit = D(token)
    if not unit.is_finite() or unit <= 0:
        raise ValueError(f"Bad unit price {key}")
    if basis == "listing" and (not source.startswith("https://") or not checked):
        raise ValueError(f"Unaudited listing {key}")
    return dict(case=case, id=key, ref=ref, phase=row["phase"], item=row["item"],
                unit=row["unit"], required=need, buy=bought, price=unit, usd=bought*unit,
                residual_units=bought-need, basis=basis, source=source, checked_utc=checked,
                evidence=note, assignment=row["assignment"])


def benchmark(frozen, lean):
    """Four immutable prior columns. The checkpoint rounds after tax."""
    ref = audit.reference(frozen.values())
    billed = {k: dict(
        checkpoint=D(r["checkpoint_qty"] or "0")*D(r["checkpoint_usd"] or "0"),
        repriced=D(r["R"])*D(r["expected"]),
        fable=D(r["B"])*D(r["expected"]), lean=D(0))
        for k, r in frozen.items() if D(r["B"])}
    if set(billed) != set(FAMILY):
        raise ValueError("Expected coverage of every active Fable B row")
    billed["n29"]["checkpoint"] = ref["checkpoint"]["freight"]
    for k, r in lean.items():
        if r["phase"] in ("repeat", "mobile", "freight"):
            billed[r["ref"] or LEAN_REF[k]]["lean"] += audit.extension(r)
    previous = dict(checkpoint=ref["checkpoint"]["total"],
                    repriced=ref["R"]["expected"]["total"],
                    fable=ref["B"]["expected"]["total"],
                    lean=audit.scenario(lean)["cradle"]["total"])
    for case, total in previous.items():
        goods = sum(v[case] for k, v in billed.items() if k != "n29")
        freight = billed["n29"][case]
        if case == "checkpoint":
            compare = audit.money(goods*(1+audit.TAX)+freight)
        else:
            compare = audit.delivered(goods, freight)["total"]
        if compare != total:
            raise ArithmeticError(f"Prior bill does not reconcile {case}")
    return previous, billed


def totals(rows):
    phases = {p: D(0) for p in PHASES}
    basis = defaultdict(D)
    for row in rows:
        phases[row["phase"]] += row["usd"]
        if row["phase"] == "installed":
            basis[row["basis"]] += row["usd"]
    goods, freight = phases["installed"], phases["freight"]
    dry = audit.delivered(goods, freight)
    if sum(basis.values()) != goods:
        raise ArithmeticError("Evidence classes overlap")
    accessory = {p: audit.delivered(phases[p], phases["prototype_shipping"]
                                    if p == "prototype" else D(0))["total"]
                 for p in ("prototype", "tools", "spares", "contingency")}
    first = audit.delivered(goods+phases["prototype"], freight+phases["prototype_shipping"])
    return dict(dry=dry, basis=dict(basis), pretax=phases, separate_delivered=accessory,
                first_without_tools_spares_or_rework=first["total"],
                headroom=audit.TARGET-dry["total"], qualified_household_usd=None)


def report():
    frozen = unique(audit.read("reference.csv"), "id")
    lean = audit.resolve(audit.read("bom.csv"), audit.read("substitutions.csv"), "lean")
    rules = unique(audit.read("reassessment.csv"), "id")
    sources = unique(audit.read("review_sources.csv"), "key")
    previous, bridge = benchmark(frozen, lean)
    items, cases = [], {}
    for case in CASES:
        lines = [evaluate(row, case, frozen, lean, sources) for row in rules.values()]
        if {r["ref"] for r in lines} != set(bridge) | {"extra"}:
            raise ValueError("Missing functional assignment")
        items.extend(lines)
        cases[case] = totals(lines)
        for ref, ledger in bridge.items():
            connected = [r for r in lines if r["ref"] == ref]
            ledger[case] = sum((r["usd"] for r in connected
                                if r["phase"] in ("installed", "freight")), D(0))
        # Keep millimetre and sensor rates unrounded through reconciliation.
        exact = cases[case]["pretax"]
        if sum(v[case] for v in bridge.values()) != exact["installed"] + exact["freight"]:
            raise ArithmeticError(f"Items unaccounted for in {case}")
    rows = [dict(ref=k, family=FAMILY[k], **v, delta_fable=v["expected"]-v["fable"],
                 delta_lean=v["expected"]-v["lean"],
                 assignments=" ".join(r["id"] for r in rules.values() if r["ref"] == k))
            for k, v in bridge.items()]
    family = {}
    for name in FAMILIES:
        group = [row for row in rows if row["family"] == name]
        family[name] = {c: sum(row[c] for row in group)
                        for c in (*previous, *CASES, "delta_fable", "delta_lean")}
    # Cost on a like scope before any repricing. Keep Fable shipping and tax.
    original = audit.reference(frozen.values())["B"]["expected"]
    separate = sum(bridge[r]["fable"] for r in ("n22", "n23", "n26"))
    matching = audit.delivered(original["goods"] - separate - bridge["n17"]["fable"] +
                               bridge["n17"]["expected"], original["freight"])
    return dict(prior=previous, normalized_fable_dry=matching, cases=cases,
                family=family, bridge=rows, items=items,
                excluded={k: r["item"] for k, r in lean.items() if r["phase"] == "open"},
                supplied=[r["item"] for r in lean.values() if r["phase"] == "supplied"])


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    fmt = cli.add_mutually_exclusive_group()
    for name in ("bridge", "items", "json"):
        fmt.add_argument("--"+name, action="store_true")
    args = cli.parse_args()
    data = report()
    if args.bridge or args.items:
        rows = data["bridge" if args.bridge else "items"]
        out = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator="\n")
        out.writeheader()
        out.writerows(rows)
    elif args.json:
        print(json.dumps(data, indent=2, default=str))
    else:
        print("Delivered prior bills (USD)", {k: str(v) for k, v in data["prior"].items()})
        print("Fable without reserves, cradle replacing relay computer",
              data["normalized_fable_dry"]["total"])
        for case in CASES:
            entry = data["cases"][case]
            print(case, "dry", {k: str(v) for k, v in entry["dry"].items()})
            print("  evidence", {k: str(v) for k, v in entry["basis"].items()})
            print("  extras", {k: str(v) for k, v in entry["separate_delivered"].items()})
            print("  first including fixtures and setup, before tools, spares or rework",
                  entry["first_without_tools_spares_or_rework"])
        print("Pre-tax bridge | Fable B | prior lean | expected | vs Fable B | vs lean")
        for name, group in data["family"].items():
            print(name, *(f"{group[k]:.2f}" for k in (
                "fable", "lean", "expected", "delta_fable", "delta_lean")), sep=" | ")
        print("Supplied or assumed available", ", ".join(data["supplied"]))
        print("Full household qualification remains unpriced.")


if __name__ == "__main__":
    main()
