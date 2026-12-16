"""Reconcile two frozen ledgers, then cost the Codex dry build independently.

Use python -m hardware.cx_cost.audit from the repository root. Monetary fields
are decimal strings in the JSON report. No network, Git writes or robot code.
"""
import argparse
import csv
from decimal import Decimal as D, ROUND_HALF_UP
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SOURCE = "9824e719022a6a34198d291a9e92998af14a4aaa"
DIGEST = "4ddfa1f8deb68d34e9be49c44bd9852c1d151a70afb56092cc754f520f3cf7ca"
TAX = D(".08")
TARGET = D("5000")
LEVELS = ("low", "expected", "high")
OPTIONS = ("R", "A", "B", "C")


def money(value):
    return value.quantize(D(".01"), rounding=ROUND_HALF_UP)


def read(name):
    with (ROOT / name).open(newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def source_rows(path):
    """Read only the committed BOM. Exclude its computed totals and all code."""
    data = Path(path).read_bytes()
    if sha256(data).hexdigest() != DIGEST:
        raise ValueError(f"Expected frozen fable/design/bom.json at {SOURCE}")
    for line in json.loads(data, parse_float=str, parse_int=str)["lines"]:
        original = line.get("checkpoint") or {}
        yield dict(id=line["id"], group=line["subsystem"], basis=line["source_class"],
                   checkpoint_qty=original.get("qty", ""),
                   checkpoint_usd=original.get("unit_usd", ""),
                   **{key: line["qty"][key] for key in OPTIONS},
                   **{key: line["unit_usd"][key] for key in LEVELS})


def delivered(goods, freight, tax=TAX):
    # Fable rounds goods and tax separately, including fractional A quantities.
    if not tax.is_finite() or not 0 <= tax <= 1:
        raise ValueError("Tax must be a fraction between 0 and 1")
    return dict(goods=money(goods), tax=money(goods * tax), freight=money(freight),
                total=money(goods) + money(goods * tax) + money(freight))


def reference(rows):
    """Retain original tax, shipping and rounding for historical comparisons."""
    bare = sum(D(r["checkpoint_qty"]) * D(r["checkpoint_usd"])
               for r in rows if r["checkpoint_qty"])
    # The checkpoint sums unrounded items before final cent rounding.
    out = {"checkpoint": {"raw_goods": bare, "freight": D("155.90"),
                          "total": money(bare * (1 + TAX) + D("155.90"))}}
    for configuration in OPTIONS:
        out[configuration] = {}
        for level in LEVELS:
            goods = freight = D(0)
            for row in rows:
                value = D(row[configuration]) * D(row[level])
                if row["group"] == "logistics":
                    freight += value
                else:
                    goods += value
            out[configuration][level] = delivered(goods, freight)
    return out


LAYERS = {
    "sensitivity": (),
    "consolidated": ("consolidate",),
    "lean": ("consolidate", "market"),
    "finite_life": ("consolidate", "market", "finite"),
}
SHIPPING = {"freight", "prototype_shipping"}
OTHER = {"open", "supplied", "option", "maintenance"}
STAGES = {"repeat", "mobile", "spares", "prototype", "tools"} | SHIPPING | OTHER


def extension(row):
    """Fail on unknown costs. Only explicitly priced rows enter a cash scenario."""
    if not row["usd"]:
        raise ValueError(f"Unpriced {row['id']}")
    return D(row["qty"]) * D(row["usd"])


def check(row):
    name = row["id"]
    if (not name or not row["item"] or not row["assumption"] or not row["unit"]
            or not row["group"] or row["phase"] not in STAGES or None in row):
        raise ValueError(f"Invalid fields on {name}")
    basis = row["basis"]
    if basis not in {"owner", "price", "carry", "estimate", "unknown", "included"}:
        raise ValueError(f"Bad evidence class on {name}")
    if not D(row["qty"]).is_finite() or D(row["qty"]) <= 0:
        raise ValueError(f"Bad quantity on {name}")
    if ((row["phase"] == "open") != (basis == "unknown")
            or (basis == "unknown") != (row["usd"] == "")
            or (row["phase"] == "supplied") != (basis == "owner")):
        raise ValueError(f"Unknown and owner costs must stay separate on {name}")
    if row["usd"]:
        cost = extension(row)
        if not cost.is_finite() or cost < 0 or (cost == 0) != (basis in {"owner", "included"}):
            raise ValueError(f"Bad cost on {name}")
    url = row["source"]
    if ((basis in {"price", "included"} and not url)
            or (url and not url.startswith("https://"))
            or bool(url) != bool(row["checked_utc"])):
        raise ValueError(f"Invalid price source on {name}")


def resolve(rows, changes, variant):
    """A substitution replaces precisely one existing line and keeps its phase."""
    active = {}
    for row in rows:
        check(row)
        if row["id"] in active:
            raise ValueError(f"Duplicate item {row['id']}")
        active[row["id"]] = row
    for layer in LAYERS[variant]:
        seen = set()
        for sub in changes:
            if sub["layer"] != layer:
                continue
            name = sub["id"]
            if name in seen or name not in active or active[name]["phase"] in OTHER:
                raise ValueError(f"Invalid substitution {name}")
            seen.add(name)
            active[name] = {**active[name], **sub}
            check(active[name])
    return active


def breakdown(rows, field):
    parts = {}
    for row in rows:
        key = row[field]
        parts[key] = parts.get(key, D(0)) + extension(row)
    return parts


def scenario(items, tax=TAX):
    phases = breakdown([r for r in items.values() if r["phase"] not in OTHER], "phase")
    installed = [r for r in items.values() if r["phase"] in {"repeat", "mobile"}]
    repeat = phases["repeat"]
    mobile = repeat + phases["mobile"]
    prototype = mobile + phases["prototype"]
    extra = phases["spares"] + phases["tools"]
    freight = phases["freight"]
    first_freight = freight + phases["prototype_shipping"]
    price = delivered(mobile, freight, tax)
    return {
        "tethered": delivered(repeat, freight, tax),
        "cradle": price,
        "first_build": delivered(prototype, first_freight, tax),
        "first_with_tools_and_spares": delivered(prototype + extra, first_freight, tax),
        "over_target": price["total"] - TARGET,
        "phases": phases,
        "installed_groups": breakdown(installed, "group"),
        "installed_basis": breakdown(installed, "basis"),
        "one_tax_point": money(mobile / 100),
    }


def stress(items, frozen, tax):
    """One-factor comparisons. A favorable case is not an achievable order."""
    refs = {r["id"]: r for r in frozen}
    installed = [v for v in items.values() if v["phase"] in {"repeat", "mobile"}]
    phases = breakdown([v for v in items.values() if v["phase"] not in OTHER], "phase")
    goods = phases["repeat"] + phases["mobile"]
    freight = phases["freight"]
    shop = sum(extension(v) for v in installed if v["group"] == "shop")
    hours = sum(D(v["qty"]) for v in installed if v["group"] == "shop")
    uncertain = sum(extension(v) for v in installed if v["basis"] in {"estimate", "carry"})
    carried = [v for v in installed if v["basis"] == "carry"]
    savings = sum(extension(v) - D(v["qty"]) * D(refs[v["ref"]]["low"]) for v in carried)
    reduction = money(goods - (TARGET - freight) / (1 + tax))
    while delivered(goods - reduction, freight, tax)["total"] >= TARGET:
        reduction += D(".01")
    return {
        "tax_zero": delivered(goods, freight, D(0))["total"],
        "freight_plus_100": delivered(goods, freight + 100, tax)["total"],
        "repeat_shop_cost_excluded": delivered(goods - shop, freight, tax)["total"],
        "repeat_shop_rate_84": delivered(goods - shop + hours * 84, freight, tax)["total"],
        "carry_all_at_fable_low": delivered(goods - savings, freight, tax)["total"],
        "unquoted_plus_25pct": delivered(goods + uncertain / 4, freight, tax)["total"],
        "goods_reduction_below_target": reduction,
    }


def options(items, tax):
    def cost(names):
        return sum(extension(items[name]) for name in names.split())

    # Preserve output support. Extra freight, redesign and fit are unresolved.
    return {
        "legacy_converter": money((cost("clearance") - cost("converter")) * (1 + tax)),
        "two_views": money(cost("second_view second_mount") * (1 + tax)),
        "arm_can": money((cost("can can_bus") -
                          cost("arms arm_drivers reductions arm_enc")) * (1 + tax)),
        "tube_stock": money((cost("stock_tube") - cost("mast mast_cut")) * (1 + tax)),
    }


def harness(items, reference_b, old_harness):
    """Replace Fable B c20 alone at the historical tax rate. Scope stays fixed."""
    loom = sum(extension(v) for v in items.values() if v["ref"] == "c20")
    cables = sum(extension(items[name]) for name in ("stepflex", "brakeflex", "handflex", "signals"))
    goods = reference_b["goods"]
    return {"moving_cables": cables, "whole_harness": loom,
            "fable_B_with_this_harness": delivered(
                goods - old_harness + loom, reference_b["freight"])["total"]}


def reconcile(items, frozen):
    """Bridge Fable B installed scope to lean, before either tax or freight."""
    groups = {
        "host_spares_rework": "n17 n22 n23 n26",
        "frame": "c13 c57 c58 n07",
        "harness": "c20",
        "protection": "c08 c21 c22 c23 n12",
        "fabrication": "c46 finish_arm finish_hand inspection shims",
        "power": "c16 c17 c18 c19 n14 enclosure",
        "motion": "c01 c03 c06 c09 c10 c12 c33 c34 n13",
    }
    prior = {r["id"]: D(r["B"]) * D(r["expected"]) for r in frozen
             if r["group"] != "logistics" and D(r["B"])}
    revised = {}
    for item in items.values():
        if item["phase"] in ("repeat", "mobile"):
            key = item["ref"] or item["id"]
            revised[key] = revised.get(key, D(0)) + extension(item)
    delta = {key: revised.get(key, D(0)) - prior.get(key, D(0))
             for key in prior.keys() | revised.keys()}
    result = {}
    for group, keys in groups.items():
        result[group] = sum(delta.pop(k) for k in keys.split())
    result["other"] = sum(delta.values(), D(0))
    return result


def report(tax=TAX, verify=None):
    frozen = read("reference.csv")
    if verify and list(source_rows(verify)) != frozen:
        raise ValueError("Frozen extract differs")
    rows, changes = read("bom.csv"), read("substitutions.csv")
    active_b = {r["id"]: r for r in frozen if D(r["B"])}
    if {r["ref"] for r in rows if r["ref"]} != set(active_b):
        raise ValueError("Audit does not cover all Fable B rows")
    for item in rows:
        if item["basis"] == "carry":
            old = active_b[item["ref"]]
            if D(item["qty"]) != D(old["B"]) or D(item["usd"]) != D(old["expected"]):
                raise ValueError(f"Mislabeled inherited allowance {item['id']}")
    if {s["layer"] for s in changes} != set(LAYERS["finite_life"]):
        raise ValueError("Unexpected substitution layers")
    variants = {k: resolve(rows, changes, k) for k in LAYERS}
    comparison = reference(frozen)
    prices = {k: scenario(v, tax) for k, v in variants.items()}
    return {
        "source": SOURCE, "currency": "USD", "target": TARGET,
        "historical_tax": TAX, "scenario_tax": tax, "historical": comparison,
        "fable_B_by_basis": breakdown(
            [dict(r, qty=r["B"], usd=r["expected"]) for r in active_b.values()], "basis"),
        "dry": prices, "lean_stress": stress(variants["lean"], frozen, tax),
        "lean_options": options(variants["lean"], tax),
        "lean_goods_delta_from_B": reconcile(variants["lean"], frozen),
        "harness": {k: harness(v, comparison["B"]["expected"], D(active_b["c20"]["expected"]))
                    for k, v in variants.items()},
        "unknown": [r["id"] for r in rows if r["phase"] == "open"],
        "qualified_complete_build_cost": None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-fable", type=Path, metavar="BOM_JSON")
    parser.add_argument("--tax", type=D, default=TAX, help="Fraction on goods in dry scenarios")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    try:
        result = report(args.tax, args.verify_fable)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    if args.json:
        print(json.dumps(result, default=str, indent=2))
        return
    history = result["historical"]
    print(f"Checkpoint including optical hands, outboard and mount   {history['checkpoint']['total']}")
    print("Frozen Fable                           low   expected       high")
    for version in OPTIONS:
        print(f"{version:<32}" + "".join(f"{history[version][k]['total']:>11}" for k in LEVELS))
    print(f"Dry two-arm scenarios, USD, tax {args.tax:.1%} on goods")
    print(f"{'Case':<19}{'Tethered':>12}{'Cradle':>12}{'Over 5000':>12}{'First':>12}{'+kit/tools':>12}")
    for name, case in result["dry"].items():
        print(f"{name:<19}{case['tethered']['total']:>12}{case['cradle']['total']:>12}"
              f"{case['over_target']:>12}{case['first_build']['total']:>12}"
              f"{case['first_with_tools_and_spares']['total']:>12}")
    print("Complete household build cost unresolved. Use --json for sensitivities and open items.")


if __name__ == "__main__":
    main()
