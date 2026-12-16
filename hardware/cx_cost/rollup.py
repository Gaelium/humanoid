"""Cross-check the frozen price bridge and conditional cxloom01 substitutions.

No new prices. This layer keeps purchased quantities and evidence classes
separate from packaged component feasibility and unresolved manufacturing.
"""
from collections import defaultdict
import csv
from decimal import Decimal as D
import json
import sys

from . import audit, frame_option, harness, reassess


def with_route(report, route, case):
    """Apply the same cuts as cxloom01 to each named function exactly once."""
    stock = reassess.unique(audit.read("review_sources.csv"), "key")
    lines = {r["id"]:r for r in report["items"] if r["case"] == case}
    frame = frame_option.paths(report["items"], stock, case)
    substitutions = []

    def add(ref, key, basis, cost):
        substitutions.append(dict(family=reassess.FAMILY[ref], ref=ref, id=key, basis=basis, usd=cost))

    def replace(key, units=None):
        r = lines[key]
        spend = r["usd"] if units is None else r["price"]*units
        if not (0 < spend <= r["usd"]):
            raise ValueError(key)
        add(r["ref"], "remove_"+key, r["basis"], -spend)

    for key in frame["scenarios"]["posts_links"]["displaced"]:
        replace(key)
    for key, ref in (("square_post", "n07"), ("backer", "c14"), ("square_arm", "c02")):
        add(ref, key, "listing", frame["additions"][key]["usd"])
    replace("buttons", 1)
    for key in ("top", "filament", "covers", "stepflex", "brakeflex", "handflex", "signals", "fixed"):
        replace(key)
    for key, r in route["reduced_stock"].items():
        add("c15" if key == "petg_pack" else "c21", key, "listing", r["usd"])
    inboard = route["paths"]["inboard"]
    for key, amount in inboard["replacement"].items():
        if key in ("handflex", "signals"):
            basis = lines[key]["basis"]
        else:
            basis = "estimate" if key == "fixed_balance_estimate" else "listing"
        add("c20", key, basis, amount)
    costs = {k: v[case] for k, v in report["family"].items()}
    evidence = dict(report["cases"][case]["basis"])
    for r in substitutions:
        costs[r["family"]] += r["usd"]
        evidence[r["basis"]] += r["usd"]
    costs["shipping"] += frame["incremental_freight"]
    goods = sum(costs.values()) - costs["shipping"]
    dry = audit.delivered(goods, costs["shipping"])
    if sum(evidence.values()) != goods or dry != inboard[case]["dry"]:
        raise ArithmeticError("Route no longer reconciles")
    return dict(families=costs, goods_evidence=evidence, dry=dry, changes_before_freight=substitutions,
                added_freight=frame["incremental_freight"],
                with_owner_finishing=inboard[case]["with_owner_hand_finishing"])


def summary():
    old, route = reassess.report(), harness.report()
    scenarios = {k:with_route(old, route, k) for k in ("economical", "expected")}
    columns = {case: {k:v[case] for k, v in old["family"].items()}
               for case in (*old["prior"], *old["cases"])}
    columns.update({"inboard_"+k: r["families"] for k, r in scenarios.items()})
    families = [dict(scope=k, **{case:v[k] for case, v in columns.items()})
                for k in old["family"]]
    delivered = dict(**old["prior"], **{k:r["dry"]["total"] for k, r in old["cases"].items()},
                     **{"inboard_"+k: r["dry"]["total"] for k, r in scenarios.items()})
    rest = {k: delivered[k]-sum(v.values()) for k,v in columns.items()}
    families.extend((dict(scope="tax and rounding", **rest), dict(scope="delivered", **delivered)))
    by_class = defaultdict(D)
    for r in audit.read("reference.csv"):
        if r["id"] != "n29":
            by_class[r["basis"]] += D(r["expected"])*D(r["B"])
    if audit.delivered(sum(by_class.values()), columns["fable"]["shipping"])["total"] != delivered["fable"]:
        raise ArithmeticError("Frozen B class total changed")
    return dict(families=families, source_B_classes_excluding_freight=dict(by_class),
                normalized_B=old["normalized_fable_dry"], inboard=scenarios,
                separate={k:r["separate_delivered"] for k,r in old["cases"].items()},
                carried_open_items=old["excluded"], owner_supplied=old["supplied"],
                qualified_installed_total=None)


if __name__ == "__main__":
    result = summary()
    if sys.argv[1:] == ["--csv"]:
        data = result["families"]
        w = csv.DictWriter(sys.stdout, fieldnames=list(data[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(data)
    else:
        print(json.dumps(result, default=str, indent=2))
