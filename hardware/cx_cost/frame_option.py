"""Screen commodity tube and in-house fabrication without changing the budget cases.

Run python -m hardware.cx_cost.frame_option. This is a cost sensitivity and a
section-property check. No supplier, joint, clearance or fatigue approval.
"""
from decimal import Decimal as D
import json

from . import audit, reassess, screen


def section(width, wall, hole=0.0):
    """Sharp square tube with one centered opening through the front wall.

    At the cut plane, remove a rectangular section with the hole diameter.
    Shift the area centroid to the remaining metal. Dimensions in millimetres.
    Roll radii, local stresses and any stiffness from the backer are omitted.
    """
    if not (0 < 2 * wall < width and 0 <= hole < width - 2 * wall):
        raise ValueError("Invalid tube")
    gross = width**2 - (width - 2 * wall)**2
    gross_i = (width**4 - (width - 2 * wall)**4) / 12
    removed = wall * hole
    offset = (width - wall) / 2
    shift = removed * offset / (gross - removed)
    ix = gross_i - removed * (offset**2 + wall**2 / 12) - (gross - removed) * shift**2
    iy = gross_i - wall * hole**3 / 12
    return dict(gross_cm4=gross_i / 1e4, net_x_cm4=ix / 1e4, net_y_cm4=iy / 1e4,
                gross_kg_m=0.0027 * gross)


def mechanics():
    slotted = screen.structure()["40-4040C"]
    post = section(44.45, 3.175, 4.5)
    # Assume the single-hole net section over the entire moment arm for
    # a simple bending screen. Gross mass includes a continuous backing bar.
    beam = screen.post(post["net_x_cm4"], post["net_y_cm4"],
                       post["gross_kg_m"] + 12.7**2 * .0027, 1.32)
    original, link = section(30, 2), section(31.75, 1.5875)
    return dict(
        post=post, assembled_post=beam, slotted_post=slotted,
        pair_mass_change_kg=2 * (beam["post_plus_rail_kg"] - slotted["post_plus_rail_kg"]),
        extra_post_half_width_mm=(44.45 - 40) / 2,
        post_depth_with_rail_mm=44.45 + 15,
        original_link=original, new_link=link,
        link_stiffness_ratio=link["gross_cm4"] / original["gross_cm4"],
        link_mass_change_kg=.365 * (link["gross_kg_m"] - original["gross_kg_m"]),
        extra_link_half_width_mm=(31.75 - 30) / 2,
        spare_mm_per_five_foot_stick_after_3mm_kerfs={
            "post_and_backer_each": 1524 - 1320 - 3,
            "four_links": 1524 - 4 * (365 + 3)},
    )


def paths(ordered, sources, case, shipping=D("32")):
    """Each step replaces the named lines once, retaining all other functions."""
    lines = {r["id"]: r for r in ordered if r["case"] == case}
    costs = reassess.totals(lines.values())
    baseline = costs["dry"]
    goods, freight = costs["pretax"]["installed"], costs["pretax"]["freight"]
    if not shipping.is_finite() or shipping < 0:
        raise ValueError("Invalid parcel cost")
    additions = {}
    for key, feet in (("square_post", 10), ("backer", 10), ("square_arm", 5)):
        record = sources[key]
        if (record["pack"] != "1" or not record["source"].startswith("https://")
                or not record["checked_utc"] or D(record["usd"]) <= 0):
            raise ValueError(f"Missing source for {key}")
        additions[key] = dict(ft=feet, usd=feet * D(record["usd"]), source=record["source"])
    previous = []
    result = {}
    for name, old, new in (
        ("posts", ("mast", "post_nut"), ("square_post", "backer")),
        ("posts_links", ("links",), ("square_arm",)),
        ("posts_links_owner_finishing", ("finish_hand",), ()),
    ):
        if set(previous).intersection(old):
            raise ValueError("Duplicate credit")
        previous.extend(old)
        goods += sum(additions[s]["usd"] for s in new) - sum(lines[k]["usd"] for k in old)
        billed = audit.delivered(goods, freight + shipping)
        result[name] = dict(
            displaced=list(previous), dry=billed,
            saved=baseline["total"] - billed["total"],
            headroom=audit.TARGET - billed["total"],
            parcel_and_any_other_after_tax_cost_ceiling=(
                audit.TARGET - audit.delivered(goods, freight)["total"]),
        )
    return dict(reference=baseline, additions=additions, incremental_freight=shipping,
                scenarios=result, validated_equivalent=False)


def report():
    ordered = reassess.report()["items"]
    sources = reassess.unique(audit.read("review_sources.csv"), "key")
    return dict(mechanics=mechanics(), **{
        case: paths(ordered, sources, case) for case in ("economical", "expected")
    })


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, default=str))
