"""Price a shared stock order and check the routing behind the outboard columns.

All comparisons retain separate electrical circuits and the same arm drives.
Run python -m hardware.cx_cost.harness. The plate tape replay is independent.
"""
from decimal import Decimal as D
import json
from math import ceil

import numpy as np

from . import audit, frame_option, harness_fit as fit, reassess


# Four working conductors per 5G lead. The green/yellow core stays reserved.
# All lengths cover both arms. The four stationary motors are deck mounted.
FIXED_FT = {
    "motor_phases": 4 * 2,
    "lift_and_wheel_coils_and_status": 4 * 2,
    "paired_end_switches": 2 * (5 + 2),
    "base_and_mast_stops": 2 + 5,
    "skirt_switch_pairs": 3 * 2,
}


def packs(need, record):
    """Unavoidable whole-pack spend."""
    size, price = int(record["pack"]), D(record["usd"])
    if (size < 1 or need <= 0 or not price.is_finite() or price <= 0 or
            not record["source"].startswith("https://") or not record["checked_utc"]):
        raise ValueError("Unpriced pack")
    count = ceil(need / size)
    return dict(required=need, bought=count*size, usd=count*price)


def route(*, outer_fixed=False, driver_tray=False, bend_mm=100):
    """Planning centerline, not a supplier route or a minimum bend proof."""
    if bend_mm < 0:
        raise ValueError("Negative slack")
    fixed, moving = (235, 35) if outer_fixed else (35, 235)
    chain = fit.LINKS * fit.PITCH
    deck = fit.FIXED - 223 + max(0, fixed - 180)
    tray = abs(fit.X + 130) + abs(fixed - 35)
    # Crossover support center to shoulder via the inboard y=188 strut.
    crossover = abs(fit.X - 40) + abs(moving - 188) + (235-188) + fit.MOUNT
    common = chain + crossover + 2*100  # two tails
    shoulder = (tray if driver_tray else deck) + common
    elbow = shoulder + 365 + bend_mm
    distal = deck + common + 2*365 + 155 + 3*bend_mm
    arm_signals = 4*(4 if driver_tray else 2)
    return dict(fixed_end_y_mm=fixed, chain_mm=chain, crossover_mm=crossover,
                shoulder_mm=shoulder, elbow_mm=elbow, distal_mm=distal,
                flex_075_ft=ceil(2*(shoulder + elbow + distal)/304.8),
                flex_25_ft=max(20, ceil(2*distal/304.8)),
                flex_data_ft=max(20, ceil(2*distal/304.8)),
                # One shielded four-pair per driver for PUL, DIR, ENA and ALM.
                # Four fixed encoders on separate leads, assumed local.
                fixed_stp_ft=arm_signals + 4*2 + 4*2,
                fixed_power_ft=arm_signals + 4*2)


def structure():
    """Full stroke versus the fixed chassis envelopes. Inflated volumes in mm."""
    fixed = dict(
        deck=[-261, -180, 83, 231, 180, 223], tie=[-85, -263, 195, -45, 263, 215],
        mast=[-97.45, 209, 75, -38, 261, 1395],
        weight_guard=[-150, 212, 45, -104, 258, 1365],
        caster=[-262, -52, 0, -158, 52, 104],
        tire=[75, 130, 0, 245, 300, 170],
    )
    z = np.array([170., 1300.])
    env = fit.envelopes(z, False)
    distances = {}
    for feature in ("foot", "arm", "channel", "tray"):
        interval = fit.hull(env[feature])[0]
        values = {name: round(float(fit.margins(interval, np.array(box))), 3)
                  for name, box in fixed.items()}
        distances[feature] = values
    # One dimensioned carrier. Check a one-row layout with four dividers
    # and leave at least 1 mm beyond each cable diameter.
    lutze = .339 * 25.4 * 1.1
    quabbin = .290 * 25.4
    od = [7., 7., 7., lutze, quabbin]
    width = sum(d + max(1., .10*d) for d in od)
    return dict(chain_pitch_mm=fit.PITCH, required_chain_mm=fit.STROKE/2 + 375,
                paid_chain_mm=1006, installed_chain_mm=fit.PITCH*fit.LINKS,
                reserved=env["channel"][0].tolist(), loop_height_mm=env["loop"][:, 5].tolist(),
                external_box_gaps_mm=distances, one_row_with_clearance_mm=width,
                room_per_divider_mm=(50-width)/4,
                lutze_min_centerline_radius_mm=fit.RADIUS - (17.5-lutze)/2,
                lutze_10OD_mm=10*lutze,
                lutze_12OD_mm=12*lutze,
                signal_min_centerline_radius_mm=fit.RADIUS - (17.5-quabbin)/2)


def loads(lengths):
    # Illustrative lift budget. All wire downstream of the carrier moves.
    # Stress the entire moving loop as though supported from the carriage.
    step = .092
    feeder = .102 * .45359237 / .3048
    signal = .043 * .45359237 / .3048
    kg_m = 3*step + feeder + signal
    chain_wiring = kg_m * lengths["chain_mm"]/1000
    moving = lengths["crossover_mm"] + 100
    arm_leads = (step*(moving + moving + 465)
                 + (step + feeder + signal)*(moving + 885 + 300))/1000
    # Gross carrier pack mass from TME as a high-side proxy. No bracket
    # mass or cable reaction force inferred from the installed dimensions.
    added = .4194 + chain_wiring + arm_leads
    legacy = 2.18 + 1.93 + .70 + 1.05 + .6 - 1.8
    wire = lengths["distal_mm"]/1000
    cold = .0175 * (2*wire)/2.5
    return dict(flex_kg_m=kg_m, carrier_cables_kg=chain_wiring, arm_cables_kg=arm_leads,
                additional_carrier_and_cable_kg=added,
                loaded_lift_duty_remaining_N=74-(legacy+added)*9.81,
                rated_drop_V=6.3*cold, stall_sum_drop_V=18.9*cold,
                four_drivers_raised_kg=.230 * 4,
                extra_moment_kg_m=.230 * 4 * (fit.FIXED - 153)/1000)


def variant(entries, prices, parts, *, outer_fixed=False, tray=False, bend_mm=100):
    lengths = route(outer_fixed=outer_fixed, driver_tray=tray, bend_mm=bend_mm)
    total = lengths["flex_075_ft"] + sum(FIXED_FT.values())
    extra = 2 * max(0, ceil((total - 100)/2))
    if extra > 4:
        raise ValueError("Outside verified supplemental cable tier")
    order = {
        "tkd": packs(total - extra, parts["tkd"]),
        "shield": packs(lengths["fixed_stp_ft"], parts["shield"]),
        "supply": packs(lengths["fixed_power_ft"], parts["supply"]),
    }
    if extra:
        # Shift whole two-foot fixed runs, never splice a moving or stop lead.
        order["short"] = packs(extra, parts["short"])
    replacement = {k: v["usd"] for k, v in order.items()}
    replacement.update(
        handflex=entries["handflex"]["price"]*lengths["flex_25_ft"],
        signals=entries["signals"]["price"]*lengths["flex_data_ft"],
        # Glands, covers, strain relief, jumpers and nonmotor distribution.
        fixed_balance_estimate=D(15),
    )
    removed = sum(entries[k]["usd"] for k in
                  ("stepflex", "brakeflex", "fixed", "handflex", "signals"))
    delta = sum(replacement.values()) - removed
    result = dict(lengths=lengths, order=order, replacement=replacement,
                  removed=removed, delta=delta)
    for case, value in prices.items():
        goods = value["after_fixed_panels_and_filament"] + delta
        dry = audit.delivered(goods, value["freight"])
        result[case] = dict(dry=dry, balance=audit.TARGET-dry["total"],
                            with_owner_hand_finishing=audit.delivered(
                                goods - entries["finish_hand"]["usd"], value["freight"])["total"])
    return result


def report():
    rows = reassess.report()
    sources = reassess.unique(audit.read("review_sources.csv"), "key")
    parts = reassess.unique(audit.read("harness_parts.csv"), "key")
    stock = {k: packs(qty, parts[k]) for k, qty in
             (("fixed_head", 2), ("extra_nc", 2), ("legend", 2), ("petg_pack", 5))}
    prices, shared = {}, {}
    for case in ("economical", "expected"):
        entries = {r["id"]: r for r in rows["items"] if r["case"] == case}
        for key in ("stepflex", "brakeflex", "fixed", "handflex", "signals", "finish_hand", "chain"):
            if entries[key]["usd"] != shared.setdefault(key, entries[key]["usd"]):
                raise ArithmeticError("Different common assumptions")
        pre = rows["cases"][case]["pretax"]
        path = frame_option.paths(rows["items"], sources, case)
        frame = path["scenarios"]["posts_links"]
        prior = sum(entries[k]["usd"] for k in frame["displaced"])
        added = sum(r["usd"] for r in path["additions"].values())
        frame_goods = pre["installed"] - prior + added
        freight = pre["freight"] + path["incremental_freight"]
        if audit.delivered(frame_goods, freight) != frame["dry"]:
            raise ArithmeticError("Changed frame assumptions")
        # Retain one housed station for the handheld pendant.
        replaced = (entries["top"]["usd"] + entries["buttons"]["price"] +
                    entries["filament"]["usd"] + entries["covers"]["usd"])
        balance = frame_goods - replaced + sum(v["usd"] for v in stock.values())
        old = entries["stepflex"]["usd"] + entries["brakeflex"]["usd"]
        cut = packs(46, parts["cut"])["usd"]
        prices[case] = dict(with_paid_finishing=frame["dry"]["total"], freight=freight,
                            after_fixed_panels_and_filament=balance,
                            cut_only_on_old_route=audit.delivered(balance + cut - old, freight)["total"])
    paths = {name: variant(entries, prices, parts, outer_fixed=outer, tray=tray)
             for name, outer, tray in (("inboard", False, False), ("outboard", True, False),
                                       ("fixed_driver_tray", False, True))}
    return dict(batch="cxloom01", prices=prices, reduced_stock=stock, stationary_ft=FIXED_FT,
                paths=paths, envelope=structure(),
                stressed=loads(paths["inboard"]["lengths"]),
                carrier_price_proxy=packs(2, parts["carrier"])["usd"] - 2*entries["chain"]["price"],
                complete_robot_usd=None)


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, default=str))
