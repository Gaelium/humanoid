"""F41a. Compute the fit sheet figures from the read-back record."""
from hardware.cad.early_audit import check,motion,geometry
from robot.storage import Budget
from scripts.cloth_report import E


def report():
    d=check()
    body=d["bounds"]["body"]
    tracks=d["bounds"]["tracks"]
    poses=d["poses"]
    metal=d["negative"]["stop_pin_overlap_mm3"]
    new=d["bodies"]["fixed"]["g"]
    target=motion()
    height=geometry.PITCH*geometry.STOP
    lines=["# F41a · the shorter stop fits, overload remains","",
        "![Pocket section and axial fit](figures/early_fit.svg)","",
        f'The [earlier take-up](cell.md) needs the smaller window.',
        f'At the old 0.300 rad limit the secondary would require',
        f'{-tracks[1]["coil_old"]:.4f} mm **more** compression than room to solid,',
        f'even at nominal dimensions. At {geometry.STOP:.3f} rad the same',
        f'coil retains {tracks[1]["coil_at_stop"]:.4f} mm, yet the modeled reaction is',
        f'**{geometry.load(height):.2f} N per jaw**. The change protects travel only',
        "in the nominal model. Keep the assembly unpowered and",
        "empty. [Overload protection](padsense.md) is open.","",
        "## Interference checks","",
        f'All {len(poses)} placements of the [64 mm wrap](end64.md) and',
        f'revised coupling pass. Each has 41 solids and 820 pairs.',
        f'Across {sum(p["pairs"] for p in poses):,} pairs the bounding boxes required',
        f'{sum(p["intersection_calls"] for p in poses):,} volume intersections. None exceeded {d["threshold_mm3"]:.3f} mm³.',
        "Check both rotations and the two ends of the sleeve travel.",
        "These discrete tests do not certify the whole sweep.","",
        "| Jaw half-gap (mm) | Twist (rad) | Lateral float (mm) | Follower | Intersections evaluated |",
        "|---:|---:|---:|---|---:|"]
    for p in poses:
        side={0:"Center",1:"Floor",-1:"Lid"}[p["axial"]]
        lines.append(f'| {p["half_gap_mm"]:.1f} | {p["twist_rad"]:+.4f} | {p["float_mm"]:+.1f} | {side} | {p["intersection_calls"]} |')
    lines+=["",f'The negative control drives each stop pin {d["negative"]["overtravel_rad"]:.3f} rad too',
        f'far in both directions. Predicted window overrun is',
        f'{body["rotation_overrun"]:.5f} mm. All {len(metal)} intersections trigger, the smallest',
        f'{min(metal):.6f} mm³. Never try either rejected configuration on hardware.',"",
        "## Nominal clearances in mm","",
        "Track B and D use the [long followers](follower.md).",
        "At each pin radius use the distance to the inboard lip",
        "corner along the orbit and the slot floor at the maximum",
        "angle. Evaluate the inactive side too. The dimensions",
        "below assume smooth parts, perfect alignment and no wear.",
        "Side and axial play are full gaps. Pin engagement depths",
        "refer to the most distant axial position.","",
        "| Quantity | Primary B | Secondary D |","|---|---:|---:|"]
    for k,label in [("outer","Shell wall"),("bore","Bore land"),("stop_wall","Track to stop"),
                    ("inner_pin","Pin inside lip"),("outer_pin","Pin outside lip"),
                    ("floor_pin","Pin to slot edge"),("axial_engagement","Pin through follower"),
                    ("axis_play","Follower axial play"),("side_play","Follower side play"),
                    ("lip","Minimum lip overlap"),("coil_at_stop","Coil room at stop"),
                    ("coil_late","Coil room if 0.275 rad were reached"),
                    ("coil_old","Coil room with old limit, rejected")]:
        lines.append(f'| {label} | {tracks[0][k]:.4f} | {tracks[1][k]:.4f} |')
    lines+=["",f'The rear web is {body["web"]:.2f} mm thick. Pin ends are',
        f'{body["pin_floor"]:.2f} mm clear of the pocket floor. Lid to drum',
        f'clearance is {body["lid_gap"]:.2f} mm. Calculated carrier mass changes',
        f'from {d["prior_fixed_g"]:.3f} to {new:.3f} g ({new-d["prior_fixed_g"]:+.3f} g) under the',
        "existing density and drive allowances. Both slides and",
        "both ends retain the F39w masses and moments. Keep",
        "earlier dynamic runs associated with their original mass.","",
        "## Pin force computed from the solid layout","",
        "At the ideal commanded travel, move both faces by the",
        "projected pin displacement, subtract take-up and the",
        "0.0225 mm free gap and compress only the engaged side.",
        "Sum spring torques with the cosine factor and divide by",
        "twice the pinion pitch radius. The independent signed",
        "load law agrees at each command within 10⁻⁹ N.","",
        "| Command (N/jaw) | Travel (mm) | Predicted (N/jaw) |","|---:|---:|---:|"]
    lines.extend(f"| {t:.2f} | {x:.6f} | {v:.5f} |" for t,x,v in target)
    lines+=["","Even the last nominal command overshoots 36 N. Keep",
        "the [stored rotation tests](shaft_energy.md) and [delay limits](padsense.md).",
        "The [GPU pickups](earlycloth.md) use an idealized spring",
        "and the earlier tips. They cannot validate this mechanism.","",
        "[Fit instructions](../hardware/cad/early.md) ·",
        "[measurements and hashes](../hardware/cad/early.json) ·",
        "[generator](../hardware/cad/early_model.py). Recreate this",
        "page with `python -m scripts.early_fit_report`.",""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(2_000_000):
        (E/"early_fit.md").write_text(report())
