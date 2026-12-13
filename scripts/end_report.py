"""F39w. Cold-fit solids, source hashes and a budget measured from the model."""
import json
from hardware.cad.pad_check import check
from robot.ledger import ROOT
from robot.storage import Budget
from scripts.cloth_report import E


def budget():
    models=check()["concepts"]
    build=json.loads((ROOT/"hardware/cad/fit.json").read_text())["poses"][0]["parts"]
    parts=4*build["0_stem"]["mass_g"]+2*build["yoke"]["mass_g"]
    return {k:dict(petg_g=parts+4*d["target"]["polymer_g"],skin_g=4*d["target"]["silicone_g"])
            for k,d in models.items()}


def report():
    d=check()
    costs=budget()
    lines=["# F39w · two 64 mm ends on the original bracket","",
        "![Fit and contact sections](figures/end64.svg)","",
        "Both versions fit the modeled bracket and clear the",
        "passive assembly in four poses. Advance the wrap to the",
        "load comparison. The solid end remains a reference. Neither",
        "has a tested bond, calibrated force, retention or wash rating.","",
        "## Mass from the actual solids","",
        "Retain R8, 14 mm projection, 104 mm heel, the same two",
        "countersinks and the recessed seat. The [first envelope](nosearea.md)",
        "ignored holes and put the hardware at X = 141 mm. Here",
        "the two 2 g point masses lie at the pilot centers X = 130",
        "and Z = ±11 mm. Their Y positions bisect the assumed screw",
        "paths. The cover uses the same assumed 1.18 g/cm³ and the",
        "core the same 1.25 g/cm³ solid density. The filled fraction",
        "solves for exactly 65 g including fastener allowance.",
        "These quantities are design estimates.","",
        "| End | Core / skin (cm³) | Core / skin (g) | Solid fraction | Center X / Y (mm) | Ixx / Iyy / Izz (g mm²) |",
        "|---|---:|---:|---:|---:|---|"]
    for key,p in d["concepts"].items():
        w=p["target"]
        a=p["bodies"]["tip0"]
        j=" / ".join(f'{r[i]:,.0f}' for i,r in enumerate(a["g_mm2"]))
        lines.append(f'| {key.title()} | {w["core_cc"]:.3f} / {w["skin_cc"]:.3f} | '
             f'{w["polymer_g"]:.3f} / {w["silicone_g"]:.3f} | {100*w["fraction"]:.2f}% | '
             f'{a["mm"][0]:.3f} / {a["mm"][1]:.3f} | {j} |')
    k=d["concepts"]["wrap"]["bodies"]
    w=costs["wrap"]
    lines+=["","Moments are about the component center on wrist-parallel",
        "axes. The [full tensors](../hardware/cad/pad64.json) include",
        "products of inertia. The assembly uses the earlier Middle",
        "cassette for cold fitting. Its control law, engagement and",
        "remaining clearances need an Early-specific check.","",
        "| Moving unit at zero opening | Mass (g) | Center X / Y / Z (mm) |",
        "|---|---:|---|"]
    for key,label in (("slide0","Positive slide"),("slide1","Negative slide"),("fixed","Carrier with motor")):
        pos=" / ".join(f'{v:.3f}' for v in k[key]["mm"])
        lines.append(f'| {label} | {k[key]["g"]:.3f} | {pos} |')
    lines+=["","The slides include the rail block, asymmetric rack,",
        "bracket, wrap end and its attachment. The carrier uses",
        "only components with assigned mass. Eleven other CAD",
        "solids remain unweighed. Count the motor only once in",
        "the wrist. Omitted fasteners, seals, cover hardware,",
        "sensors and cables still need weighing.","",
        "## Fit and independent mesh checks","",
        "Check all 820 pairs of 41 solids in each pose. Reject",
        "intersections exceeding 0.001 mm³. Bounding boxes avoid",
        "unnecessary solid intersections. Use both end types in",
        "every pose. The solid 44 mm control reproduces the two",
        "original component volumes and their common volumes.","",
        "| Opening (mm) | Input lead (rad) | Float (mm) | Solid intersections checked | Wrap intersections checked | Conflicts |",
        "|---:|---:|---:|---:|---:|---:|"]
    for a,b in zip(*(v["poses"] for v in d["concepts"].values()),strict=True):
        lines.append(f'| {2*a["half_gap_mm"]:g} | {a["twist_rad"]:+.2f} | {a["float_mm"]:+.1f} | '
                     f'{a["intersection_calls"]} | {b["intersection_calls"]} | {len(a["overlap_mm3"]+b["overlap_mm3"])} |')
    lines+=["","Read back each STEP and compare shape validity, volume",
        "and center. Check the binary STL topology, orientation,",
        "volume and size. Reconstruct each tip from signed mesh",
        "tetrahedra with the two point masses, using a separate",
        "[implementation](../hardware/cad/pad_check.py). Require",
        "center differences below 0.01 mm and relative inertia",
        "tensor error below 0.001 by Frobenius norm. Both checks",
        "pass. The solids test just four poses. Driver access with",
        "the cover removed, actual wall thickness, creep and fit",
        "remain bench checks. No assembly was powered.","",
        "## Two-hand material estimate","",
        f'Four wrapped cores, four stems and two yokes need {w["petg_g"]:.1f} g',
        f'before waste. Add 20% for provisional print losses, {w["petg_g"]*1.2:.1f} g',
        f'or ${.024*w["petg_g"]:.2f} at the estimated $20/kg. The cover alone requires',
        f'{w["skin_g"]:.1f} g net. Keep the [2 kg shared allowance](../hardware/BOM.md)',
        "and check its remaining allocation. This revises the old",
        "0.25 kg share, without assuming a separate spool or enough",
        "resin in a particular package. No purchase or order.","",
        "[Assembly and setup](../hardware/cad/README.md) · [Kit instructions](../hardware/cad/end64.md) ·",
        "[Generator](../hardware/cad/pad64.py) · [Protocol](../paper/experiments.md).",
        "Regenerate the text with `python -m scripts.end_report`.",""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(2_000_000):
        (E/"end64.md").write_text(report())
