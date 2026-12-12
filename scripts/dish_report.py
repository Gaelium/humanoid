"""F4. Keep the contact-model screen separate from the physical sweep."""
from collections import Counter
import numpy as np

from scripts.floor_report import E, data, plt, style
from scripts.drive_report import score
from robot.storage import Budget

GRIDS = {
    "dish": "Palm below edge",
    "rim": "Raised 50 mm",
    "lowtray": "Lowered tray",
    "stops": "Closer roll stops",
    "dishcontact": "Collision methods",
    "plates": "Distributed contact",
    "wet": "Low friction",
    "fixedslot": "One stop setting",
    "overwet": "Overload"
}


def samples():
    grids = {k:data(k+"v2") for k in GRIDS}
    for key,new_rows in grids.items():
        for before,after in zip(data(key),new_rows,strict=True):
            for field in ["initial","assets_sha256","outcome","events","event_s","cause"]:
                assert before[field]==after[field],(before["id"],field)
            for field,value in before["metrics"].items():
                if field!="reaction_p05_N":
                    assert value==after["metrics"][field],(before["id"],field)
    assert list(map(len,grids.values()))==[18,18,18,18,32,18,32,32,16]
    return grids


def selected(grids):
    load = sorted((r for r in grids["fixedslot"] if r["initial"]["task"]=="load" and
                   r["outcome"]=="pass"),key=lambda r:r["metrics"]["slip_mm"])
    median = load[(len(load)-1)//2]
    matched = [r for r in grids["dishcontact"] if r["initial"]["task"]=="load" and
               r["initial"]["shape"]=="cylinder" and r["initial"]["dt"]==.001
               and r["initial"]["mass"]==.60]
    assert len(matched)==2 and [r["outcome"] for r in matched]==["fail","pass"]
    return [*matched, median, grids["fixedslot"][median["case"]+16],grids["overwet"][7]]


def main():
    style()
    grids = samples()
    lines = ["# F4 · transfer between two upright slots", "",
             "Updated for the [contact-index correction](../paper/experiments.md).",
             "Links use v2 rows. All 202 motion outcomes and non-reaction metrics",
             "are checked against the originals. Do not pool those duplicates.",
             "Discard the original reaction column. Video overlays did not use it.", "",
             "Development grids. All plates start in the source slot with the hand open.",
             "Each direction uses a fresh reset. Door open and rack fixed. Unmodeled",
             "liquid, rim curvature, breakage and surface condition limit interpretation.",
             "The stricter column additionally requires 1.30× static grip reserve.",
             "Counts in the last column overlap. All attempts included.", "",
             "| Stage | Load | Unload | With reserve, both | Three most frequent events |",
             "|---|---:|---:|---:|---|"]
    for k,label in GRIDS.items():
        g = grids[k]
        freq = Counter(e for r in g for e in r["events"])
        issues = ", ".join(f"{n} {e}" for e,n in freq.most_common(3)) or "—"
        links = [score([r for r in g if r["initial"]["task"]==task]) for task in ("load","unload")]
        good = sum(r["outcome"]=="pass" and r["metrics"]["static_grip_ratio"]>=1.3 for r in g)
        lines.append(f"| [{label}](runs/{k}v2.0000.jsonl) | {' | '.join(links)} | {good}/{len(g)} | {issues} |")
    lines += ["", "## Contact model", "",
              "All rows here use the 850 mm tray. The geometric proxy and contact option",
              "are crossed with timestep, direction and mass. Statistics are across all",
              "eight rows per group. Very large drift includes dropped or missed pieces.", "",
              "| Disc | Contact | Pass | Median drift mm | Peak spin rad/s | Peak gap loss mm |",
              "|---|---|---:|---:|---:|---:|"]
    groups = []
    for shape in ("cylinder","mesh"):
        for method in (False,True):
            g = [r for r in grids["dishcontact"] if r["initial"]["multi"]==method and r["initial"]["shape"]==shape]
            groups.append(g)
            slip = np.median([r["metrics"]["slip_mm"] for r in g])
            spin,gap = (max(r["metrics"][key] for r in g) for key in ["omega","gap_loss_mm"])
            lines.append(f"| {shape} | {'Multiple' if method else 'Default'} | {score(g)} | {slip:.2f} | {spin:.2f} | {gap:.3f} |")
    lines += ["", "## One stop setting · μ = 0.15", "",
              "Worst values across steps of 0.5 or 1 ms and ±3 mm source offsets.",
              "Force reports the lowest 5th percentile of the weaker contact normal",
              "during crossing. Duty is actuator RMS divided by assumed continuous limit.",
              "", "| Direction | kg | Static ratio | Drift mm | Impact m/s | Force N | Wrist N m | Duty | Tip mm |",
              "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for task in ("load","unload"):
        for mass in (.22,.25,.60,.90):
            g = [r["metrics"] for r in grids["fixedslot"] if r["initial"]["task"]==task and r["initial"]["mass"]==mass]
            numbers = [fn(r[key] for r in g) for fn,key in [(min,"static_grip_ratio"),(max,"slip_mm"),
                       (max,"impact_mps"),(min,"reaction_p05_N"),(max,"wrist_Nm"),(max,"duty_ratio"),(min,"tip_mm")]]
            lines.append(f"| {task} | {mass:.2f} | "+" | ".join(f"{x:.3f}" for x in numbers)+" |")
    rows = grids["overwet"]
    lines += ["", "## Overload", "",
              "| Grip ratio | Pass | Range of drift mm |", "|---|---:|---:|"]
    for value in sorted({r["metrics"]["static_grip_ratio"] for r in rows}):
        g = [r for r in rows if r["metrics"]["static_grip_ratio"]==value]
        drift = [r["metrics"]["slip_mm"] for r in g]
        lines.append(f"| {value:.3f} | {score(g)} | {min(drift):.1f}–{max(drift):.1f} |")
    lines += ["", "## Selected sources", "",
              "The matched 600 g cylinder comparison at 1 ms, lower median drift among",
              "successful fixed-stop loads, its unload condition and the 900 g / 0.12",
              "overload at full squeeze. [Protocol](../paper/experiments.md) and",
              "[analysis](../scripts/dish_report.py).", ""]
    lines.extend(f"* `{r['replay']}`" for r in selected(grids))
    (E/"dish.md").write_text("\n".join(lines)+"\n")
    fig,(a,b) = plt.subplots(1,2,figsize=(11,4.2))
    fig.subplots_adjust(left=.075,right=.97,top=.80,bottom=.21,wspace=.3)
    fig.text(.05,.937,"Plate transfers     /     Contact sensitivity and modeled wet-grip limits",fontsize=14,weight="bold")
    for j,g in enumerate(groups):
        a.scatter(j+np.linspace(-.13,.13,len(g)),[r["metrics"]["slip_mm"] for r in g],
                  color=["#ac492d","#08766c"][j%2],s=25)
    a.set_yscale("log")
    a.set_ylabel("Peak drift including loss (mm)")
    a.set_xticks(range(4),["Default\ncylinder","Multiple\ncylinder","Default\nmesh","Multiple\nmesh"])
    a.set_title("A    Collision method, both directions",loc="left")
    a.axhline(10,color="#8795a2",ls="--")
    for k,mark,col,label in [("overwet","x","#ac492d","Overload set"),("fixedslot","o","#08766c","Fixed stops")]:
        g=grids[k]
        b.scatter([r["metrics"]["static_grip_ratio"] for r in g],[r["metrics"]["slip_mm"] for r in g],
                  marker=mark,color=col,s=28,label=label)
    b.set_yscale("log")
    b.axvline(1.3,color="#8795a2",ls=":")
    b.axhline(10,color="#8795a2",ls="--")
    b.set_xlabel("Nominal friction capacity / weight")
    b.set_ylabel("Peak drift including loss (mm)")
    b.set_title("B    Multi-contact cylinder",loc="left")
    b.legend(frameon=False,loc="upper right")
    fig.text(.075,.035,"Dashed line marks 10 mm drift limit. Dotted line marks 1.30× static reserve. Coincident points overlap.",fontsize=9)
    dest = E/"figures"/"dish.svg"
    fig.savefig(dest,metadata={"Date":None})
    dest.write_text("\n".join(line.rstrip() for line in dest.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        main()
