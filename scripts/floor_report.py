"""F1 v1. Generate the public comparison from every registered sweep row."""
import csv
import json
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from robot.ledger import ROOT, records
from robot.storage import Budget

E = ROOT / "evidence"
PALETTE = {"one": "#a34b27", "two": "#4267ad", "drive": "#007c72"}
LABEL = {"one": "One hand", "two": "Two hands", "drive": "Two + base"}


def data(batch):
    return [r for r in records(E, batch) if r["outcome"] in ("pass", "fail", "aborted")]


def style():
    plt.rcParams.update({"svg.hashsalt": "household-v1", "svg.fonttype": "none",
                         "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#8795a2", "axes.labelcolor": "#233744",
                         "text.color": "#233744", "axes.titleweight": "bold",
                         "xtick.color": "#233744", "ytick.color": "#233744"})


def main():
    style()
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.6))
    fig.subplots_adjust(left=.08, right=.965, bottom=.12, top=.825, hspace=.55, wspace=.20)
    fig.suptitle("Vacuum stroke     /     Which constraint binds first?", x=.05, ha="left",
                 y=.986, fontsize=18, weight="bold")
    fig.text(.05, .92, "MuJoCo  •  prepared stick, 4 mm transition  •  linked jaws except where marked  •  6.7 s per run", fontsize=11)
    grouped = {}
    for batch in ["vacuum", "linked"]:
        for r in data(batch):
            key = (batch, r["design"], r["initial"]["strategy"])
            grouped.setdefault(key, []).append(r)
    forces = [2, 5, 10, 15, 20, 30, 40]
    for rows in grouped.values():
        rows.sort(key=lambda r: r["initial"]["resistance"])
        assert [r["initial"]["resistance"] for r in rows] == forces
    a, b, c, d = axs.flat
    for ax, heading, unit, limit in [
        (a, "A    Grip alignment  ·  Twin, two + base", "Peak drift (mm)", 10),
        (b, "B    Reaction at the wrist  ·  Twin", "Peak moment (N m)", None),
        (c, "C    Repeated stroke demand  ·  Twin", "RMS / assumed rating", 1),
        (d, "D    Stability during contact  ·  Twin", "Min. support margin (mm)", 30)]:
        ax.set_title(heading, loc="left", pad=12)
        ax.set_ylabel(unit)
        ax.set_xlabel("Requested rug drag (N)")
        ax.set_xticks(forces)
        ax.grid(axis="y", alpha=.24)
        if limit is not None:
            ax.axhline(limit, ls="--", lw=1.2, color="#7b8187", zorder=1)
    for k, color, label, field in [
            ("vacuum", "#a34b27", "Independent", "slip_mm"),
            ("linked", "#007c72", "Linked", "slip_mm"),
            ("vacuum", "#818ca1", "At pads, independent", "pad_slip_mm")]:
        a.plot(forces, [r["metrics"][field] for r in grouped[(k,"twin","drive")]],
               marker="o", label=label, color=color, ms=4, lw=2)
    a.legend(frameon=False, fontsize=8.5)
    for ax, field in ((b, "wrist_Nm"), (c, "duty_ratio"), (d, "tip_mm")):
        for key, color in PALETTE.items():
            rows = grouped[("linked","twin",key)]
            ax.plot(forces, [r["metrics"][field] for r in rows], marker="o",
                    ms=4, color=color, label=LABEL[key], lw=2)
    b.legend(loc="lower right", frameon=True, fontsize=8.5)
    fig.text(.05, .025, "Dashed lines indicate test limits. The table includes the Aha reconstruction and every strategy. Input forces are assumptions.", fontsize=9)
    fig.savefig(E/"figures"/"vacuum.svg", metadata={"Date":None})
    svg = E/"figures"/"vacuum.svg"
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)
    lines = ["# F1 · vacuum comparison", "",
        "Each cell is one deterministic prepared-start development case. A number gives maximum head error in mm. **Bold** means every criterion passed.",
        "", "| Jaws | Design | Strategy | " + " | ".join(f"{x} N" for x in forces) + " |",
        "|---|---|---|"+"---|"*len(forces)]
    columns = ["id","design","strategy","resistance","outcome","events",
               "slip_mm","pad_slip_mm","wrist_Nm","wheel_slip_mm","tip_mm","duty_ratio",
               "path_mm","end_mm","contact","turn_deg","reverse_mm","drag_N","reach_min_mm"]
    with (E/"floor.csv").open("w") as f:
        writer = csv.DictWriter(f, columns, lineterminator="\n")
        writer.writeheader()
        for (batch, design, strategy), rows in grouped.items():
            line = ["linked" if batch=="linked" else "independent", design, LABEL[strategy]]
            for r in rows:
                m = r["metrics"]
                label = f"{m['path_mm']:.1f}"
                line.append(f"**{label}**" if r["outcome"]=="pass" else label)
                combined = dict(r, **m, strategy=strategy, resistance=r["initial"]["resistance"])
                combined["events"] = " ".join(r["events"])
                writer.writerow({key:combined[key] for key in columns})
            lines.append("| "+" | ".join(line)+" |")
    lines.extend(["","## Checks and failures","",
                  "| Batch | Pass / scored | Flags, possibly multiple per failure |","|---|---|---|"])
    for name in ("zero","vacuum","linked","sensitivity"):
        rows = data(name)
        flags = Counter(e for r in rows for e in r["events"])
        lines.append(f"| [`{name}`](runs/{name}.0000.jsonl) | {sum(r['outcome']=='pass' for r in rows)} / {len(rows)} | " +
                     ", ".join(f"{event} {n}" for event, n in flags.most_common()) + " |")
    lines += ["","The separate featured recordings repeat existing conditions and are excluded from these counts.",
              "[All F1 cells](floor.csv) · [figure](figures/vacuum.svg) · [generator](../scripts/floor_report.py)",""]
    (E/"floor.md").write_text("\n".join(lines))


if __name__ == "__main__":
    with Budget().reserve(10_000_000):
        main()
