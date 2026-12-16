"""Build the cxcloth01 figure locally from its two sanitized reports."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .audit import HERE, summary
from .material import samples


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path(".local/cxcloth/figure01.png"))
    args = ap.parse_args()
    with (HERE/"results/cxcloth01.json").open() as f:
        portable = json.load(f)["portable"]
    with (HERE/"results/cxcloth01_local.json").open() as f:
        local = json.load(f)["optional_states"]
    measured = {f.code: f.measured for f in samples()}
    reference = summary()["B_cusick_drape"]["models"]["ortho_5mm"]["rows"]
    labels = list(measured)
    x = np.arange(len(labels))
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.3), layout="constrained")
    blue, orange, teal, ink = "#215080", "#ae4523", "#008078", "#1c3341"
    for ax in axes:
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(colors=ink)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#d8dfe3", linewidth=.6)

    def title(ax, text, unit):
        ax.set_title(text, loc="left", fontsize=12.5, color=ink, weight="bold", pad=13)
        ax.set_ylabel(unit, color=ink)

    first, second, third = axes
    title(first, "A   Interior cylinder test", "Rigidity error (%)")
    first.axhspan(-1., 1., color=teal, alpha=.11)
    for mapping, mark, color in (("fx", "o", orange), ("cx", "x", teal)):
        rows = [w for w in portable["cylinders"] if w["pitch_mm"] == 5 and w["mapping"] == mapping]
        for j, direction in enumerate(("warp", "weft")):
            e = [100*w["rel_error"][j] for w in rows]
            first.plot(x+.24*(j-.5), e, mark, markerfacecolor=color if j else "none",
                       color=color, label=f"{'Fable' if mapping == 'fx' else 'Codex'} {direction}")
    first.set_xticks(x, labels)
    first.set_ylim(-42, 4.)
    first.legend(loc="lower left", fontsize=9, frameon=False)
    first.set_xlabel("FAST fabric, 5 mm pitch")

    title(second, "B   Fable drape vs experiment", "Predicted minus measured Kd")
    second.axhspan(-.05, .05, color=teal, alpha=.11, label="±0.05 gate")
    second.axhline(0, linewidth=.7, color=teal)
    second.plot(x, [r["predicted"]-measured[r["fabric"]] for r in reference],
                "o", color=blue, label="5 mm pitch")
    for k, r in enumerate(w for w in local["drape"] if w["pitch_mm"] == 2.5):
        j = labels.index(r["fabric"])
        second.plot(j, r["kd"]-measured[r["fabric"]], "D", mfc="none",
                    color=orange, label="2.5 mm pitch" if not k else None)
    second.set_xticks(x, labels)
    second.set_ylim(-.06, .29)
    second.legend(loc="upper center", ncols=3, frameon=False, fontsize=8,
                  handletextpad=.1, columnspacing=.6)
    second.set_xlabel("Petrak et al. (2021) fabric")

    title(third, "C   Fable pinch sensitivity", "3D displacement RMS (mm)")
    h = local["hang"]["G2p_hang_pinched_100mm"]
    for key, name, color, style in (
            ("pitch_5_vs_2p5", "5 vs 2.5 mm mesh at 2 ms", blue, "o-"),
            ("dt_2_vs_1_at_2p5", "2 vs 1 ms step at 2.5 mm", orange, "s--")):
        third.plot(np.arange(4), h[key]["rms_by_quarter_mm"], style, color=color, label=name)
    third.axhspan(0, 1, color=teal, alpha=.11)
    third.set_xticks(range(4), ["0–90", "100–190", "200–290", "300–400"])
    third.set_ylim(0, 29)
    third.set_xlabel("Distance from top edge (mm)")
    third.legend(loc="upper left", fontsize=9, frameon=False)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    fig.savefig(args.out, dpi=165)


if __name__ == "__main__":
    main()
