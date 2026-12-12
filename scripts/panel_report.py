"""F11. Through both creases, with retained failures and missing physics distinguished."""
from collections import Counter

import numpy as np
from scripts.floor_report import E,data,plt,style
from scripts.drive_report import score
from robot.storage import Budget

GROUPS = [("crossfold","First assembly",4),("densefold","Dense equations",4),
          ("paneltime","Slower stow",4),("rimstop","Pin and edge fence",6),
          ("holdline","Bimanual",8),("panelface","Hinge and friction",12),
          ("gridlock","Internal contact and bending",8)]


def report():
    lines=["# F11 · crossing the crease","",
           "Each integration begins with open hands and an unfolded towel.",
           "Every trial includes the first crease and the panel attempt unless",
           "the solver fails. Score all failures. Diagnostics can overlap.",
           "The second column includes speed, grip, motion, cloth and retreat",
           "gates. The third checks only the initial fold geometry and release.",
           "For the two error columns use all completed integrations.","",
           "| Test | Full pass | First shape and release | Solver | Median cross error mm, best–worst | Worst prior crease mm | Common flags |",
           "|---|---:|---:|---:|---:|---:|---|"]
    for name,label,count in GROUPS:
        g=data(name)
        assert len(g)==count,(name,len(g))
        valid=[r for r in g if "cross_mm" in r["metrics"]]
        flags=Counter(k for r in g for k in r["events"])
        assert len(valid)+flags["solver"]==count
        good=sum(not any(k.startswith('first') or k in ('acquire','lift','grip') for k in r["events"]) for r in valid)
        errors=[r["metrics"]["cross_mm"] for r in valid]
        cross=f"{min(errors):.1f}–{max(errors):.1f}" if errors else "—"
        retained=f"{max(r['metrics']['retained_mm'] for r in valid):.1f}" if errors else "—"
        common=", ".join(f"{k} ×{n}" for k,n in flags.most_common(3))
        lines.append(f"| [{label}](runs/{name}.0000.jsonl) | {score(g)} | {good}/{len(valid)} | {flags['solver']} | {cross} | {retained} | {common} |")
    lines+=["","## Registration against the lower layer","",
            "Mirror paired material coordinates across the middle mesh row.",
            "Cross is final median horizontal mismatch. Prior repeats the first",
            "crease metric on that final shape. Shift measures the movement of",
            "the receiving half since the first release. A centered pile can",
            "still fail the shape gates. Press is summed normal contact on the",
            "supporting fingertips, checked at 200 Hz. See [protocol](../paper/experiments.md).","",
            "| Series and case | Mesh | Max angle rad | Peak press N | Longest pin offset mm | Cross / p90 mm | Prior / p90 mm | Shift mm | Board | Result |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    for name,label,_ in GROUPS[1:]:
        for r in data(name):
            c,m=r["initial"],r["metrics"]
            if "cross_mm" not in m:
                lines.append(f"| {name} {r['case']} | — | — | — | — | — | — | — | — | Solver |")
                continue
            nx,ny=c["mesh"]
            press=f"{m['pressure_N']:.1f}" if c.get('press') else "—"
            lines.append(f"| {name} {r['case']} | {nx} × {ny} | {m['panel_rad']:.3f} | {press} | {m['drift_mm']:.1f} | "
                         f"{m['cross_mm']:.1f} / {m['cross90_mm']:.1f} | {m['retained_mm']:.1f} / {m['retained90_mm']:.1f} | "
                         f"{m['shift_mm']:.1f} | {m['board']:.0%} | {r['outcome']} |")
    lines+=["","## Diagnostic comparison","",
            "Four original integrations failed near first contact. With a dense",
            "Jacobian all four finished but the stow exceeded the speed bound.",
            "Retiming removed that problem. The palm then hit the corner. Moving",
            "the pin rearward cleared the path but shortened the final retreat",
            "to 75 mm. Pull back 15 mm more in later attempts.","",
            "On rimstop case 0 the wing moved but the whole packet slid 439 mm.",
            "In holdline case 0 both open fingers pressed the lower side, limiting",
            "median shift to 11.9 mm. The first finger lost the pin at 48.46 s,",
            "offset exceeded 15 mm at 48.71 s, the finger stem hit the forearm",
            "and tip reserve fell below 30 mm at 49.18 s. The earlier transient",
            "palm touch stored as the first pair is distinct from that sustained",
            "collision. This mechanism must stay out of a hardware plan.","",
            "[Section traces](figures/panel.svg) · [Source](../scripts/panel_report.py) · [Towel](../design/towel.md)",""]
    (E/"panel.md").write_text("\n".join(lines))


def figure():
    style()
    g=data("holdline")[0]
    assert g['case']==0
    m=g['metrics']
    fig,axes=plt.subplots(1,3,figsize=(11,3.75),layout='constrained',sharey=True)
    history={r[0]:r[1] for r in m['history']}
    profile=dict(m["profiles"])
    for ax,t in zip(axes,[32,38,50]):
        a=history[t]
        ax.axhspan(-8,0,color="#e9e0cd")
        wing=np.array([[0,-19],[263,-19]])@np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]])+[0,19]
        ax.plot(*wing.T,lw=6,color="#b5c3c3",zorder=-1,label="Panel surface")
        for path,col,name in zip(profile[t],["#bc4e29","#00655f"],["Upper path","Lower path"]):
            ax.plot(*np.array(path).T,"o-",c=col,lw=1.9,ms=4,label=name)
            ax.scatter(*path[-1],s=38,facecolor="white",edgecolor=col,zorder=3,linewidth=1.7)
        ax.set(xlim=(-260,215),ylim=(-10,260),xlabel="Sideways position (mm)")
        ax.set_title(f"{t} s    /    {np.degrees(a):.0f}°",loc="left")
    axes[0].set_ylabel("Height over receiving side (mm)")
    axes[0].legend(frameon=False,loc="upper left")
    fig.supxlabel("Gripped panel, support hand at −45 mm. Two material paths are projected onto the end view. Open circles mark the moving edge.",fontsize=9)
    svg=E/"figures/panel.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        report()
        figure()
