"""F6. Inspect the final surface as well as edge separation."""
from collections import Counter

import numpy as np

from scripts.floor_report import E,data,plt,style
from scripts.drive_report import score
from robot.storage import Budget

GROUPS=[("towel","First grips",4),("drape","Wrist rotation",8),
        ("weave","Elasticity",6),("hem","Insertion",8),("limp","Zero bending",8),
        ("crease","Approach and crease bar",6),("retimefold","Slower wrist",4),
        ("laydown","Release sequence",4),("foldcheck","Mesh and pose",9),
        ("foldline","Fine mesh release",5),("foldcross","Revised sweep offsets",6)]


def row(name,index):
    return next(r for r in data(name) if r["case"]==index)


def midline(r):
    nx,ny=r["initial"].get("mesh",[9,7])
    pts=np.array(r["metrics"]["end_mm"]).reshape(nx,ny,3)
    return pts[:,ny//2,:][:,[0,2]]-[0,820]


def main():
    style()
    lines=["# F6 · two-hand towel fold","","The towel starts flat on an 820 mm worktop. All results are",
           "development screens. The end shape remains free after release.",
           "Both-grasp and error columns use completed integrations. Solver",
           "failures count in the first column. Listed flags overlap.","",
           "| Stage | Pass | Both grips | Solver failures | Worst median / p90 mm | Frequent failure flags |",
           "|---|---:|---:|---:|---:|---|"]
    for name,label,n in GROUPS:
        g=data(name)
        assert len(g)==n
        m=[r["metrics"] for r in g if "end_mm" in r["metrics"]]
        assert len(m)+sum("solver" in r["events"] for r in g)==n
        events=Counter(e for r in g for e in r["events"])
        flags=", ".join(f"{k} ×{v}" for k,v in events.most_common(3))
        errors=" / ".join(f"{max(q[k] for q in m):.1f}" for k in ["fold_mm","p90_mm"])
        lines.append(f"| [{label}](runs/{name}.0000.jsonl) | {score(g)} | {sum(all(q['grasp']) for q in m)}/{len(m)} | {n-len(m)} | {errors} | {flags} |")
    lines+=["","## What changed after acquisition","",
            "In the crease experiment all three 500 g rail cases lost grip.",
            "Without the rail, case 4 met the shape gates but exceeded the",
            "reference speed limit. The retimed path took 8% longer.",
            "Lowering the wrist before release failed both times. The same",
            "change after opening, followed by a sweep with separated fingers,",
            "cleared both 9 × 7 tests. Compare the last retimed case with",
            "the first sweep at the same resolution and step.","",
            "## Resolution and placement sensitivity","",
            "Every row below uses the first sweep. Positions are imposed offsets",
            "of the initial cloth. Errors use the full precision vertices before",
            "rounding. The anchor column measures movement of the far half.","",
            "| Case | Mesh | Step ms | x/y mm | Median mm | p90 mm | Anchor mm | Board | Max strain | Result |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    check=data("foldcheck")
    for r in check:
        c,m=r["initial"],r["metrics"]
        p,q=c["mesh"]
        lines.append(f"| {r['case']} | {p} × {q} | {1000*c['dt']:g} | {1000*c.get('dx',0):g}/{1000*c.get('dy',0):g} | "
                     f"{m['fold_mm']:.1f} | {m['p90_mm']:.1f} | {m['stationary_mm']:.1f} | {m['on_board']:.1%} | "
                     f"{m['strain']:.1%} | {', '.join(r['events']) or 'pass'} |")
    lines+=["","## Shortening the carry","",
            "The five fine cases include five separately logged interruptions",
            "before successful resumption. Only completed runs contribute scores.",
            "Selected carry x = 715 mm and 84 mm nominal release height using",
            "the five 11 × 9 cases. The last six recheck the same release on",
            "coarser representations. See [second crease](panel.md) for the full",
            "four-layer attempt.","",
            "| Batch and case | Mesh | x and height mm | Offset mm | Median / p90 mm | Anchor mm | Result |",
            "|---|---|---:|---:|---:|---:|---|"]
    for name in ("foldline","foldcross"):
        for r in data(name):
            c,m=r["initial"],r["metrics"]
            p,q=c["mesh"]
            lines.append(f"| {name} {r['case']} | {p} × {q} | {1000*c['target_x']:.0f}, {1000*c['release']:.0f} | "
                         f"{1000*c.get('dx',0):.0f}, {1000*c.get('dy',0):.0f} | "
                         f"{m['fold_mm']:.1f} / {m['p90_mm']:.1f} | {m['stationary_mm']:.1f} | {r['outcome']} |")
    lines+=["","## Interpretation","",
            "The 11 × 9 fold missed both alignment gates. The final centerline",
            "shows a displaced crease, although all vertices were within the",
            "worktop envelope. This is sensitivity to the cloth representation.",
            "Physical fabric stiffness and friction are unknown. The earlier",
            "retimed wrinkle cleared the median but failed the board gate.",
            "The score also requires anchor stability, two grips, lift, crossing,",
            "clearance, settling, limited strain and the robot motion limits.","",
            "The raw held fractions in early grids can exceed unity by a sample",
            "from the denominator approximation. Grip flags use consecutive lost",
            "samples. The fraction was corrected before retiming and is unused here.",
            "No stacking, spreading, hardware trial or autonomous grasp is implied.","",
            "[Cross sections](figures/fold.svg) · [Analysis](../scripts/fold_report.py) · [Protocol](../paper/experiments.md)",""]
    (E/"fold.md").write_text("\n".join(lines))
    fig,axes=plt.subplots(1,2,figsize=(11.2,3.85),layout="constrained",sharey=True)
    groups=[("A    After release · 9 × 7 grid",[("Retreat",row("retimefold",3)),("Open-finger sweep",row("laydown",2))]),
            ("B    Same sweep · 1 ms step",[("11 × 9 grid",row("foldcheck",6)),("9 × 7 grid",row("foldcheck",3))])]
    for ax,(title,curves) in zip(axes,groups):
        ax.axhspan(-6,0,color="#ddd1be")
        ax.axvline(560,color="#8191a2",ls=":",lw=1)
        for (label,r),color in zip(curves,("#c05228","#007b79")):
            pts=midline(r)
            ax.plot(*pts.T,"o-",ms=4,lw=2,color=color,label=label)
            ax.scatter(*pts[0],s=60,facecolor="white",edgecolor=color,zorder=4,linewidth=2)
        ax.set(xlim=(520,880),ylim=(-6,115),xlabel="Distance forward (mm)")
        ax.set_title(title,loc="left")
        ax.legend(frameon=False,fontsize=9,loc="upper left")
    axes[0].set_ylabel("Height above table (mm)")
    fig.supxlabel("Settled centerline at y ≈ 0. Open circle marks the moved edge. Dotted line marks the intended crease.",fontsize=9)
    svg=E/"figures"/"fold.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(15000000):
        main()
