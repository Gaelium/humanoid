"""All F14 coarse flex comparisons. Resolve sections from final material points."""
from collections import Counter

import numpy as np

from robot.storage import Budget
from scripts.floor_report import E,data,plt,style


TESTS = {
    "thirdstart": "First fold, original carry", "thirdarc": "First fold, arc",
    "thirdturn": "First fold, wrist inversion", "leaf": "Free pivot",
    "highleaf": "Raised pivot", "fineleaf": "10 × 7 pivot",
    "lowleaf": "Lower stops", "flexcost": "Integration at rest",
    "tuck": "Indexed first crease", "sparseleaf": "Sparse motion",
    "foldtuck": "Two folds with offset crease",
}


def height(r):
    m=r["metrics"]
    # Some first runs only stored each end point to the nearest millimeter.
    return m.get("height95_mm",np.percentile(np.asarray(m["end_mm"])[:,2],95)-820.)


def report(g):
    lines=["# F14 · the seam in a coarse cloth model","",
           "All trials use privileged reference commands. The starting towel",
           "is laid flat by hand over finger reliefs. A second free leaf at the",
           "far edge must be raised, returned and released by its side handle.",
           "Each experimental setting is counted once. Film and replay are",
           "outside these denominators. These are parameter screens.","",
           "![End sections and release failures](figures/thirds.svg)","",
           "| Test | Pass / total | Frequent failed checks, overlapping |",
           "|---|---:|---|"]
    for b,rows in g.items():
        count=Counter(k for r in rows for k in r["events"])
        events=", ".join(f"{k} ×{n}" for k,n in count.most_common(4))
        lines.append(f"| [{TESTS[b]}](runs/{b}.0000.jsonl) | "
                     f"{sum(r['outcome']=='pass' for r in rows)} / {len(rows)} | {events} |")
    lines+=["","## Mesh and release","",
            "Below, p95 is height above the surface at rest. A tilde marks",
            "calculation from whole-millimeter coordinates (±0.5 mm rounding).",
            "The simulation applied its limits at full precision. The 55 mm",
            "threshold is necessary but insufficient. An aligned packet can",
            "coexist with a lost grip, fallen section or unrecovered panel.","",
            "| Record | Rows × cols | First crease x mm | Hinge x / z mm | Radius mm | Pin N | p95 mm | Median second error mm | Handle drift mm | First failure |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
    for b in ("highleaf","fineleaf","foldtuck"):
        for r in g[b]:
            c,m=r["initial"],r["metrics"]
            nx,ny=c["mesh"]
            approx="~" if "height95_mm" not in m else ""
            lines.append(f"| {r['id']} | {nx} × {ny} | {1000*c.get('crease',.48):g} | "
                         f"{640+c['hinge_shift']*1000:g} / {c['axis']*1000:g} | "
                         f"{c.get('radius',.005)*1000:g} | {c.get('pin_force',16):g} | "
                         f"{approx}{height(r):.2f} | {m['cross_mm']:.2f} | {m['drift_mm']:.2f} | "
                         f"{(r['events'] or ['pass'])[0]} |")
    coarse=g["foldtuck"][4]
    fine=g["fineleaf"][0]
    m=coarse["metrics"]
    assert [r["case"] for r in g["foldtuck"] if r["outcome"]=="pass"]==[4,5]
    assert all(r["metrics"]["instability_s"]==1.48 for r in g["sparseleaf"])
    lines+=["","## Decision","",
            "The short carry to 585 mm combined with a pivot at 674 mm",
            "passed at both 16 N and 26 N of commanded side grip. The lower",
            f"setting ({coarse['id']}) finished in {m['duration_s']:.2f} s.",
            f"Its first and second median errors were {m['first']['fold_mm']:.1f} and",
            f"{m['cross_mm']:.1f} mm. Peak wrist moment was {m['wrist_Nm']:.2f} N m.",
            f"Pin drift reached {m['drift_mm']:.2f} mm. Retreat reached {m['retreat_mm']:.1f} mm.",
            "Only the lower setting needs to be reproduced for the positive clip.","",
            "The same path with 3 mm contact radius failed the board check.",
            "The successful 5 mm model explicitly moved a vertex row from",
            "480 to 465 mm. A real free towel has no such prescribed fold line.",
            "A coarse triangle and its rounding can bridge a finger slot.",
            "The finer test covers the earlier raised pivots. It does not repeat",
            f"the winning tuck. {fine['id']} missed height alone at",
            f"about {height(fine):.1f} mm. Three others lost their pinches.","",
            "At rest both Newton Jacobians predicted 0.814 mm maximum motion",
            "at 7 × 5 versus 10.855 mm at 10 × 7. All four CG attempts were",
            "unstable. All six sparse motion attempts terminated at 1.48 s.",
            "Do not use that faster solver to label grasps. A change in the",
            "solver or its initialization could change the result.","",
            "Reassess unsupported reach into the slots with independent",
            "deformable mechanics, measured material behavior and a refined",
            "unbiased mesh. Require explicit gripper contact and transfer",
            "before crediting folding. Stacking, mixed piles, unprepared",
            "articles, timing uncertainty and physical folding remain open.","",
            "[Analysis](../scripts/third_report.py) · [Protocol](../paper/experiments.md) · "
            "[Motion](../robot/thirds.py) · [Scoring](../robot/flap.py)"]
    (E/"thirds.md").write_text("\n".join(lines)+"\n")


def figure(g):
    style()
    fig,(left,right)=plt.subplots(1,2,figsize=(12,4.4),layout="constrained")
    for b,i,color,label in [("highleaf",0,"#ba542d","Raised leaf, 35 nodes"),
                            ("fineleaf",0,"#49689b","Same motion, 70 nodes"),
                            ("foldtuck",4,"#007369","Offset tuck, 35 nodes")]:
        r=g[b][i]
        nx,ny=r["initial"]["mesh"]
        p=np.asarray(r["metrics"]["end_mm"]).reshape(nx,ny,3)[:,ny//2]
        left.plot(p[:,0],p[:,2]-820,"o-",lw=1.8,ms=4,label=label,color=color)
    left.axhline(0,color="#8795a2",lw=1.)
    left.set(title="A   Terminal material centerline",xlabel="Forward position (mm)",ylabel="Height above board (mm)")
    left.set_ylim(-3,110)
    left.legend(frameon=False,fontsize=9,loc="upper left")
    labels=["Raised leaf","Finer mesh","Offset tuck"]
    for i,b in enumerate(("highleaf","fineleaf","foldtuck")):
        rows=g[b]
        for x,r in zip(np.linspace(i-.26,i+.26,len(rows)),rows):
            k=0 if not r["events"] else (1 if r["events"]==["flat"] else 2)
            color=["#007369","#ba542d","#49689b"][k]
            right.scatter(x,height(r),s=55,c=color,marker=["o","^","x"][k])
    for label,m,c in zip(("Cleared all gates","Height alone","Other failures"),"o^x",("#007369","#ba542d","#49689b")):
        right.scatter([],[],s=45,c=c,marker=m,label=label)
    right.set(xticks=range(3),xticklabels=labels,ylim=(20,98),ylabel="95th percentile height (mm)",
              title="B   Falling below 55 mm does not ensure a fold")
    right.axhline(55,color="#8795a2",ls="--",lw=1.,zorder=0)
    right.legend(ncol=3,loc="upper center",fontsize=8.4,frameon=False,columnspacing=1.,handletextpad=.3)
    fig.supxlabel("Prepared towel, rear leaf and reference control. Each symbol in B represents one setting. No physical tests.",fontsize=9)
    p=E/"figures/thirds.svg"
    fig.savefig(p,metadata={"Date":None})
    p.write_text("\n".join(line.rstrip() for line in p.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(20_000_000):
        groups={name:data(name) for name in TESTS}
        report(groups)
        figure(groups)
