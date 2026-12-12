"""Geometric check of mid-surface clearance across all registered supports."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,save,write_table,perf,device_report,E,style,plt,COLORS


def setting(r):
    c=r["initial"]
    return "solid" if not c["slot"] else "short" if "end" in c else "deep"


def tab(r):
    c,m=r["initial"],r["metrics"]
    return dict(id=r["id"],support=setting(r),pitch_mm=m["spacing_mm"],mass_g=m["mass_g"],
                radius_mm=1000*c["radius"],method="surface" if c["surface"] else "nodes",
                outcome=r["outcome"],flags=" ".join(r["events"]),peak_inset_mm=m["deepest_mm"],
                final_inset_mm=max(m["final_inset_mm"]),min_node_mm=m["support_mm"],
                left_mm=m["edge_mm"][0],right_mm=m["edge_mm"][1],
                peak_strain=m["strain"],**perf(r))


def run():
    g=groups("facecheck")
    rows=g["facecheck"]
    table=[tab(r) for r in rows]
    write_table(E/"faces.csv",table)
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(11,4.8),layout="constrained")
    for j,(name,stock) in enumerate([("deep",False),("short",False),("deep",True),("short",True)]):
        for surface in [False,True]:
            selected=[p for p in table if p["support"]==name and (p["mass_g"]>100)==stock and
                      (p["method"]=="surface")==surface]
            x=[p["pitch_mm"] for p in selected]
            label=f"{name.title()}, {200 if stock else 53} g" if surface else None
            kw=dict(color=COLORS[j],label=label,ls="-" if surface else "--",lw=1.9,
                    marker="o" if surface else "x")
            a.plot(x,[p["peak_inset_mm"] for p in selected],**kw)
            b.plot(x,[-min(p["left_mm"],p["right_mm"]) for p in selected],**kw)
    a.axhline(.5,color="#243441",ls=":")
    b.axhline(3,color="#243441",ls=":")
    a.set(title="A   Deepest support intersection",ylabel="Uniform inset (mm)")
    b.set(title="B   Drop at the worse pickup line",ylabel="Sag (mm)")
    a.legend(ncols=2,frameon=False,loc="upper right",fontsize=8)
    for ax in a,b:
        ax.set(xticks=[20,10,5],xlabel="Pitch (mm)")
        ax.invert_xaxis()
        ax.grid(axis="y",alpha=.16)
    fig.suptitle("F19g   /   Newton CUDA      Solid lines include face contact     ·     Dashes use vertices",fontsize=13)
    save(fig,"faces")
    lines=["# Support contact between vertices","",
           "6/6 solid controls and 2/20 slotted trials met the gates. Both slotted passes",
           "vanished at the next refinement. At 5 mm no slot passed. The nominal",
           "3 mm height requirement remains unresolved even before closing a hand.",
           "These are paired deterministic checks, with no household success estimate.","",
           "![Intersection and droop](figures/faces.svg)","",
           "[Input, endpoint, stability and timing table](faces.csv) ·",
           "[Prescription](../paper/experiments.md) · [Earlier trials](slots.md)","",
           "Positive inset means the triangle intersects the board. The separating-axis",
           "test shrinks all six box faces equally and evaluates every integration step.",
           "Its negative is a gap in the box infinity norm. It omits layer thickness.",
           "In case 2 the closest node stayed 1.48 mm outside while a face entered",
           "2.56 mm. Adding contact against faces and edges removed every positive",
           "inset in this group. Normal clearance of the full thickness is a separate issue.",
           "The two extra face failures are included even when the height also failed.","",
           "| Case pair | Mass g | Slot | Pitch mm | Peak inset, nodes / full mm | Final, nodes / full mm | Drop, nodes / full mm |",
           "|---|---:|---|---:|---:|---:|---:|"]
    for i in range(0,len(table),2):
        p,q=table[i:i+2]
        assert p["method"]=="nodes" and q["method"]=="surface"
        assert all(p[k]==q[k] for k in ("support","pitch_mm","mass_g"))
        def pair(key):
            return f"{p[key]:.2f} / {q[key]:.2f}"
        def sag(row):
            return -min(row["left_mm"],row["right_mm"])
        lines.append(f"| {i}–{i+1} | {q['mass_g']:.1f} | {q['support']} | {q['pitch_mm']:.0f} | "
                     f"{pair('peak_inset_mm')} | {pair('final_inset_mm')} | {sag(p):.2f} / {sag(q):.2f} |")
    lines+=["","At 5 mm the full contact change moved the deep, light edge by less than",
            "0.2 mm compared with node contact. The same surface method changed",
            "from 18.73 to 38.80 mm drop between 10 and 5 mm. Geometry alone does",
            "not fix integration error. Both finger support openings remain assisted",
            "controls. See [recorded F19f views](slotfilm.json) for the original issue.",
            "No F19g videos are used. Rebuild with `python -m scripts.face_report`.",""]
    lines+=device_report(rows)+sources(g)
    (E/"faces.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(8_000_000):
        run()
