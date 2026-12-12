"""Sensitivity to relief geometry, step size, contact buffers and mesh density."""
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import COLORS,NUMERICAL,E,groups,perf,plt,save,sources,style,write_table,device_report

NAMES="vbdpilot vbdcpu slotmesh slotstock lips layers liptime capacity"


def sag(r):
    return max(abs(v) for v in r["metrics"]["edge_mm"])


def tabulate(r):
    m,c=r["metrics"],r["initial"]
    return dict(id=r["id"],result=r["outcome"],flags=" ".join(r["events"]),device=c["device"],
                mass_g=m["mass_g"],pitch_mm=m["spacing_mm"],rows=c["mesh"][0],cols=c["mesh"][1],
                diagonal=c.get("diagonal","alternate"),slot_mm=1000*c["slot"],
                end_mm=1000*c.get("end",.410) if c["slot"] else None,initial_gap_mm=c["drop"]*1000,
                hz=round(1/c["dt"]),iterations=c["iterations"],self_contact=c["self_collision"],
                gap_mm=c.get("gap",.004)*1000,exclude_mm=c.get("exclusion",0.)*1000,
                vertex_capacity=c.get("vb",48),edge_capacity=c.get("eb",96),
                vertex_max=m["vertex_pairs"],edge_max=m["edge_pairs"],min_table_mm=m["support_mm"],
                support_pairs=m["support_pairs"],peak_strain=m["strain"],p95_strain=m["p95_strain"],
                velocity95=m["end_speed95_m_s"],minus_mm=m["edge_mm"][0],plus_mm=m["edge_mm"][1],
                xy_mm=m["xy_mm"],**perf(r))


def difference(x,y):
    a,b=x["metrics"],y["metrics"]
    change=abs(np.subtract(a["edge_mm"],b["edge_mm"])).max()
    strain=abs(a["p95_strain"]-b["p95_strain"])*100
    valid=not NUMERICAL.intersection(x["events"]+y["events"])
    verdict="invalid" if not valid else ("within" if change<=2 and strain<=1 else "outside")
    return f"{change:.3f} | {strain:.4f} | {verdict}"


def figure(g):
    style()
    fig,axs=plt.subplots(2,2,figsize=(11.8,7.8),layout="constrained")
    a,b,c,d=axs.flat
    for i,row in enumerate([g["slotmesh"][j] for j in (4,9,14,19)]):
        m=row["metrics"]
        z=np.array(m["leading_mm"])-1.5
        a.plot(np.linspace(-180,180,len(z)),z,label=f"{m['spacing_mm']:g} mm pitch",color=COLORS[i],lw=2)
    for y in [-108,108]:
        a.axvline(y,color="#67798b",ls="--",lw=.9)
    a.set(title="A   Original openings, 1,200 Hz, 12 iterations",xlabel="Across the free edge (mm)",
          ylabel="Height change (mm)")
    a.legend(loc="lower center",ncol=2,fontsize=8,frameon=False)
    for j,label in enumerate(("600 Hz  /  6","1,200 Hz  /  6","600 Hz  /  12","1,200 Hz  /  12")):
        rows=g["slotmesh"][1+j::5]
        h=[r["metrics"]["spacing_mm"] for r in rows]
        b.plot(h,[sag(r) for r in rows],"o-",color=COLORS[j],lw=2,label=label)
        d.plot(h,[r["performance"]["wall_s"] for r in rows],"o-",color=COLORS[j],lw=2)
        for r in rows:
            if "strain" in r["events"]:
                b.plot(5,sag(r),"x",color="#18232e",ms=11,mew=2)
    for ax in (b,d):
        ax.set_xscale("log",base=2)
        ax.set_xticks([40,20,10,5],["40","20","10","5"])
        ax.invert_xaxis()
        ax.set_xlabel("Mesh pitch (mm)")
    b.axhline(3,color="#657182",lw=1.2,ls=":")
    b.legend(fontsize=8,ncol=2,frameon=False)
    b.set(title="B   Rate and iteration sensitivity",ylabel="Greater sag at the two grips (mm)",ylim=(0,58))
    d.set(title="D   Original openings, one simulated second",ylabel="CUDA wall time (s)")
    for j,(lab,rows) in enumerate([("52.6 g",[g["lips"][8],g["liptime"][0],g["liptime"][2]]),
                                  ("200 g",[g["capacity"][k] for k in (0,5,6)])]):
        rates=np.array([round(1/r["initial"]["dt"]) for r in rows])
        c.plot(rates,[sag(r) for r in rows],"o-",color=COLORS[j],label=lab,lw=2)
    c.set_xticks(rates)
    c.axhline(3,color="#657182",lw=1.2,ls=":",label="3 mm target")
    c.set(title="C   Shortest notch, 5 mm pitch",xlabel="Steps per simulated second",
          ylabel="Greater sag at the two grips (mm)",ylim=(0,12))
    c.legend(frameon=False,fontsize=9)
    fig.supxlabel("Dashed verticals mark the two grip lines. Crosses indicate excessive strain. The short notch ends 18 mm past the sheet edge.",fontsize=10)
    save(fig,"slots")


def report(g):
    rows=[r for a in g.values() for r in a]
    write_table(E/"slots.csv",[tabulate(r) for r in rows])
    cap=g["capacity"]
    for i,j in [(0,7),(2,8)]:
        assert cap[i]["assets_sha256"]==cap[j]["assets_sha256"]
        assert all(cap[j]["initial"][k]==v for k,v in cap[i]["initial"].items() if k!="gap")
    lines=["# F19 · does the sheet stay within reach?","",
           "The old pickup target is suspended. No slotted trial met the",
           "3 mm requirement at both hands. Shorter openings reduce sag,",
           "but the final height still changes with the integration rate.",
           "Changing the target on the basis of one run risks putting a",
           "finger through the sheet or into the table.","",
           "![Convergence of the unsupported edge](figures/slots.svg)","",
           "## What changed","",
           "Use Newton's vertex block descent (VBD) thin-shell solver on",
           "Warp. The sheet is 480 by 360 mm with no attachments. It spans",
           "two open-ended slots at ±108 mm. The rigid stationary board",
           "has no folding leaf, pinch load or arm. Most slotted trials start",
           "0.35 mm above nominal support and last 1 s. Solid controls include",
           "a 20 mm drop. Changing the opening also changes the reachable",
           "grip depth. 88 mm is narrower than the 104 mm pads. A 338 mm",
           "rear lip requires a shorter finger and explicit clearance checks.","",
           "The thinner proxy is 52.63 g with a 1.5 mm collision radius,",
           "the other 200 g with a 5 mm radius. Membrane prior 1,800 N/m,",
           "bending proxies 0.040 and 0.132 mN m and friction 0.55 are",
           "unmeasured. Area weights preserve mass. Bending stiffness is",
           "scaled inversely with pitch to compensate for the hinge length",
           "factor in the local kernel. The grid and angular model still",
           "affect the effective stiffness. The self-contact search uses",
           "vertex–triangle and edge–edge checks. Table contact uses vertices.",
           "No triangle-interior clearance certificate is implied.","",
           "## Numerical checks on the thinner proxy","",
           "| Pitch | Rate Hz | Iterations | Sag left / right mm | Peak strain % | Final p95 strain % | GPU s | Flags |",
           "|---|---:|---:|---|---:|---:|---:|---|"]
    for r in g["slotmesh"]:
        if not r["initial"]["slot"]:
            continue
        t=tabulate(r)
        lines.append(f"| {t['pitch_mm']:g} | {t['hz']} | {t['iterations']} | {-t['minus_mm']:.2f} / {-t['plus_mm']:.2f} | "
                     f"{t['peak_strain']*100:.2f} | {t['p95_strain']*100:.3f} | {t['wall_s']:.2f} | {t['flags']} |")
    lines+=["","The comparison below requires a maximum 2 mm change at either",
            "grip and at most one percentage point change in final p95 edge",
            "strain. A numerical fault invalidates the comparison. Matching",
            "two runs can leave both outside the physical tolerance.","",
            "| Change | Edge difference mm | p95 strain change pp | Difference gate |","|---|---:|---:|---|"]
    for desc,x,y in [("Original, 10 to 5 mm",g["slotmesh"][14],g["slotmesh"][19]),
                     ("Original, 600 to 1,200 Hz",g["slotmesh"][18],g["slotmesh"][19]),
                     ("Short, 10 to 5 mm",g["lips"][4],g["lips"][8]),
                     ("Short, 1,200 to 2,400 Hz",g["lips"][8],g["liptime"][0]),
                     ("Short, 2,400 to 4,800 Hz",g["liptime"][0],g["liptime"][2]),
                     ("Heavy short, 10 to 5 mm",g["lips"][5],cap[0]),
                     ("Heavy short, 1,200 to 2,400 Hz",cap[0],cap[5]),
                     ("Heavy short, 2,400 to 4,800 Hz",cap[5],cap[6]),
                     ("Heavy short, reduce gap",cap[0],cap[7]),("Heavy original, reduce gap",cap[2],cap[8]),
                     ("Heavy original, disable self-contact",cap[2],g["layers"][8])]:
        lines.append(f"| {desc} | {difference(x,y)} |")
    lines+=["","## Layer thickness and capacity","",
            "At 5 mm pitch a 10 mm layer threshold can put nearby parts",
            "of the undeformed sheet into collision at initialization. Even",
            "on solid support one such case reached 153% strain and vertices",
            "passed through the top by over 5 mm. An 11 mm rest-distance",
            "exclusion for local neighbors removed these false interactions.",
            "This filter could also suppress a very tight crease. Test folds",
            "separately. Increasing the search gap from 4 to 8 mm added many",
            "candidates and exhausted buffers. Counts below are maximum",
            "candidate entries per row. They do not count actual collisions.",
            "All earlier overflows remain invalid.","",
            "| Trial with 160 / 224 capacity | Vertex / edge | Sag mm | Peak strain % | Support min mm | Steps/s | Flags |",
            "|---|---:|---:|---:|---:|---:|---|"]
    labels=["18 mm lip","26 mm lip","Full","Solid","Solid, no local exclusion",
            "18 mm at 2,400 Hz","18 mm at 4,800 Hz","18 mm, 5 mm gap","Full, 5 mm gap"]
    for label,r in zip(labels,cap,strict=True):
        t=tabulate(r)
        lines.append(f"| {label} | {t['vertex_max']} / {t['edge_max']} | {sag(r):.3f} | "
                     f"{100*t['peak_strain']:.2f} | {t['min_table_mm']:.3f} | {t['steps_s']:.1f} | {t['flags'] or 'clear'} |")
    lines+=["","## Matched CPU and GPU runs","",
            "| 475 vertices | Host s | Device s | Host / device | Max grip difference mm |",
            "|---|---:|---:|---:|---:|"]
    for label,cuda,host in zip(["Solid","Slotted"],g["vbdpilot"][:2],g["vbdcpu"],strict=True):
        assert cuda["assets_sha256"]==host["assets_sha256"]
        assert all(cuda["initial"][k]==v for k,v in host["initial"].items() if k!="device")
        a,b=host["performance"]["wall_s"],cuda["performance"]["wall_s"]
        delta=abs(np.subtract(cuda["metrics"]["edge_mm"],host["metrics"]["edge_mm"])).max()
        lines.append(f"| {label} | {a:.3f} | {b:.3f} | {a/b:.1f}× | {delta:.6f} |")
    lines+=["","Single measurements on each device. JIT and cache effects may",
            "remain after the one-step warm-up. The two matching positions",
            "do not demonstrate whole-mesh equivalence. Setup and wall time",
            "are separate in the [complete matrix](slots.csv).","",*device_report(rows),
            *sources(g),"","[Analysis](../scripts/slot_report.py) · [Solver](../robot/weave.py) · "
            "[Fixture](../robot/drop.py) · [Newton tuning notes](https://newton-physics.github.io/newton/stable/concepts/simulation_tuning_vbd.html)","",
            "Measure a side-view profile at both pickup points over a mock",
            "notch with a real cloth. Test a shallow opening with a tapered",
            "lower jaw and an explicit capture range. Until these agree,",
            "no prior coarse grasp or folding success is mechanically validated."]
    (E/"slots.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        g=groups(NAMES)
        report(g)
        figure(g)
