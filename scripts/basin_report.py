"""Sink geometry changes, including every held-out trial and adverse paired result."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,write_table,E,style,save,plt,COLORS
from scripts.assessment import Group,MODES,summary,failure_list


INPUTS="washmass rimretry rimgate"


def measure(r):
    m,c=r["metrics"],r["initial"]
    limits=m.get("corridor_mm",[None]*3)
    return dict(id=r["id"],mode=r["mode"],seed=r["seed"],outcome=r["outcome"],events=" ".join(r["events"]),
                first_s=min(r["event_s"].values(),default=None),diameter_mm=c["radius"]*2000,
                retries=r["retries"],rail_g=c["slider_scale"]*111.,moved=int("rinse_shift" in c),
                front_mm=limits[0],rear_mm=limits[1],idle_mm=limits[2],
                rail_force_N=max(m["brush_peak_N"]),sampled_N=max(m["brush_sampled_N"]),
                both=min(m["wash"]),position_mm=max(abs(np.asarray(m["final_mm"]))),
                **{k:m[k] for k in ("rinse","duration_s","peak_tilt_deg","slip_mm","wrist_Nm","duty_ratio","tip_mm")})


def plot(pairs,held):
    fig,axes=plt.subplots(1,3,figsize=(12.4,4.75))
    fig.subplots_adjust(left=.07,right=.975,top=.76,bottom=.21,wspace=.33)
    fig.text(.018,.92,"Room for the disc at both stations",fontsize=18,weight="bold")
    fig.text(.018,.85,"Model   /   plastic disc   /   known-state, delayed and camera modes   /   fixed rectangular hands")
    for a,k,title in zip(axes[:2],["front_mm","idle_mm"],["Front rim","Brush during rinse"]):
        for i,(v,w) in enumerate(zip(*pairs)):
            a.plot([0,1],[v[k],w[k]],c=COLORS["MEA".index(v["mode"])],alpha=.58,lw=1.1)
            a.scatter([0,1],[v[k],w[k]],c=COLORS["MEA".index(v["mode"])],s=14)
        a.axhline(8,ls="--",c="#974526")
        a.set(xticks=[0,1],xticklabels=["Original","Relocated"],ylabel="Smallest gap (mm)",
              xlim=(-.25,1.25),title=title,ylim=(-2,38))
        a.grid(axis="y",alpha=.2)
    a=axes[2]
    for i,size in enumerate((220,240)):
        rows=[x for x in held if round(x["diameter_mm"])==size]
        a.scatter([x["rail_g"] for x in rows],[x["rail_force_N"] for x in rows],
                  label=f"{size} mm",c=COLORS[i],s=12,alpha=.65)
    a.axhline(15,ls="--",c="#974526")
    a.set(ylim=(0,16.5),title="Fresh starts",xlabel="Moving mass per rail (g)",ylabel="Peak brush force (N)")
    a.legend(frameon=False,loc="lower right")
    fig.text(.02,.036,"Left and center connect twelve matched trials. Dashed lines mark the 8 mm geometric margin and 15 N brush limit. At right, 300 runs share 100 physical settings.",fontsize=9)
    save(fig,"basin")


def result(g):
    reports=[Group("washmass","Initial positions"),Group("rimgate","Moved stations")]
    before,after=([measure(r) for r in g["rimretry"] if ("rinse_shift" in r["initial"])==k] for k in [False,True])
    assert len(before)==len(after)==12
    for a,b in zip(before,after):
        assert (a["seed"],a["mode"])==(b["seed"],b["mode"])
    assert [sum(r["outcome"]=="pass" for r in rows) for rows in (before,after)]==[6,12]
    changed=[measure(r) for r in g["rimgate"]]
    plot((before,after),changed)
    out=["# Wet-grip proxy with measured rim clearance","",
         "The lighter passive brush cleared the previous overload control.",
         "Its first fresh evaluation still had two contacts with the sink rim.",
         "The revised layout cleared 100 fresh simulated starts per mode.",
         "Both sets use fixed palms and the previous 104 mm rectangular jaws.",
         "The later adjacent-link audit F28a found penetration at this wrist",
         "on related motions. Use the gaps to compare the cell layouts only.",
         "Treat wet friction, fluid exposure and cleaning as unvalidated.","",
         "![Gaps and brush peaks](figures/basin.svg)","",
         "## F17f and h · two fresh sets","",*summary(reports),"",*failure_list(reports),"",
         "M receives the known start. E adds actuator errors and delayed feedback.",
         "A estimates pose from a calibrated camera. Each starts with a single",
         "staged disc and uses an existing valve and two added passive brush",
         "rails. Moving mass per rail is a uniform 45.95–56.17 g assumption.",
         "The valve does not simulate fluid dynamics. A brush path or flow",
         "exposure score cannot establish cleanliness.","",
         "## F17g · same input, one geometric change","",
         "Move spray and rinse pose 17 mm toward the back of the basin.",
         "Move brushes, supports and scrubbing pose 28 mm back so the disc",
         "can pass the idle brushes. At the integration rate check the swept",
         "projection at low height. Require 8 mm to both rims and the idle",
         "brush during rinse. Earlier F17f had no such margin check. Initial",
         "implementation stopped before scoring three dispatches owing to",
         "a variable-name collision. The corrected runner used identical",
         "settings. All three interruptions are linked below.","",
         "| Geometry | Passed | Min front mm | Min rear mm | Min idle mm | Max force N |",
         "|---|---:|---:|---:|---:|---:|"]
    for label,rows in zip(("Original","Moved"),(before,after)):
        out.append(f"| {label} | {sum(x['outcome']=='pass' for x in rows)}/12 | "
                   +" | ".join(f"{min(x[k] for x in rows):.3f}" for k in ("front_mm","rear_mm","idle_mm"))
                   +f" | {max(r['rail_force_N'] for r in rows):.3f} |")
    out+=["","Both 240 mm settings, 39067 and 39001, lost all modes under",
          "the new margin check at the original positions. Actual contact",
          "on 39067 started at 35.120 s in M and 35.165 s in E. The A",
          "run on that seed missed the margin without registering contact.",
          "Do not reinterpret that pass under the original protocol.","",
          "## Fresh F17h margins","",
          "Minima across the low approach and transfer, worst peak from 1 ms",
          "samples, worst slip and lowest coverage across both faces. Each",
          "row has 50 physical starts.","",
          "| Size | Mode | Pass | Front mm | Rear mm | Idle mm | N | Slip mm | Wash | Rinse | Slowest s |",
          "|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for size in (220,240):
        for mode in MODES:
            rows=[x for x in changed if round(x["diameter_mm"])==size and x["mode"]==mode]
            assert len(rows)==50
            low=lambda k:min(x[k] for x in rows)
            high=lambda k:max(x[k] for x in rows)
            out.append(f"| {size} | {mode} | {sum(x['outcome']=='pass' for x in rows)}/50 | "
                       f"{low('front_mm'):.2f} | {low('rear_mm'):.2f} | {low('idle_mm'):.2f} | "
                       f"{high('rail_force_N'):.3f} | {high('slip_mm'):.2f} | {low('both'):.2%} | "
                       f"{low('rinse'):.2%} | {high('duration_s'):.2f} |")
    worst=min(changed,key=lambda x:min(x["front_mm"],x["rear_mm"],x["idle_mm"]))
    out+=["",f"Smallest margin on {worst['id']}. Measure installed rail spacing,",
          "available travel and wet mass before testing an unbreakable article.",
          "The next comparison changes the palm and forearm. Repeat the",
          "geometry screen on any revision.","",
          "[Initial force study](kitchen.md) · [measurements](basin.csv) ·",
          "[protocol](../paper/experiments.md). Rebuild with `python -m scripts.basin_report`.",""]
    return "\n".join(out+sources(dict(g,rimspace=[])))+"\n"


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        style()
        data=groups(INPUTS)
        write_table(E/"basin.csv",[measure(r) for rows in data.values() for r in rows])
        (E/"basin.md").write_text(result(data))
