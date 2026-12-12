"""F28d and F29a. Compare rigid-object performance on a common set of starts."""
from collections import Counter
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,sources,style,save,COLORS,plt,E
from scripts.bridge_report import trial,rate,ROUTES
from scripts.buffer_follow import select

INPUTS="endload springarm springstep springfault shortarm steparm"


def guide(r):
    return r["metrics"]["guides"]["b"]


def entry(r):
    c=r["initial"]
    arm=c["center_guides"]["b"]
    f=guide(r)
    info=trial(r) if "origin_batch" in c else dict(route="Switch faults")
    fault=c.get("strip_fault","trigger" if r["batch"]=="springfault" else "")
    return dict(id=r["id"],source=r["batch"],index=r["case"],route=info["route"],mode=r["mode"],
                seed=r["seed"],fault=fault,front=c.get("shoe"),span=c.get("shoe_span",.104),
                dt_ms=1000*c.get("dt",.001),dead_mm=1000*arm.get("dead",0.),helper_N_mm=arm.get("helper",0.)*.001,
                outcome=r["outcome"],events=" ".join(r["events"]),retries=r["retries"],
                slip_mm=r["metrics"].get("slip_mm"),wrist_Nm=r["metrics"].get("wrist_Nm"),
                **{k:f.get(k) for k in ("peak_mm","speed_m_s","impulse_Ns","stop_N","stop_ms","spring_N",
                                       "elastic_N","combined_N","energy_mJ","helper_ms","max_time_s")})


def comparison(a,b):
    assert a["initial"]|{"dt":b["initial"]["dt"]}==b["initial"]
    f,g=guide(a),guide(b)
    same=a["events"]==b["events"]
    eligible=same and abs(f["peak_mm"]-g["peak_mm"])<=.30
    spring="elastic_N" if "elastic_N" in f else "spring_N"
    for k in (spring,"stop_N"):
        eligible &= abs(f[k]-g[k])<=max(1.,.20*f[k])
    return eligible


def plot(g,prior):
    fig,(a,b)=plt.subplots(1,2,figsize=(11.3,5.35),width_ratios=(1.08,1.))
    fig.subplots_adjust(left=.07,right=.975,wspace=.28,top=.77,bottom=.22)
    fig.text(.045,.91,"Keeping support through a grip change",fontsize=18,weight="bold")
    fig.text(.045,.84,"Left, modeled transverse restoring force. Right, relative plate motion on the same dishwasher unload.")
    x=np.linspace(0,3,301)
    for i,s in enumerate([None,*g["endload"][::9]]):
        h=0. if s is None else s["initial"]["center_guides"]["b"]["helper"]*.001
        gap=0. if s is None else s["initial"]["center_guides"]["b"]["dead"]*1000
        a.plot(x,.68*x+h*np.maximum(x-gap,0.),lw=2.4 if i==2 else 1.4,ls="-" if i==2 else "--",
               c=COLORS[(2,1,0,3,4)[i]],label=f"{gap:.1f} mm, {h:.0f} N/mm" if i else "Primary")
    a.axhline(9.81*.338,c="#566572",lw=1.)
    a.set(xlim=(0.,3.03),ylim=(0,27),xlabel="Travel from center (mm)",ylabel="Restoring force (N)")
    a.legend(loc="upper left",frameon=False,fontsize=8)
    a.grid(axis="y",alpha=.2)
    for i,(name,h) in enumerate([("104 mm",prior),("Stepped",g["steparm"]),("44 mm",g["shortarm"])]):
        y=[r["metrics"]["slip_mm"] for r in h[33:36] if "slip_mm" in r["metrics"]]
        b.scatter(np.array([r["case"]-33 for r in h[33:36] if "slip_mm" in r["metrics"]])+.17*(i-1),y,marker=("o","s","x")[i],c=COLORS[i],s=46,label=name)
    b.axhline(10.,c="#566572",ls="--",lw=1.)
    b.set_yscale("log")
    b.set(xticks=range(3),xticklabels=["Mechanical","Execution","Autonomy"],ylim=(.65,5500),
          ylabel="Peak relative motion (mm, log scale)")
    b.legend(loc="upper center",ncol=3,frameon=False,fontsize=8)
    fig.text(.045,.07,"Horizontal references mark 3.32 N under gravity and the 10 mm slip limit. The camera veto on 44 mm has no slip reading.",fontsize=9)
    save(fig,"float")


def result(g):
    old=groups("clearpalm")["clearpalm"][:60]
    chosen=select()
    assert chosen["b"]["helper"]==24000 and chosen["b"]["dead"]==.002
    for k,change in [("shortarm",{"shoe_span":.044}),("steparm",{"shoe":"stepped"}),
                     ("springarm",{"center_guides":chosen})]:
        assert [r["initial"] for r in g[k]]==[r["initial"]|change for r in old]
    plot(g,old)
    write_table(E/"float.csv",[entry(r) for rows in g.values() for r in rows])
    out=["# Keep the hand centered and the plate supported","",
         "Two independent development comparisons on the F28b arm.",
         "The 680 N/m primary spring remains in both. Each evaluation",
         "mode repeats a physical start. No physical loads were measured.","",
         "![Spring force and plate loss](figures/float.svg)","",
         "## F28d · secondary springs near the ends of travel","",
         "Repeat nine difficult starts for each pair of spring parameters.",
         "Require zero limit engagement. Of eligible springs, select the",
         "lowest peak combined elastic and hard-limit force. The nominal",
         "stroke remains ±3 mm. The first column gives the distance from",
         "center to each secondary spring.","",
         "| Gap mm | Added N/mm | Pass | Stop hits | Max mm | Combined N | Energy mJ |",
         "|---:|---:|---:|---:|---:|---:|---:|"]
    for j in range(4):
        rows=g["endload"][j*9:(j+1)*9]
        d=entry(rows[0])
        cells=list(map(guide,rows))
        values=[max(x[k] for x in cells) for k in ("peak_mm","combined_N","energy_mJ")]
        out.append(f"| {d['dead_mm']:.1f} | {d['helper_N_mm']:.0f} | {rate(rows)} | "
                   f"{sum(bool(x['stop_N'] or x['stop_ms']) for x in cells)} | "+" | ".join(f"{x:.3f}" for x in values)+" |")
    arm=g["springarm"]
    prev=list(map(guide,old))
    assert not any(r["events"] or guide(r)["stop_N"] or guide(r)["stop_ms"] for r in arm)
    out+=["",f"The 2.0 mm, 24 N/mm helper passed {rate(arm)} with the full R8 face.",
          f"Stops fell from {sum(x['stop_N']>0 for x in prev)} of 60 to zero. Peak excursion was",
          f"{max(guide(x)['peak_mm'] for x in arm):.3f} mm. The guide can still engage a hard stop",
          "outside these starts. Measure breakaway, spring engagement",
          "tolerance, creep, dirt and damping before estimating life.","",
          "### Sensitivity to the integration interval","",
          "Rows show the force peaks separately. The 200 Hz feedback rate",
          "is constant. Each decision below compares 0.5 and 0.25 ms both",
          "to the previous step and to the 1 ms control.","",
          "| Case | Helper | Stop N at 1 / 0.5 / 0.25 ms | Spring N | Travel mm | Check |",
          "|---|---|---|---|---|---|"]
    for j,i in enumerate((31,35,1)):
        for add in (0,1):
            a=(arm if add else old)[i]
            b,d=g["springstep"][4*j+add:4*j+add+3:2]
            stable=all(comparison(x,y) for x,y in ((a,b),(b,d),(a,d)))
            cells=[guide(k) for k in (a,b,d)]
            def col(k):
                return " / ".join(f"{x[k]:.3f}" for x in cells)
            out.append(f"| {i} | {bool(add)} | {col('stop_N')} | {col('elastic_N' if add else 'spring_N')} | "
                       f"{col('peak_mm')} | {'pass' if stable else 'fail'} |")
    faults=g["springfault"]
    counts=Counter((entry(r)["fault"],r["retries"],tuple(r["events"])) for r in faults)
    out+=["","### Switch fault injection","",
          "| Fault | Window extensions per start | Result | Count |","|---|---:|---|---:|"]
    for (key,retry,flags),n in counts.items():
        out.append(f"| {key} | {retry} | {', '.join(flags) or 'completed'} | {n} |")
    out+=["","All inhibited starts remain incomplete. The result checks the",
          "simulated interlock only. No human recovery is credited.","",
          "## F29a · narrow distal contact with a broad backing","",
          "Return to the original guide to isolate pad width. Compare the",
          "same 65 g pad, R8 front radius and 16 mm thickness. The step",
          "retains 40 mm of the full-width backing, followed by an 18 mm",
          "nose at 44 mm width. The entire narrow case has only 44 mm of",
          "height available in the plate grip.","",
          "| Route | Full 104 mm | Narrow 44 mm | Stepped | Step peak slip mm |",
          "|---|---:|---:|---:|---:|"]
    for route in ROUTES:
        runs=[[r for r in block if trial(r)["route"]==route] for block in (old,g["shortarm"],g["steparm"])]
        out.append(f"| {route} | "+" | ".join(map(rate,runs))+f" | {max(x['metrics']['slip_mm'] for x in runs[2]):.3f} |")
    missed=[r for r in g["steparm"] if r["events"]]
    assert [r["case"] for r in missed]==[33,34,35]
    out+=["","The narrow pad fails all 18 dish routes. The step restores 15.",
          "On unload 24000 the plate starts slipping past 10 mm in all",
          "three modes. A common failure in the known-state case directs",
          "the next test toward the length of rim support. Keep closing",
          "force unchanged while measuring the contact patch.","",
          "| ID | Mode | Peak slip mm | First flag s |","|---|---|---:|---:|"]
    for r in missed:
        out.append(f"| {r['id']} | {r['mode']} | {r['metrics']['slip_mm']:.3f} | {r['event_s']['slip']:.3f} |")
    out+=["","[Per-run exports](float.csv), [original control](bridge.md),",
          "[registered limits](../paper/experiments.md). Rebuild using",
          "`python -m scripts.float_report`. Three interrupted step attempts",
          "are separate from the 60 completed commands.","",*sources(g)]
    (E/"float.md").write_text("\n".join(out)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        result(groups(INPUTS))
