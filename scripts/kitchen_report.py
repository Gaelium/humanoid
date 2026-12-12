"""Pressure, transfer, observation and first-contact tests. See F15–F17."""
import numpy as np
from robot.ledger import records
from robot.storage import Budget
from scripts.assessment import Group,summary,failure_list,score
from scripts.cloth_report import groups,sources,save,write_table,E,style,plt,COLORS

HELD=dict(padeval="Counter v1",padcheck="Counter 1.7 s",loadcheck="Load",unloadcheck="Unload",
          washcheck="Wash v1",washview="Wash v2")
PILOTS=("padpilot padslow counterfault softretry sight dishpilot washpilot washfault "
        "kitchenfilm basinfilm basinplain basinredo washshock washlight lightveto")
PHASES=("dooropen","rackout","transfer","rackin","doorclose","transit")


def high(rows,k):
    return max(np.max(r["metrics"][k]) for r in rows)


def low(rows,k):
    return min(np.min(r["metrics"][k]) for r in rows)


def section(rows,key):
    for value in sorted({r["initial"][key] for r in rows}):
        yield value,[r for r in rows if r["initial"][key]==value]


def all_modes(rows):
    return " · ".join(score([r for r in rows if r["mode"]==mode]) for mode in "MEA")


def publication(r):
    m=r["metrics"]
    c=r["initial"]
    fields=("area accessible edge pressure_band mean_N force_max_N arm_gap_mm pad_gap_mm park_mm mug_mm "
            "approach_mps work_descent_mps post_error_mm cup_error_mm center_error_mm correction_mm "
            "slip_mm max_descent_mps descent_mps placement_gap_samples impact_mps peak_tilt_deg "
            "duration_s reach_min_mm wrist_Nm effort_peak duty_ratio tip_mm button_N rinse flow")
    return dict(id=r["id"],seed=r["seed"],mode=r["mode"],task=c["task"],outcome=r["outcome"],
                events=" ".join(r["events"]),retries=r["retries"],mass=c.get("mass"),depth=c.get("depth"),
                corner_min=min(m.get("corners",[None])),brush_N=max(m.get("brush_peak_N",[None])),
                worse_face=min(m.get("wash",[None])),placement_mm=max(m.get("placement_max_mm",[None])),
                **{k:m.get(k) for k in fields.split()})


def plots(g):
    fig,axes=plt.subplots(2,2,figsize=(11.8,8.5))
    fig.subplots_adjust(left=.084,right=.97,top=.87,bottom=.083,hspace=.45,wspace=.26)
    fig.suptitle("Kitchen performance    /    Keep the entire motion in the score",fontsize=16,weight="bold",y=.974)
    a,b,c,d=axes.flat
    for j,(value,rows) in enumerate(section(g["padslow"],"approach")):
        a.scatter([1000*r["metrics"]["approach_mps"] for r in rows],
                  [100*r["metrics"]["area"] for r in rows],label=f"Pilot · {value:.1f} s",
                  alpha=.66,color=COLORS[j+1],s=18)
    rows=g["padcheck"]
    a.scatter([1000*r["metrics"]["approach_mps"] for r in rows],
              [100*r["metrics"]["area"] for r in rows],label="Held · 1.7 s",s=9,color=COLORS[0],alpha=.38)
    a.axvline(120,ls="--",c="#505964")
    a.set(title="A    Countertop approach",xlabel="Peak downward speed (mm/s)",ylabel="Total loaded coverage (%)")
    a.legend(loc="best",fontsize=8,frameon=False)
    for j,(k,label) in enumerate(((False,"Original"),(True,"Retimed"))):
        rows=[r for r in g["softretry"] if bool(r["initial"].get("descent"))==k]
        levels=[1000*max(r["metrics"]["descent"][p] for r in rows) for p in PHASES]
        b.bar(np.arange(6)+(.18 if j else -.18),levels,.36,label=label,color=COLORS[1-j])
    b.axhline(120,ls="--",c="#505964")
    b.set(title="B    Dishwasher, maximum by stage",ylabel="Downward speed (mm/s)",
          xticks=range(6),xticklabels=["Open","Pull","Move\nplate","Push","Close","Transit"],ylim=(0,200))
    b.legend(ncol=2,frameon=False,fontsize=8)
    for j,key in enumerate(("loadcheck","unloadcheck")):
        for i,(_,rows) in enumerate(section(g[key],"mass")):
            x=sorted(r["metrics"]["placement_max_mm"][0] for r in rows)
            c.plot(np.linspace(0,100,len(x)),x,color=COLORS[j],lw=2,ls="--" if i else "-",
                   label=f"{HELD[key]}  {int(rows[0]['initial']['mass']*1000)} g")
    c.axhline(15,ls="--",c="#505964")
    c.set(title="C    Placement after withdrawal",xlabel="Percentile of 150 trials per curve",ylabel="Peak |x error| (mm)",ylim=(-.2,16))
    c.legend(loc="upper left",ncol=2,frameon=False,fontsize=8)
    for j,(name,label) in enumerate([("washcheck","Initial"),("washview","Fresh camera test")]):
        rows=g[name]
        d.scatter([100*min(r["metrics"]["wash"]) for r in rows],
                  [max(r["metrics"]["brush_peak_N"]) for r in rows],
                  s=11,alpha=.45,color=COLORS[j],label=label)
    d.axhline(15,ls="--",c="#505964")
    d.set(title="D    Brush impact at integration rate",xlabel="Worse face with 20 mm loaded travel (%)",ylabel="Peak normal force (N)")
    d.legend(loc="lower right",fontsize=8,frameon=False)
    for ax in axes.flat:
        ax.grid(axis="y",alpha=.18)
    save(fig,"kitchen")


def counter(g):
    text=["## Countertop pressure and the open-hand approach","",
        "The camera fits the surface, post and cup and vetoes extra obstacles.",
        "A segmented pad is picked up, moved against a 610 or 660 mm deep",
        "strip and parked. The five pilots per mode cleared the original",
        "gates. The first 100 starts per mode omitted the approach speed gate.",
        "They remain Counter v1. Rescoring new runs from the pilot starts",
        "with a 120 mm/s descent limit exposes a violation in the first",
        "second. Extending that reach by 0.7 s removed all 15 violations.","",
        "| Descent s | Pass | Fastest approach mm/s | Fastest later mm/s | Minimum area |",
        "|---:|---:|---:|---:|---:|"]
    for seconds,rows in section(g["padslow"],"approach"):
        text.append(f"| {seconds} | {score(rows)} | {high(rows,'approach_mps')*1000:.1f} | "
                    f"{high(rows,'work_descent_mps')*1000:.1f} | {low(rows,'area'):.2%} |")
    text+=["","Counter 1.7 s uses new starts. Report minima across all modes by",
           "depth. Loaded cells require travel under pressure in the 7–13 N",
           "band. Edges and corners retain the F5 definitions. Cup clearance",
           "uses the smaller of backing and arm distances.","",
           "| Depth mm | M · E · A | Area | Edge | Worst corner | In band | Cup clearance mm | Cup motion mm | Parking mm |",
           "|---:|---|---:|---:|---:|---:|---:|---:|---:|"]
    for depth,rows in section(g["padcheck"],"depth"):
        text.append(f"| {int(1000*depth)} | {all_modes(rows)} | {low(rows,'area'):.2%} | {low(rows,'edge'):.2%} | "
                    f"{low(rows,'corners'):.2%} | {low(rows,'pressure_band'):.2%} | "
                    f"{min(low(rows,'arm_gap_mm'),low(rows,'pad_gap_mm')):.2f} | {high(rows,'mug_mm'):.3f} | {high(rows,'park_mm'):.2f} |")
    rows=g["padcheck"]
    text+=["",f"The worst peak over the five-sample averaging window was {high(rows,'force_max_N'):.2f} N.",
           f"Maximum approach speed {high(rows,'approach_mps')*1000:.2f} mm/s, subsequent",
           f"descent {high(rows,'work_descent_mps')*1000:.2f} mm/s. The highest estimated",
           f"cup center error in A was {high([r for r in rows if r['mode']=='A'],'cup_error_mm'):.2f} mm.",
           "One lost frame recovered. Two lost views, extra clutter, an unsuitable",
           "cup position or missing post support prevented motion. See the",
           "[regenerated depth pair](kitchen-views.json). No liquid, food,",
           "soil transfer or measured cleanliness. Force is a surface-load proxy.",""]
    return text


def appliance(g):
    labels=["## One disc per closed-to-closed cycle","",
        "Use the [manual handle sleeves, single protected lane and V tray](../design/appliance.md).",
        "The gripper opens the door, pulls the basket, transfers a free disc,",
        "returns the basket and closes the door. The A controller checks six",
        "poses with the station camera. The 36 static observations and 24",
        "integrated pilot cycles passed. Static arrangements only exercise",
        "the estimator. They never contribute a successful cycle.","",
        "The original softdish dispatch stopped on a software error. See",
        "[interrupted records](runs/softdish.0000.jsonl). All sixteen cases",
        "ran on the corrected revision. Unchanged fast paths failed the new",
        "descent gate. The remaining 12 retimed motions passed. Maxima below",
        "are measured across both lifts on those 16 trials, in mm/s.","",
        "| Timing | Open | Pull | Transfer | Push | Close | Transit |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for key in (False,True):
        rows=[r for r in g["softretry"] if bool(r["initial"].get("descent"))==key]
        values=[1000*max(r["metrics"]["descent"][p] for r in rows) for p in PHASES]
        labels.append("| "+("Retimed" if key else "Original")+" | "+" | ".join(f"{v:.2f}" for v in values)+" |")
    labels+=["","Worst cases across modes for each direction and nominal wet mass.",
        "Placement is the maximum absolute x/y/z excursion over the last 0.25 s",
        "of the transfer. Impact and descent are measured independently.",
        "Gaps count unseated 5 ms samples in that window.","",
        "| Move | g | M · E · A | Placement mm | Gaps | Impact mm/s | Down mm/s | Slip mm | A center error mm | Time s |",
        "|---|---:|---|---|---:|---:|---:|---:|---:|---:|"]
    for key in ("loadcheck","unloadcheck"):
        for mass,rows in section(g[key],"mass"):
            offsets=np.max([r["metrics"]["placement_max_mm"] for r in rows],axis=0)
            place=" / ".join(f"{v:.2f}" for v in offsets)
            gaps=sum(r["metrics"]["placement_gap_samples"] for r in rows)
            camera=high([r for r in rows if r["mode"]=="A"],"center_error_mm")
            labels.append(f"| {HELD[key]} | {mass*1000:.0f} | {all_modes(rows)} | {place} | {gaps} | "
                          f"{high(rows,'impact_mps')*1000:.1f} | {high(rows,'max_descent_mps')*1000:.1f} | "
                          f"{high(rows,'slip_mm'):.2f} | {camera:.2f} | {high(rows,'duration_s'):.1f} |")
    for key in ("loadcheck","unloadcheck"):
        for r in g[key]:
            if r["retries"]:
                failed=[(k,v["faults"]) for k,v in r["metrics"]["checks"].items() if v["faults"]]
                labels+=["",f"{r['id']} took another frame after "+", ".join(k+" ("+", ".join(v)+")" for k,v in failed)+
                         ". The second reading passed before the next motion."]
    labels+=["","Both 220 and 240 mm discs start upright. No test here covers a",
             "bowl, glass, sharp utensil, another dishwasher, a preloaded rack",
             "or a wet household object with measured friction. The camera",
             "verification is specific to calibrated objects and known trays.",""]
    return labels


def sink(g):
    out=["## Sink contact and valve control","",
        "A plate starts in a V support. The gripper lifts it through two",
        "brush strokes, moves it into the spray region and seats it in a",
        "second support. Another hand operates a normally closed valve.",
        "The brush percentage measures swept distance under qualifying",
        "contact. Rinse measures geometric exposure while the valve is open.",
        "Water, bristle wear and soil removal are unvalidated.","",
        "| Version | g | M · E · A | Minimum wash | Minimum rinse | Brush peak N | Button N | Max duty ratio | Seat gaps |",
        "|---|---:|---|---:|---:|---:|---:|---:|---:|"]
    for label,key in [("Initial","washcheck"),("Overlay isolated","washview"),("Light pilot","washlight")]:
        for mass,rows in section(g[key],"mass"):
            gaps=sum(r["metrics"]["placement_gap_samples"] for r in rows)
            out.append(f"| {label} | {mass*1000:.0f} | {all_modes(rows)} | {low(rows,'wash'):.2%} | "
                       f"{low(rows,'rinse'):.2%} | {high(rows,'brush_peak_N'):.3f} | "
                       f"{high(rows,'button_N'):.2f} | {high(rows,'duty_ratio'):.3f} | {gaps} |")
    out+=["","The first 18 pilots passed. In the dedicated fault group, one lost",
        "image recovered, two lost images and a full destination inhibited",
        "the start, and missing valve contact stopped motion. The same",
        "decisions held for the light pilot. None of the stops is a completed",
        "chore. [Continuous sources](clips.json) retain the valve stop.","",
        "The first recorded washcheck median had a different endpoint image",
        "digest. A graphics-only spray volume was visible to depth rays in",
        "the unfilmed run. All scalar scores agreed. Isolating the volume",
        "from both sensor paths restored exact agreement on the two paired",
        "[recording controls](kitchen-views.json). Wash v2 uses the corrected",
        "observation with fresh seeds. The overload occurs in E as well as A.",
        "M had known state, the same geometry and a lower peak.","",
        "### Why change the moving mass?","",
        "On 38017 E, the highest sampled 5 ms reading was 9.71 N. The integration",
        "loop measured 16.82 N, spending 2 ms above the 15 N limit. A time",
        "average would also miss the overload. The six-way comparison below",
        "uses identical starts, reporting worst front peaks in N over all",
        "three modes at both step sizes. Force duration, impulse, coverage",
        "and handoff measurements are in the [shock records](runs/washshock.0000.jsonl).","",
        "| Change | 1 ms | 0.5 ms | 5 ms mean peak N | Peak over-limit ms | Minimum wash | Longest cycle s | Pass |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    levels=("Control","75% spring","80 mm/s","46% moving mass","9 ms contact","46% mass + 75% spring")
    for i,rows in section(g["washshock"],"option"):
        peaks=[max(r["metrics"]["brush_peak_N"][0] for r in rows if r["initial"]["dt"]==h) for h in (.001,.0005)]
        out.append(f"| {levels[i]} | {peaks[0]:.3f} | {peaks[1]:.3f} | {high(rows,'brush_window_N'):.2f} | "
                   f"{high(rows,'brush_hot_ms'):.1f} | {low(rows,'wash'):.2%} | {high(rows,'duration_s'):.2f} | {score(rows)} |")
    out+=["","Changing spring rate alone left the peak unchanged. Reducing",
          "moving mass to 51.06 g preserved the cycle time and contact model.",
          "On six selected starts, three modes, the peak stayed at or below",
          "11.743 N. The 9 ms contact alternative tests a numerical assumption",
          "that would need physical indentation data. Require fresh starts, a",
          "weighed wet assembly and sufficient clearance during rinsing.",""]
    return out


def main():
    g=groups(" ".join(HELD)+" "+PILOTS)
    tests=[Group(n,t) for n,t in HELD.items()]
    write_table(E/"kitchen.csv",[publication(r) for group in tests for r in group.rows])
    style()
    plots(g)
    out=["# Kitchen trials with registered starts","",
         "A retimed approach cleared all counter, loading and unloading",
         "screens. The tightest loading example left just 0.79 mm to the",
         "15 mm longitudinal error limit during withdrawal. The second sink",
         "evaluation exposed a brief front brush overload. These are simulation",
         "results for one fixed work cell per chore. A person has installed",
         "the fixtures and staged each article. Navigation is outside scope here.","",
         "![Clearance and approach](figures/kitchen.svg)","",
         "## Paired holdouts","",
         "M uses accurate state and reference tracking, E adds motor and",
         "communication errors, A uses simulated depth and local feedback.",
         "Each row has 100 new physical draws in each of the three modes.",
         "The two counter rows have different gates. The two wash rows",
         "differ in what is visible to the camera. Keep them separate.","",
         *summary(tests),*failure_list(tests),"",
         "See [1,800 compact holdout rows](kitchen.csv), [protocol](../paper/experiments.md)",
         "and [edit decisions](../video/edit.md). No performance estimate",
         "pools pilot, fault, retimed or repeated recordings. All M, E and",
         "A triplets share a start. A new observation counts as a retry.","",
         *counter(g),*appliance(g),*sink(g),
         "## Pilot dispatches and reproduction","",
         f"The first dishwasher dispatch retained {len(list(records(batch='softdish')))} interruptions.",
         "The [failed input](configs/softdish.json) and softretry have identical",
         "case lists. No censored completed runs. The controls, holdouts and",
         "recordings below retain their own revisions. Run after sourcing",
         "`scripts/env.sh`. The example replays a brush overload.","",
         "```sh",g["washview"][117]["replay"],"python -m scripts.kitchen_report","```","",
         *sources(g)]
    (E/"kitchen.md").write_text("\n".join(out)+"\n")


if __name__=="__main__":
    with Budget().reserve(20_000_000):
        main()
