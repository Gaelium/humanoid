"""Close the older fixture and free-cloth records that were still running at the G-series change."""
from collections import Counter
import json

import numpy as np

from robot.ledger import ROOT
from robot.run import expand
from robot.storage import Budget
from scripts.cloth_report import E,NUMERICAL,device_report,write_table,style,save,plt,sources,groups

DESCRIPTIONS={
 "returnswitch":("F40p","Parked switch, rear offset","rail, heel, marked diameter"),
 "handlecap":("F40d","Limit closing effort on unloading","assisted appliance"),
 "shieldrack":("F40h","Shield and return clearance","assisted appliance"),
 "shoecycle":("F40n","Reinforced rigid and flexible ends","assisted appliance"),
 "shoefast":("F40n","Repeat at 16 kHz","assisted appliance"),
 "restcpu":("F26g","Rest curvature control","material reference"),
 "nosecloth":("F29","Convex pad on free layers","pickup stage"),
 "liftpatch":("F35i","Measure drift during pickup","spread stage"),
 "stepspread":("F29","Spread with stepped ends","spread stage"),
 "steprange":("F29","Span and end on two drops","spread stage"),
 "edgeplace":("F42b","Change only the release location","fold stage"),
 "creaseopen":("F42a","Placement and opening sequence","fold stage"),
 "stepfold":("F29","Round and stepped half folds","fold stage"),
 "stackpilot":("F31","Lay down on a second article","stack stage")}
INPUTS=" ".join(DESCRIPTIONS)
FIELDS=("duration_s slip_mm tip_mm wrist_Nm duty_ratio center_error_mm end_mm "
        "rmse_mm within_3mm worst_mm held_fraction peak_down_N gain_pp fold_mm "
        "p90_mm stationary_mm projection above across center_mm lower_drift_mm "
        "lower_rise_mm iou ordered useful_alignment").split()


def results(g):
    rows=[]
    for name in DESCRIPTIONS:
        items=g[name]
        settings=json.loads((ROOT/f"scenes/{name}.json").read_text())
        for r,c in zip(items,expand(settings),strict=True):
            assert r["initial"]==c and not r["interventions"] and not r["retries"]
            assert (not r["events"])==(r["outcome"]=="pass")
            p=r.get("performance",{})
            if c.get("device")=="cuda:0":
                assert p["cuda_interval_ms"]>0 and p["peak_process_mib"]>0
            m=r["metrics"]
            x=c.get("flexible",{})
            control=bool(c.get("hover"))
            claims=[c.get("gripper") or c.get("shoe",""),c.get("carry",""),x.get("support","")]
            if "zeta" in x:
                claims.append(f"damping {x['zeta']}")
            for k,unit in (("handle_cap","N"),("marked_diameter","m"),("rest_sign",""),("exit_offset","m"),
                           ("layers",""),("laydown",""),("shoe_span","m")):
                if c.get(k) is not None:
                    claims.append(f"{k} {c[k]}{unit}")
            fields={k:m.get(k) for k in FIELDS}
            assert all(not isinstance(v,(dict,list)) for v in fields.values()),(name,r["id"])
            rows.append(dict(run=r["id"],batch=name,study=DESCRIPTIONS[name][0],
                        scope=DESCRIPTIONS[name][2],task=c.get("task"),mode=r["mode"],
                        device=c.get("device","cpu"),condition=" / ".join(filter(None,claims)),
                        clock_hz=round(1./c["dt"]) if "dt" in c else None,
                        hover_control=int(control),pass_record=int(not r["events"]),
                        numerical=int(bool(NUMERICAL.intersection(r["events"]))),
                        flags=" ".join(r["events"]),replay=r["replay"],**fields))
    return rows


def active(rows,n):
    return [r for r in rows if r["batch"]==n and not r["hover_control"]]


def count(z):
    return sum(r["pass_record"] for r in z)


def panel(g,rows):
    style()
    pairs=[(n,active(rows,n)) for n in DESCRIPTIONS if n in g]
    fig=plt.figure(figsize=(12.2,8.6))
    fig.text(.067,.935,"Outcomes from experiments begun before the architecture review",size=16.6,weight="bold")
    fig.text(.068,.889,"Recorded screen outcomes    /    Different scopes and starting conditions    /    No pooled success rate",size=11.3)
    ax=fig.add_axes((.39,.158,.40,.675))
    ax.set(xlim=(0,100),ylim=(len(pairs)-.5,-.5),yticks=np.arange(len(pairs)))
    ax.set_yticklabels([DESCRIPTIONS[n][1] for n,z in pairs])
    ax.tick_params(axis="y",length=0,pad=12)
    ax.spines["left"].set_visible(False)
    ax.set_xlabel("Passed the original screen (%)")
    for j,(n,z) in enumerate(pairs):
        a=count(z)
        ax.barh(j,100,color="#e6edef",height=.54)
        ax.barh(j,100*a/len(z),color="#2c6380" if n in ("handlecap","returnswitch","shieldrack","shoecycle","shoefast")
                else "#ad582d" if n=="restcpu" else "#06776d",height=.54)
        ax.text(103,j,f"{a}/{len(z)}",weight="bold",va="center",size=10.4)
        ax.text(119,j,str(sum(r["numerical"] for r in z)),va="center",size=10.4,color="#ad582d")
    ax.text(103,-.80,"Count",size=10,weight="bold")
    ax.text(119,-.80,"Numerical",size=10,weight="bold",color="#ad582d")
    fig.text(.068,.039,"Blue uses assisted fixtures. Green uses guided cloth stages. Brown uses measured material data. One hover control is separate.",size=10.)
    save(fig,"earlier")


def frequency(g):
    """F40n. Only the integration period differs across each three-row block."""
    a=g["shoecycle"]
    b=g["shoefast"]
    assert len(a)==80 and len(b)==40
    def values(r):
        m=r["metrics"]
        flex=[q for phase in m.get("shoe_flex",{}).values() for q in phase.values()]
        assert bool(r["initial"].get("flexible"))==bool(flex)
        def maximum(k):
            return max((q[k] for q in flex),default=0.)
        return dict(edge_mm=maximum("edge_mm"),center_mm=maximum("center_mm"),
                    linear_mm=maximum("linear_mm"),normal_N=maximum("normal_N"),
                    extrapolated=int(any(q["over_1mm"] or q["over_36N"] for q in flex)),
                    bound_mm=m["rim"]["bound_mm"],spring_N=max(q["peak_N"] for q in m["jaw_drive"].values()),
                    slip_mm=m["slip_mm"],final=m["final_mm"])
    out=[]
    for i,fine in enumerate(b):
        refs=[*a[2*i:2*i+2],fine]
        assert all(r["initial"]==dict(fine["initial"],dt=1./hz) for r,hz in zip(refs,(4000,8000,16000)))
        c=fine["initial"]
        x=c.get("flexible",{})
        for j,k in ((0,1),(1,2),(0,2)):
            v,w=map(values,(refs[j],refs[k]))
            def delta(key):
                return abs(v[key]-w[key])
            end=float(np.linalg.norm(np.subtract(v["final"],w["final"])))
            travel=delta("edge_mm")
            same=set(refs[j]["events"])==set(refs[k]["events"])
            agree=(same and refs[j]["outcome"]==refs[k]["outcome"] and travel<=.025 and
                   travel<=.05*w["edge_mm"] and delta("bound_mm")<=2. and end<=2. and
                   delta("spring_N")<=1. and delta("slip_mm")<=1.)
            out.append(dict(start=c["matched_case"],support=x.get("support","rigid"),zeta=x.get("zeta"),
                     coarse=refs[j]["id"],fine=refs[k]["id"],pair=("4","8","16")[j]+"-"+("4","8","16")[k],
                     both_pass=int(all(not refs[l]["events"] for l in (j,k))),same_events=int(same),
                     delta_travel_mm=travel,delta_clear_mm=delta("bound_mm"),delta_slip_mm=delta("slip_mm"),
                     delta_final_mm=end,delta_spring_N=delta("spring_N"),agree=int(agree),
                     **{tag+"_"+name:value for tag,r in (("coarse",v),("fine",w))
                        for name,value in r.items() if name!="final"}))
    rigid={(r["start"],r["pair"]):r["agree"] for r in out if r["support"]=="rigid"}
    for r in out:
        r["rigid_agrees"]=rigid[r["start"],r["pair"]]
        r["credit"]=r["agree"]*r["rigid_agrees"]*r["both_pass"]
    return out


def agreement(g):
    z=frequency(g)
    lines=["## F40n · Refining the same assisted cycle","",
           "Forty combinations at each integration rate. The unit",
           "is an appliance start paired with one of five end variants. The",
           "eight starts repeat across variants. Compare each condition with",
           "the same motion and material parameters. See [clock pairs](end_clocks.csv).","",
           "| kHz | Same events | Slip within 1 mm | All agreement gates | Both pass | With agreement and stable rigid reference |",
           "|---|---:|---:|---:|---:|---:|"]
    for pair in ("4-8","8-16","4-16"):
        v=[r for r in z if r["pair"]==pair]
        assert len(v)==40
        lines.append(f"| {pair} | {sum(r['same_events'] for r in v)}/40 | "
                     f"{sum(r['delta_slip_mm']<=1. for r in v)}/40 | {sum(r['agree'] for r in v)}/40 | "
                     f"{sum(r['both_pass'] for r in v)}/40 | {sum(r['credit'] for r in v)}/40 |")
    stable=sum(all(r["credit"] for r in z[i:i+3]) for i in range(0,len(z),3))
    high=max(z,key=lambda r:r["delta_slip_mm"])
    extrap=sum(r["coarse_extrapolated"]+r["fine_extrapolated"] for r in z)//2
    lines.extend(["",f"Only {stable}/40 pass with agreement on all three comparisons and",
            "the corresponding rigid control. Equal totals can conceal different",
            "misses. Require the same events and outcomes, edge travel within",
            "both 0.025 mm and 5% of the finer peak, clearance and final center",
            "error changes within 2 mm, spring force within 1 N and slip within",
            "1 mm. Use the norm of changes in the three recorded absolute final",
            "offsets. Signs are unavailable. The clearance is the lower bound",
            "at the rim. The rigid control has zero end motion by construction.","",
            f"Max slip disagreement {high['delta_slip_mm']:.3f} mm on `{high['coarse']}`",
            f"and `{high['fine']}`. {extrap}/96 flexible records exceeded 36 N or 1 mm",
            "in the reduced model. These are extrapolation warnings. Avoid inferring",
            "part strength from the simulated pass count or the rigid control.",""])
    return lines


def report(g,rows):
    control,=[r for r in rows if r["hover_control"]]
    assert control["batch"]=="stackpilot" and control["pass_record"]
    lines=["# Completed development records from the earlier studies","",
           "These trials began under the [earlier protocols](../paper/experiments.md).",
           "The records were closed separately from the common-robot evaluation.",
           "Each row preserves its original pass criteria, including repeated inputs",
           "at different clocks. Keep the resulting counts separate from the G",
           "transfer test. A loaded fixture, guided stage or material check cannot",
           "establish a whole-robot capability in an unfamiliar room.","",
           "![Legacy outcomes by scope](figures/earlier.svg)","",
           "[Per-run table and replay commands](earlier.csv). Numerical flags",
           "are the shared cloth solver flags. All other failures are kept too.",
           "An event can occur alongside other events in the same attempt.","",
           "| Study | Group | Scope | Passed | Numerical | Most frequent flags |",
           "|---|---|---|---:|---:|---|"]
    for n,(ref,label,scope) in DESCRIPTIONS.items():
        z=active(rows,n)
        freq=Counter(e for r in z for e in r["flags"].split())
        reason=", ".join(f"{e} ({a})" for e,a in freq.most_common(4)) or "—"
        lines.append(f"| {ref} | `{n}` | {scope} | {count(z)}/{len(z)} | "
                     f"{sum(r['numerical'] for r in z)} | {reason} |")
    def conditions(n,k):
        return Counter((str(r["initial"].get(k)),r["outcome"]) for r in g[n])
    assert conditions("handlecap","handle_cap")=={("None","fail"):12,("28.0","fail"):6,
             ("30.0","fail"):6,("28.0","pass"):6,("30.0","pass"):6}
    assert count(active(rows,"stackpilot"))==3
    rms=[r["rmse_mm"] for r in active(rows,"restcpu")]
    lines.extend(["","## What these results change","",
           "The marked 36 mm stick with the switch 20 mm back completed all",
           "56 assisted requests, including 8 A requests. Marked diameter, heel",
           "stop and rail remain assumptions. This does not qualify the owner's",
           "tools. The unload contact failures persisted at both 28 and 30 N",
           "caps (6/12 passes each, versus 0/12 uncapped). Check handle reaction",
           "and housing clearance together before selecting the shield.","",
           "Only the two shorter negative placement offsets (12 and 28 mm)",
           "succeeded on both guided edge cases. All sixteen crease interventions",
           "failed the stationary-half motion gate. Both stepped/round half-fold",
           "examples succeeded, while spreading still lost the grip or exceeded",
           "patch motion. Only three active stacks passed from eight attempts.",
           f"The passive hover control `{control['run']}` is a separate pass.",
           "Two were leading-edge transfers, one used the middle. A near-perfect",
           "projected area does not by itself demonstrate retained contact.","",
           f"Changing the rest-angle prior gave {min(rms):.2f}–{max(rms):.2f} mm",
           "marker RMS error in this measured-data control. The three runs share",
           "the same source. Passing a comparison with a rigid reference is",
           "insufficient material validation. Keep the material measurement",
           "and manual gripper tests ahead of a powered build.",""])
    lines.extend(agreement(g))
    gpu=[r for n in g for r in g[n] if r["initial"].get("device")=="cuda:0"]
    lines.extend(device_report(gpu))
    lines.extend(["","Regenerate using `python -m scripts.earlier_report` after activating",
                  "the native environment. Rerunning a CUDA attempt requires the separate",
                  "locked environment and device access. The complete logs below include",
                  "the hover control and interrupted records.","",*sources(g)])
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        g=groups(INPUTS)
        data=results(g)
        write_table(E/"earlier.csv",data)
        write_table(E/"end_clocks.csv",frequency(g))
        panel(g,data)
        (E/"earlier.md").write_text(report(g,data))
