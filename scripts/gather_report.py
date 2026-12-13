"""F36r. Contact before lift, drive reserve and placement on a free edge."""
from functools import lru_cache

import numpy as np
from robot import fold_gather,fold_path
from robot.storage import Budget
from scripts import hands_report,gather_trials
from scripts.cloth_report import E,groups,write_table,style,plt,save,COLORS,device_report,sources

INPUTS="twohands gatheredge"


def observed(r):
    c,m=r["initial"],r["metrics"]
    x,faces=hands_report.observe(r)
    assert x["mode"]=="M" and not (r["retries"] or r["interventions"])
    assert x["width"]==36 and x["nx"]==25 and x["ny"]==33
    assert bool(x["face_hits"])==("face_into_hand" in r["events"])
    assert ("dwell" in r["events"])==(x["hold"]<.9)
    assert ("lost_fold" in r["events"])==(x["carry"]<.9 or max(m["longest_gap_ms"])>=60.)
    assert ("slide" in r["events"])==(not x["patch_min"] or x["slide_mm"]>12.)
    assert x["useful_alignment"]==(x["fold_mm"]<=15 and x["p90_mm"]<=30 and x["stationary_mm"]<=15)
    shafts=[]
    for j,h in enumerate(m.get("jaw_drive",[])):
        assert abs(h["slider_mm_s"]-m["peak_pair_mm_s"][j])<5.e-6
        for k,limit in hands_report.LIMITS.items():
            if k not in ("slider_mm_s","speed_mm_s"):
                assert h[k]<=limit
        shafts.append(h["speed_mm_s"])
    speed=max(x["slide_peak_mm_s"],*shafts) if shafts else x["slide_peak_mm_s"]
    assert ("jaw_speed" in r["events"])==(speed>40.)
    assert ("slider_speed" in r["events"])==(bool(shafts) and x["slide_peak_mm_s"]>40.)
    x.update(command_mm_s=round(1000*c["series"]["speed"]) if shafts else None,
             shaft_mm_s=max(shafts) if shafts else None,clock=c.get("jaw_wire","local"),
             peak_mm_s=speed,reserve=speed<=36.,ridge_mm=m["ridge_mm"],
             signed_x_mm=m["near_edge_mm"][0]-m["far_end_mm"][0],
             near_x_mm=m["near_edge_mm"][0],far_x_mm=m["far_end_mm"][0],
             qualified=bool(shafts) and x["passed"] and speed<=36. and x["useful_alignment"])
    snapshots=[]
    if c.get("gather_probe"):
        for t,d in zip(fold_gather.TIMES,m["gather"],strict=True):
            assert t==d["centisecond"] and len(d["pairs"])==2
            for j,p in enumerate(d["pairs"]):
                snapshots.append(dict(id=r["id"],case=r["case"],time_s=t/100.,hand=j,**p))
                assert 0.<=p["contact_fraction"]<=1. and p["min_N"]<=p["mean_N"]
                if t==160 and j==1:
                    # Existing cutaway rounds both second-hand tips to 0.01 mm.
                    assert abs(x["gap1600_mm"]-p["gap_mm"])<=.010001
                if t in (160,187,240):
                    for k in ("gap_mm","points","ridge_mm","edge_rise_mm","min_N","contact_fraction"):
                        x[f"h{j}_{t}_{k}"]=p[k]
    return x,faces,snapshots


def match(r,b):
    old=b["metrics"]
    m=r["metrics"]
    assert set(old)<=set(m)
    diff=[k for k,v in old.items() if v!=m[k]]
    return dict(id=r["id"],prior=b["id"],same_assets=r["assets_sha256"]==b["assets_sha256"],
                same_code=r["code_sha256"]==b["code_sha256"],same_result=r["outcome"]==b["outcome"],
                same_events=r["events"]==b["events"],same_state=m["state_sha256"]==old["state_sha256"],
                common=len(old),different=len(diff),metrics=" ".join(sorted(diff)),
                delta_median_mm=round(m["fold_mm"]-old["fold_mm"],6),
                delta_speed_mm_s=round(max(m["peak_pair_mm_s"])-max(old["peak_pair_mm_s"]),6))


@lru_cache(maxsize=1)
def control():
    return fold_path.check(next(gather_trials.edges()))


def results(g):
    trials=[]
    audit=[]
    timeline=[]
    pairs=[]
    for r,c in zip(g["gatheredge"],gather_trials.edges(),strict=True):
        assert r["initial"]==c
        z,face,p=observed(r)
        for k,v in control().items():
            np.testing.assert_allclose(r["metrics"]["reference"][k],v,rtol=0.,atol=1.e-6)
        trials.append(z)
        audit.extend(face)
        timeline.extend(p)
        if r["case"]<3:
            b=g["twohands"][r["case"]]
            assert c==dict(b["initial"],gather_probe=True)
            pairs.append(match(r,b))
    assert len(trials)==21 and len(audit)==84 and len(timeline)==462 and len(pairs)==3
    assert all(x["same_assets"] and x["same_events"] and x["same_result"] for x in pairs)
    assert [p["same_state"] for p in pairs]==[True,False,False]
    assert not any(x["qualified"] for x in trials)
    return trials,timeline,audit,pairs


def plot(g):
    z,t,_,_=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.2,5.4),gridspec_kw=dict(width_ratios=(1.08,1.)))
    fig.subplots_adjust(left=.074,right=.975,top=.77,bottom=.212,wspace=.24)
    fig.text(.024,.93,"Similar closing times lead to different lifts on a free edge",fontsize=16.,weight="bold")
    fig.text(.024,.866,"Free edge on a continuous table    /    36 mm opening    /    44 mm end    /    10 mm cloth mesh    /    48 kHz",fontsize=9.5,color="#435d6d")
    for ix,label,color,ls,mark in ((0,"Guide",2,"-","o"),(3,"Staged M1 · 18",1,"--","s"),(13,"Early M1 · 18",0,"-","o")):
        rows=[r for r in t if r["case"]==ix and r["hand"]==0]
        a.plot([p["time_s"] for p in rows],[p["gap_mm"] for p in rows],
               color=COLORS[color],ls=ls,marker=mark,ms=4,lw=1.5,label=label,mfc="white")
    a.axvline(1.87,ls=":",c="#78868b",lw=1.25)
    a.text(1.895,13.,"Lift starts",size=8,color="#4b606e")
    a.set(xlabel="Time (s)",ylabel="First hand gap (mm)",ylim=(-.2,26.),xlim=(1.16,2.45))
    a.legend(loc="upper right",frameon=False,fontsize=8.5)
    b.axvline(36.,ls="--",c="#657985",lw=1.2)
    b.axvspan(36.,41.,color="#f3ebe6")
    b.text(35.7,42.,"36 mm/s reserve",rotation=90,ha="right",size=8.1,color="#506376",va="center")
    for family,color,token in (("staged",1,"s"),("early",0,"o")):
        for j,row in enumerate(x for x in z if x["spring"]==family):
            b.plot(row["peak_mm_s"],row["lift_mm"],marker=token,c=COLORS[color],ms=6,ls="",
                   mfc=COLORS[color] if row["passed"] else "white",mew=1.2,
                   label=family.title() if not j else None)
    b.text(34.55,65.,"18 mm/s",ha="center",size=8.7,color=COLORS[0])
    b.text(30.,9.,"All five rates",ha="center",size=8.3,color=COLORS[1])
    b.set(xlabel="Peak shaft or slide speed (mm/s)",ylabel="Smaller held lift (mm)",xlim=(28.,41.),ylim=(-6,82.))
    b.legend(loc="center left",frameon=False,fontsize=8.8)
    fig.text(.025,.047,"Right   /   Motors can overlap. Open marks indicate failures. At 15, 21 and 27 mm/s one Early motor passes and the other fails. The bus also changes.",fontsize=9,color="#425c6c")
    save(fig,"gatheredge")


def report(g):
    z,t,faces,pairs=results(g)
    lines=["# F36r · carrying the loose edge","",
        "![Finger gap and actual held height against speed](figures/gatheredge.svg)","",
        "**Six original passes in 21 attempts. No powered transfer clears",
        "the tighter target.** All ten Staged starts lose the grip.",
        "All ten Early starts lift the cloth. Each of these ten still",
        "misses 15 mm median alignment. Only at 18 mm/s do both Early",
        "drives also pass the original tests within the 36 mm/s reserve.",
        "Keep these two grasps to investigate placement.","",
        "## Timing of the grip","",
        "Start with a single flat 240 × 320 mm proxy and a free edge on",
        "a continuous table. The 155 mm palms have 44 mm wide stepped",
        "ends, 208 mm between contact centers. The solver uses a 10 mm",
        "mesh, order two contact quadrature and 48 kHz integration.",
        "Both arms follow a checked reference with 117.33 mm reach",
        "reserve and at most 71.53% of modeled joint rate. No captured",
        "nodes, raised edge, fixtures, retries or interventions. M has",
        "scene state. The guided wrists do not establish control accuracy.",
        "The two clocks differ. Staged uses local updates. Early includes",
        "the three-bus jaw schedule. Do not isolate a spring effect until",
        "the registered F42c cross is complete.","",
        "For M1 at 18 mm/s, all four pads first reach 0.05 N at 1.500",
        "and 1.498 s respectively. At 1.60 s both local ridges on the",
        "first hand are about 3.9 mm high. Just before lifting at 1.87 s",
        "their gaps are 3.66 and 3.48 mm. By 2.40 s Staged carries",
        "no load. Early has at least 3.25 N over the last 50 ms at",
        "that hand and raises the median local hem by 24.85 mm.",
        "Initial contact timing alone cannot explain the lift.","",
        "| Drive | Cap (mm/s) | First contact, all (s) | Min lift (mm) | Peak speed (mm/s) | Median / p90 pairing (mm) | Placed edge ΔX (mm) | Result |",
        "|---|---:|---:|---:|---:|---:|---:|---|"]
    for x in z:
        cap=x["command_mm_s"] or "—"
        label=(x["spring"].title()+" "+x["motor"]) if x["spring"] else "Guide"
        outcome="Pass" if x["passed"] else "Grip lost" if x["hold"]<.9 else " + ".join(
            label for label,flag in (("Speed",x["peak_mm_s"]>40.),("Face",x["face_hits"])) if flag)
        assert outcome
        delta=f'{x["signed_x_mm"]:.2f}' if x["carry"]>=.90 else "—"
        lines.append(f'| {label} | {cap} | {x["first_all_s"]:.3f} | {x["lift_mm"]:.2f} | {x["peak_mm_s"]:.2f} | '
                     f'{x["fold_mm"]:.2f} / {x["p90_mm"]:.2f} | {delta} | {outcome} |')
    lines+=["","ΔX is the difference of the two mean hem X positions. A",
        "positive value means the transported edge has gone past the",
        "stationary one. At 18 mm/s Early, the two errors are +30.20",
        "and +28.34 mm. Final ridges reach 23.73 and 22.83 mm.",
        "F42b shortens the stroke while keeping the lift and release.",
        "The tighter test requires an original pass, median ≤15 mm,",
        "p90 ≤30 mm and stationary-half movement ≤15 mm. The two",
        "powered drives must both clear these and 36 mm/s.","",
        "The guide passes geometry with 13.16 mm median, yet reaches",
        "36.29 mm/s without a motor model. Zero end loads across the",
        "powered cases and ≥101.73 mm retreat do not establish safe",
        "release. Four cases cross the 0.5 mm face threshold between",
        "8.820 and 9.015 s. Independent bounds on the first affected",
        "face exceed it in all four. Retain them as numerical failures",
        "despite the small excess. Both 24 mm/s cases exceed the",
        "original 40 mm/s carriage limit. The generic jaw speed and",
        "slider speed flags here both respond to slide motion. Separate",
        "shaft speeds and torque limits are in the data. Maximum",
        "powered RMS is 0.268 N m. The torque command can saturate.",
        "No real continuous rating or thermal operation is inferred.","",
        "## Replay limitation","",
        "Compared with [F36i](twohands.md), assets, reference inputs",
        "apart from the passive probe, outcomes and events match on",
        "all three starts. Only the guide repeats the complete trace",
        "and all common metrics. M1 changes 35 of 82 fields and M6",
        "changes 36. Median pairing changes by +0.000234 and",
        "+0.000120 mm. The code revisions differ. Preserve these",
        "failed equality checks. F42c tests logging alone on one source.","",
        "Negative held heights indicate preloaded material settling",
        "relative to its initial position. The [readings](gatherwindows.csv)",
        "use two hands at eleven times. Each band selects cloth along",
        "the hand width. Its local edge statistic includes the hem even",
        "outside the gap. Ridge height uses only points between finger",
        "centers. Count zero gives no ridge reading. The contact window",
        "uses the weaker of both forces at each step over 50 ms.",
        "The [outcomes](gatheredge.csv), [contact audit](gatherfaces.csv)",
        "and [control changes](gathercontrols.csv) are regenerated by",
        "`python -m scripts.gather_report`.","",*device_report(g["gatheredge"]),
        *sources({"gatheredge":g["gatheredge"]}),""]
    return "\n".join(lines)


TABLES=("gatheredge","gatherwindows","gatherfaces","gathercontrols")

if __name__=="__main__":
    with Budget().reserve(24_000_000):
        g=groups(INPUTS)
        for name,z in zip(TABLES,results(g),strict=True):
            write_table(E/(name+".csv"),z)
        style()
        plot(g)
        (E/"gatheredge.md").write_text(report(g))
