"""Regenerate the same-hand regressions from all eligible rigid trials."""
from collections import defaultdict
import numpy as np

from robot.run import exact_case
from robot.storage import Budget
from scripts.cloth_report import groups,sources,write_table,E,plt,save,style,COLORS

INPUTS="nosedrive meshdrive pairdrive nosewidth"
LABELS={"box":"Flat box","flat_mesh":"Flat mesh","round":"R8 mesh","flat_pair":"Flat pair",
        "round_pair":"R8 pair","round_pair72":"R8, 72 mm","round_pair44":"R8, 44 mm","round_pair20":"R8, 20 mm"}
TASKS={"tickseat":"Stick","levelseat":"Mop flat","bevelseat":"Mop bevel","padcheck":"Pad",
       "loadcheck":"Load","unloadcheck":"Unload","washcheck":"Wash"}


def label(r):
    c=r["initial"]
    return c["shoe"]+(str(round(c["shoe_span"]*1000)) if "shoe_span" in c else "")


def matched(batches):
    by=defaultdict(list)
    for name,rows in batches.items():
        if name!="meshdrive":
            for r in rows:
                by[label(r)].append(r)
    assert set(by)==set(LABELS)
    def signature(r):
        c=exact_case(r)
        for k in ("shoe","shoe_span","contact_record"):
            c.pop(k,None)
        return c
    assert len(by["box"])==45
    for part,g in by.items():
        assert list(map(signature,by["box"]))==list(map(signature,g)),part
    shaft={s:[r for r in rows if r["initial"]["origin_batch"]=="tickseat" and r["mode"]=="M"]
           for s,rows in by.items()}
    for k in ("box","flat_mesh","round"):
        for j,r in enumerate(x for x in batches["meshdrive"] if label(x)==k):
            a=shaft[k][j]
            assert signature(r)==signature(a) and r["assets_sha256"]==a["assets_sha256"]
            assert r["events"]==a["events"] and r["metrics"]["slip_mm"]==a["metrics"]["slip_mm"]
            shaft[k][j]=r
    assert all(len(rows)==3 for rows in shaft.values())
    return by,shaft


def features(r):
    c,m=r["initial"],r["metrics"]
    shaft=m.get("shaft",{})
    def agg(k,fun=np.mean):
        return fun(shaft[k]) if shaft else None
    fields="slip_mm wheel_slip_mm tip_mm duty_ratio wrist_Nm early_fast_mm probe_contacts contact grip_ratio"
    return dict(id=r["id"],seed=r["seed"],mode=r["mode"],source=c["origin_batch"],case=c["origin_case"],
                geometry=label(r),span=round(1000*c.get("shoe_span",.104)),outcome=r["outcome"],retries=r["retries"],
                first_s=min(r.get("event_s",{}).values(),default=None),flags=" ".join(r["events"]),
                shaft_span_mm=agg("span_mm"),points=agg("mean_points"),multi=agg("multi_fraction"),
                per_pad_N=agg("load_N"),nose_N=agg("end_N"),peak_N=agg("peak_N",max),shaft_drift_mm=shaft.get("drift_mm"),
                **{k:m.get(k) for k in fields.split()})


def plot(by,shaft):
    labels=list(LABELS)
    names=list(LABELS.values())
    fig,(a,b)=plt.subplots(1,2,figsize=(12.6,5.9))
    fig.subplots_adjust(left=.113,right=.964,bottom=.19,top=.78,wspace=.38)
    fig.text(.02,.93,"What the grip can hold",fontsize=19,weight="bold")
    fig.text(.02,.866,"MuJoCo   /   same 45 task inputs per pad   /   stick contact diagnostics on three known-state runs")
    y=np.arange(len(labels))
    for i,k in enumerate(labels):
        f=[features(r) for r in shaft[k]]
        s=np.array([x["shaft_span_mm"] for x in f])
        a.barh(i,np.mean(s),.58,color="#b2d8d1")
        a.text(3,i,f"{np.mean(s):.0f} mm",va="center",size=9)
    a.set(yticks=y,yticklabels=names,ylim=(len(labels)-.5,-.5),xlim=(0,118),xlabel="Mean loaded tube span per pad (mm)",
          title="Support at departure")
    top=a.twiny()
    for i,k in enumerate(labels):
        f=[features(r) for r in shaft[k]]
        top.scatter([r["slip_mm"] for r in f],i+np.array([-.12,0.,.12]),color=COLORS[1],s=20)
    top.set(xscale="log",xlim=(.7,200.),xlabel="Peak stroke slip (mm, log scale)")
    top.xaxis.label.set_color(COLORS[1])
    top.tick_params(axis="x",colors=COLORS[1])
    top.set_xticks([1,3,10,30,100],["1","3","10","30","100"])
    top.minorticks_off()
    top.axvline(10,ls="--",c=COLORS[1],lw=.9)
    a.set_title("")
    a.grid(axis="x",alpha=.19)
    scores=[]
    for k in labels:
        cells=[]
        for task in TASKS:
            subset=[r for r in by[k] if r["initial"]["origin_batch"]==task]
            cells.append((sum(not r["events"] for r in subset),len(subset)))
        scores.append(cells)
    for i,row in enumerate(scores):
        for j,(n,total) in enumerate(row):
            shade="#deefe9" if n==total else "#f9e6d5" if n>0 else "#efc3b3"
            b.add_patch(plt.Rectangle((j-.48,i-.48),.96,.96,color=shade))
            b.text(j,i,f"{n}/{total}",va="center",ha="center")
    b.set(yticks=y,yticklabels=names,ylim=(len(labels)-.5,-.5),xlim=(-.5,len(TASKS)-.5),
          title="Completed routes   /   M, E and A",xticks=range(len(TASKS)))
    b.set_xticklabels(list(TASKS.values()),rotation=33,ha="right")
    b.tick_params(length=0)
    fig.text(.025,.031,"Dots show the three full-stroke peaks. Dashed line marks the stick slip limit. Dimensions in the rows refer to axial length. Other pads span 104 mm.",size=9)
    save(fig,"patch")


def text(g,by,shaft):
    out=["# What changes when a hand gets narrower?","",
         "F25a, c and d. Rigid tool and dish regressions on both arms.",
         "The full-width R8 nose on two analytical contact shapes cleared",
         "all 45 matched development cases. Reducing the width cost sink",
         "retention. Changing only how we represent the collision face also",
         "changed the result. Keep the 104 mm contact span for now.","",
         "![Support and peak slip by pad and task](figures/patch.svg)","",
         "## Matched screens","",
         "For each route use its original stops, wrist, trajectory and parking",
         "or placement criteria. First two starts of each group and additional",
         "31098 for the stick. Each geometry repeats M, E and A. These are",
         "development starts chosen for coverage and regression detection.",
         "The earlier trigger interlock, original basin and brush rail are",
         "retained as controls. Full-width rows are 104 mm. Cases with",
         "aborts and retries remain in the denominators.","",
         "| Skin | "+" | ".join(TASKS.values())+" | All | Retries |",
         "|---|"+"---:|"*(len(TASKS)+2)]
    def count(a):
        return f"{sum(not r['events'] for r in a)}/{len(a)}"
    for key,name in LABELS.items():
        rows=by[key]
        out.append(f"| {name} | "+" | ".join(count([r for r in rows if r["initial"]["origin_batch"]==key])
                    for key in TASKS)+f" | {count(rows)} | {sum(r['retries'] for r in rows)} |")
    out+=["","The paired shapes use a 50 mm flat box and a cylinder or short",
          "end box. The mesh sets inertia and appearance. Only the two",
          "primitives respond to contact. The identical outer skin at the",
          "joint can produce redundant contacts. For the shorter R8 geometry",
          "each pad remains 65 g while its inertia tensor changes. Matching",
          "that mass on a narrow part could require ballast. The 38 mm stem",
          "has its own collision identity. A stem strike still fails.","",
          "## The contact representation matters","",
          "Three M stick controls, seeds 31000, 31001 and 31098. During the",
          "first two seconds after departure include contacts above 0.05 N at",
          "200 Hz. Points, span and normal load are per-pad means over four",
          "jaws, samples and starts. The peak is the largest sampled summed",
          "force on one pad. Slip is over the full transport. Forces exclude",
          "the spring trigger. The flat and round mesh-only controls produced",
          "a single loaded tube point per side. They lost the shaft despite",
          "similar mean normal forces. Repeating those controls for logging",
          "preserved all three event lists and slip numbers per geometry.","",
          "| Skin | Points | Span mm | Multi | Mean N | Tip N | Peak N | Initial drift mm | Slip range mm |",
          "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for k,name in LABELS.items():
        d=[features(r) for r in shaft[k]]
        a=lambda key,fun=np.mean:fun([x[key] for x in d])
        out.append(f"| {name} | {a('points'):.2f} | {a('shaft_span_mm'):.2f} | {a('multi'):.1%} | "
                   f"{a('per_pad_N'):.2f} | {a('nose_N'):.2f} | {a('peak_N',max):.2f} | {a('shaft_drift_mm',max):.2f} | "
                   f"{a('slip_mm',min):.2f}–{a('slip_mm',max):.2f} |")
    out+=["","## First loss of grip","",
          "Roll-up by geometry and route. The onset column gives the earliest",
          "recorded event across failed attempts in each group. Some checks",
          "are made only at the end. An aborted cycle can lack a slip estimate.",
          "Worst metrics are over available observations, including failures.",
          "See [all measured rows](patch.csv) for individual cases and retries.","",
          "| Skin | Route | Failed | Earliest event s | Worst slip mm | Worst duty ratio |",
          "|---|---|---:|---|---:|---:|"]
    for k,name in LABELS.items():
        for task,label_ in TASKS.items():
            rows=[r for r in by[k] if r["initial"]["origin_batch"]==task]
            failed=[r for r in rows if r["events"]]
            if not failed:
                continue
            onsets=[(t,e) for r in failed for e,t in r.get("event_s",{}).items()]
            when="unavailable" if not onsets else f"{min(onsets)[1]} {min(onsets)[0]:.3f}"
            def worst(key):
                values=[r["metrics"][key] for r in rows if r["metrics"].get(key) is not None]
                return f"{max(values):.3f}" if values else "unobserved"
            out.append(f"| {name} | {label_} | {len(failed)} | {when} | {worst('slip_mm')} | {worst('duty_ratio')} |")
    out+=["","## Decision and disproof","",
          "Retain a wide, cleanable grip while testing a passive rounded nose",
          "against cloth. The acceleration, sliding loss and pad friction remain",
          "assumed. Separate food and floor covers, stationary contacts and",
          "real pressure distribution require measurement. The dishwasher has",
          "manual fittings and the mop and stick use a surveyed passive rail.",
          "The width exercise preserves the span of both opposed jaws.",
          "A narrow cloth roller mounted on a wide stem has different geometry",
          "and needs its own tool and release tests.","",
          "Before choosing a drive, press two offcuts of the proposed face",
          "against an unpowered handle at known diameter and preload. Use",
          "a removable imprint layer for the span test only. Remove it for",
          "measuring axial and torsional slip. Compare against the simulated",
          "load and drift. Test a plastic disc over a tray separately, first",
          "dry and later with the intended wet skin. Any repeated early release",
          "blocks transfer. See [mechanical comparison](../design/gripper.md).","",
          "Rebuild with `python -m scripts.patch_report`. Source configurations,",
          "attempts, replay commands and all original outcomes follow.",""]
    return "\n".join(out+sources(g))+"\n"


def main():
    batches=groups(INPUTS)
    by,shaft=matched(batches)
    style()
    plot(by,shaft)
    write_table(E/"patch.csv",[features(r) for rows in batches.values() for r in rows])
    (E/"patch.md").write_text(text(batches,by,shaft))


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        main()
