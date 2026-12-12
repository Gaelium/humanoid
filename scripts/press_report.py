"""Trigger order, station release and tactile window comparisons, F13i and F13k–s."""
from itertools import groupby

import numpy as np

from robot.storage import Budget
from scripts.assessment import Group,summary,failure_list
from scripts.floor_report import data,E,style,plt


def shards(name):
    return " · ".join(f"[{i+1}](runs/{p.name})" for i,p in enumerate(sorted((E/"runs").glob(name+".*.jsonl"))))


def one(name,seed,mode):
    a,=[r for r in data(name) if r["seed"]==seed and r["mode"]==mode]
    return a


def probe_rows():
    for name in ("prepress","dwellpress","switchguard","quietpress","seatguard"):
        def setting(r):
            c=r["initial"]
            return c["probe_force"],c.get("probe_s",.65)
        for (load,dwell),rows in groupby(sorted(data(name),key=setting),setting):
            rows=list(rows)
            absent=[r for r in rows if r["initial"]["button_offset"]>.08]
            present=[r for r in rows if r["initial"]["button_offset"]<=.08]
            yield dict(source=name,load=load,dwell=dwell,
                       bad=sum(bool(r["metrics"].get("decision")) for r in absent),negative=len(absent),
                       okay=sum(r["outcome"]=="pass" for r in present),positive=len(present),
                       peak=max(r["metrics"]["early_fast_mm"] for r in rows))


def report(groups):
    lines=["# F13 · two stops and a verified switch press","",
           "These trials start with open jaws at a surveyed rail. The new",
           "station also seats the rear of the head with 2 mm nominal clearance",
           "and adds 17 mm of departure travel. Counted success requires",
           "retrieval, working stroke, turn, return, placement, release and",
           "a short hands-off dwell. Results concern representative synthetic",
           "standalone tools. A station visit does not cover a room.","",
           "![Head placement and button order](figures/press.svg)","",
           *summary(groups),"","## Every incomplete cycle","",*failure_list(groups),"",
           "The first stick series uses a 1.6 N preliminary command and a",
           "2 mm gate sampled every 5 ms. The later stick series requires",
           "physical readings below 1.8 mm every millisecond during preload",
           "and following the allowed opening interval. Both also require",
           "verified compression and normal switch operation. Keep their",
           "denominators and control revisions separate.","",
           "| Route | Mode | Peak path error mm | Max park error mm | Peak slip mm | Peak wrist N m | Min tip mm | Max descent m/s | Max active duty |",
           "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for g in groups:
        for mode,rows in g.modes.items():
            # Only reached phases have these fields. An abort is still in the task count.
            def extreme(k,fn=max):
                return fn(r["metrics"][k] for r in rows if k in r["metrics"])
            lines.append(f"| {g.label} | {mode} | {extreme('path_mm'):.2f} | {extreme('park_mm'):.2f} | "
                         f"{extreme('slip_mm'):.2f} | {extreme('wrist_Nm'):.3f} | {extreme('tip_mm',min):.1f} | "
                         f"{extreme('max_descent_mps'):.4f} | {extreme('active_duty'):.3f} |")
    before=one("stickrail",18047,"E")
    after=one("seatprobe",18047,"E")
    assert before["assets_sha256"]==after["assets_sha256"]
    lines+=["","Extremes above are over recorded phases. Each early touch stop",
            "did not reach the drive phase. Neither skid support nor motor",
            "heating is qualified by this short simulation.","","## Reducing premature presses","",
            f"Seed 18047 at {before['metrics']['delay_ms']:.0f} ms feedback was inspected as {before['id']}.",
            f"Preload pushed the button to {before['metrics']['early_mm']:.3f} mm.",
            f"With the same physical scene, {after['id']} reached",
            f"{after['metrics']['early_fast_mm']:.3f} mm and finished the stroke.",
            "This paired regression combined lower effort, longer dwell and",
            "a contact gate. The intermediate comparisons below isolate the",
            "combinations that still accepted a misplaced switch.","",
            "| Decision screen | Force N | Wait s | Ready and all gates | Incorrectly accepted 95 mm offset | Max preliminary mm |",
            "|---|---:|---:|---:|---:|---:|"]
    for q in probe_rows():
        lines.append(f"| [{q['source']}](configs/{q['source']}.json) | {q['load']:.2f} | {q['dwell']:.2f} | "
                     f"{q['okay']}/{q['positive']} | {q['bad']}/{q['negative']} | {q['peak']:.3f} |")
    lines+=["","Each deliberately displaced switch should block departure.",
            "These tests stop at the decision. In the separate full-motion",
            f"regressions slowprobe cleared {sum(r['outcome']=='pass' for r in data('slowprobe'))}/18",
            f"and seatprobe {sum(r['outcome']=='pass' for r in data('seatprobe'))}/24.",
            "The short 0.95 s probe still falsely accepted a missing switch",
            "in switchguard. The later 2.30 s, 1.25 N probe checks both pads",
            "over 100 ms and limits aperture range to 0.4 mm. These settings",
            "are specific to the modeled lever travel and spring.","",
            "## A borderline sample","",
            "| Record | Mode | Windows | Extra checks | Outcome | Early mm |",
            "|---|---|---|---:|---|---:|"]
    for name in ("stickseat","touchretry","tickretry"):
        for mode in "MEA":
            r=one(name,27020,mode)
            m=r["metrics"]
            contacts=m.get("touch_counts")
            counts=" then ".join(f"{b}/{a}" for a,b in contacts) if contacts else (
                (f"{m['first_contacts']:.3f} then " if "first_contacts" in m else "")+f"{m['probe_contacts']:.6f}")
            lines.append(f"| {r['id']} | {mode} | {counts} | {r['retries']} | {r['outcome']} | {m['early_fast_mm']:.3f} |")
    lines+=["","On seed 27020 reference and observation passed. Execution",
            "had contact in only 17/20 samples. The first retry held still",
            "for 200 ms but took 19 samples because the boundary rounded past",
            "4.720 s. Integer ticks included the missing sample and measured",
            "18/20. The 90% gate is unchanged. The controller permits a single",
            "second window on 80–89% contact with a stable aperture.",
            "An absent pad signal or changing opening cannot command a retry.","",
            "| Controller | Test | Finished | Retries | Aborted before motion |",
            "|---|---|---:|---:|---:|"]
    for name in ("touchretry","tickretry","touchfault","tickfault"):
        def kind(r):
            return r["initial"].get("strip_fault","shifted" if r["initial"]["button_offset"]>.08 else "ordinary")
        for k,rows in groupby(sorted(data(name),key=kind),kind):
            rows=list(rows)
            n=len(rows)
            stopped=sum(bool({"trigger_abort","preload_abort"}.intersection(r["events"])) for r in rows)
            lines.append(f"| [{name}](configs/{name}.json) | {k} | {sum(r['outcome']=='pass' for r in rows)}/{n} | "
                         f"{sum(r['retries'] for r in rows)} | {stopped} |")
    normal=data("tickretry")
    assert len(normal)==12
    unchanged=0
    for r in normal:
        old=one("stickseat",r["seed"],r["mode"])
        if r["retries"]==0:
            assert all(old["metrics"][k]==r["metrics"][k] for k in old["metrics"])
            unchanged+=1
    current=groups[-1]
    lines+=["","## Fresh starts after the timing correction","",
            "| Mode | First pass without extra touch check | Extra touch checks | Finished after check | Early peak mm | Least margin to 1.8 mm |",
            "|---|---:|---:|---:|---:|---:|"]
    for mode,rows in current.modes.items():
        retries=[r for r in rows if r["metrics"].get("touch_retries",0)]
        done=sum(r["outcome"]=="pass" for r in retries)
        p=max(r["metrics"]["early_fast_mm"] for r in rows)
        initial=sum(r["outcome"]=="pass" for r in rows)-done
        lines.append(f"| {mode} | {initial}/100 | {len(retries)} | {done} | {p:.4f} | {1.8-p:.4f} |")
    for r in current.rows:
        if r["metrics"].get("touch_retries"):
            detail=" and ".join(f"{n}/{k}" for k,n in r["metrics"]["touch_counts"])
            lines+=["",f"{r['id']} recorded {detail}. Outcome {r['outcome']}."]
    lines+=["","The margin to electrical closure is another 0.2 mm in this",
            "model. Neither the contact threshold nor switch travel has been",
            "measured on the actual tool.","",f"{unchanged} ordinary cases without a retry exactly reproduced every",
            "previous metric. Fault cases remove three initial contact reports",
            "once or in both windows, with complete loss and a 95 mm switch",
            "shift as separate controls. A correct stop is an incomplete cycle.",
            "A stable tactile signal does not identify the object under the pad.",
            "Require a supervised switch bench before any energized motion.","",
            "## Inputs and records",""]
    for name in [g.name for g in groups]+["contactfilm","tickfilm","prepress","dwellpress","switchguard","slowprobe","quietpress",
                "seatprobe","seatguard","touchretry","touchfault","tickretry","tickfault"]:
        lines.append(f"- [{name}](configs/{name}.json) · {shards(name)}")
    lines+=["","[Analysis](../scripts/press_report.py) · [Controller](../robot/stand.py) · "
            "[Geometry](../design/stand.md)"]
    (E/"press.md").write_text("\n".join(lines)+"\n")


def figure(groups):
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(11.5,4.7),layout="constrained")
    for g,col in zip([groups[1],groups[2],groups[-1]],("#23746f","#ae572e","#495a9d")):
        r=[p for p in g.modes["A"] if "park_mm" in p["metrics"]]
        absent=[p for p in g.modes["A"] if "park_mm" not in p["metrics"]]
        if absent:
            a.scatter([p["initial"]["resistance"] for p in absent],[-.65]*len(absent),
                      marker="x",s=50,color="#7b3842",label="Stopped before motion")
        a.scatter([p["initial"]["resistance"] for p in r],[p["metrics"]["park_mm"] for p in r],s=16,
                  alpha=.75,color=col,label=g.label)
    a.set(title="A   Tool return after release",xlabel="Assigned resistance (N)",ylabel="Head shift (mm)")
    a.set_yticks([0,2,4,6,8])
    a.legend(loc="upper right",frameon=False,fontsize=8.5)
    for g,col,field in [(groups[0],"#ae572e","early_mm"),(groups[-1],"#23746f","early_fast_mm")]:
        x=sorted(r["metrics"][field] for r in g.rows)
        b.plot(np.arange(1,len(x)+1),x,lw=2,color=col,label=g.label)
    b.axhline(2.,ls=":",lw=1,color="#8d3d20")
    b.axhline(1.8,ls="--",lw=1,color="#778387")
    b.set(title="B   Button travel before the press",xlabel="Rank within group (300 trials)",ylabel="Peak travel (mm)",ylim=(.4,2.1))
    b.legend(loc="lower right",frameon=False)
    fig.supxlabel("Cross below zero indicates no return measurement. B includes the stopped trial. Switch closes at 2 mm. The tighter 1.8 mm margin applies to the revised series.",fontsize=9)
    path=E/"figures/press.svg"
    fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(20_000_000):
        groups=[Group("stickrail","Stick, first probe"),Group("levelseat","Level mop"),
                Group("bevelseat","Beveled mop"),Group("stickseat","Stick, seated probe"),
                Group("tickseat","Stick, one retry allowed")]
        report(groups)
        figure(groups)
