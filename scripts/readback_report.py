"""G8e. Separate command timing from the strip, aperture and wrist readout delay."""
from collections import Counter

import numpy as np

from robot.storage import Budget
from scripts.cloth_report import E,groups,write_table,style,plt,save,sources
from scripts.sight_report import detail

INPUTS="sightmove sidescan readback"
BLOCKS=("known","initial","sides")
LABELS=("E · Known scene","A · One frame","A · One frame with sides")
COLUMNS=("run","passed","accepted","flags","first","contact","peak_N","over_ms","drift_mm","end_mm","tip_mm",
         "acquired_ms","carry_fraction","free","retention_miss","warning","sensor_flag_grip",
         "sensor_flag_carry","sensor_grip","sensor_present","sensor_gap_mm","sensor_clear","final_state")


def pair(a,b,i):
    x,y=detail(a),detail(b)
    c=b["initial"]
    m,n=a["metrics"],b["metrics"]
    assert c==dict(a["initial"],feedback_ms=20)
    assert a["assets_sha256"]==b["assets_sha256"]
    assert not any(r[k] for r in (a,b) for k in ("interventions","retries"))
    for key in ("room_sha256","image_sha256","error","estimate","observation","walls","initial_sha256",
                "stops","selected","executed","model_sha256","path_sha256","time_s"):
        assert m.get(key)==n.get(key),(b["id"],key)
    armed=bool(y["executed"] and c.get("landing")=="wrist")
    change=x["final_state"]!=y["final_state"]
    if n["executed"]:
        assert bool(m["touch"]) and "feedback_ms" not in m["touch"]
        touch=n["touch"]
        assert touch["feedback_ms"]==20 and x["delay_ms"]==y["delay_ms"]==20
        assert touch["hand_frames"]==touch["wrist_frames"]==round(200*y["seconds"])
        for k in ("frames_sent","frames_lost","longest_gap_ms"):
            assert x[k]==y[k]
    else:
        touch={}
        assert "touch" not in n and x["flags"]==y["flags"]
    if not armed:
        assert not change and a["events"]==b["events"]
        assert {k:v for k,v in m.items() if k!="touch"}=={k:v for k,v in n.items() if k!="touch"}
    else:
        assert x["task"] in ("bowl","plate")
    def diff(k):
        return y[k]-x[k] if y[k] is not None else None
    return dict(block=BLOCKS[i//75],task=y["task"],cell=y["cell"],executed=y["executed"],seed=y["seed"],
                wrist_control=int(armed),motion_changed=int(change),seconds=y["seconds"],room=y["room"],
                image=n.get("image_sha256"),command=y["trajectory"],initial=y["initial_state"],
                command_ms=y["delay_ms"],read_ms=touch.get("feedback_ms"),hand_frames=touch.get("hand_frames"),
                wrist_frames=touch.get("wrist_frames"),lost=y["frames_lost"],placement_delta_mm=diff("end_mm"),
                drift_delta_mm=diff("drift_mm"),excess_delta_N=diff("peak_N"),
                **{prefix+k:d[k] for prefix,d in (("local_",x),("delayed_",y)) for k in COLUMNS})


def results(g):
    src=[r for r in g["sightmove"] if r["mode"] in ("E","A")]+g["sidescan"]
    dst=g["readback"]
    assert len(src)==len(dst)==225
    return [pair(a,b,i) for i,(a,b) in enumerate(zip(src,dst,strict=True))]


def confusion(items,prefix,target):
    used=[r for r in items if r["executed"]]
    def flags(r):
        q=lambda k:r[prefix+"_"+k]
        if target=="retention":
            return bool(q("retention_miss")),bool(q("warning"))
        if target=="closure":
            return q("acquired_ms")<108-1.e-3,bool(q("sensor_flag_grip"))
        if target=="carry":
            return q("carry_fraction")<.90,bool(q("sensor_flag_carry"))
        if target=="release":
            return not q("free"),not q("sensor_clear")
        if target=="drift":
            return q("drift_mm")>8,bool(q("warning"))
        raise ValueError(target)
    c=Counter(flags(r) for r in used)
    return dict(executed=len(used),true_alert=c[1,1],missed=c[1,0],false_alert=c[0,1],clear=c[0,0])


def counts(rows):
    return [dict(block=k,signal=p,target=t,**confusion([r for r in rows if r["block"]==k],p,t))
            for k in BLOCKS for p in ("local","delayed") for t in ("closure","carry","retention","release","drift")]


def panel(rows):
    style()
    fig=plt.figure(figsize=(12.6,7.0))
    fig.text(.055,.921,"When the wrist report arrives four samples later",size=18,weight="bold")
    fig.text(.056,.862,"Peak table reaction above static weight in N    /    20 ms command queue in both runs    /    Matching motion plans",size=11.)
    ink,old,red="#01776d","#637d94","#c54827"
    for j,(block,label) in enumerate(zip(BLOCKS,LABELS)):
        a=fig.add_axes((.13+.284*j,.202,.24,.539))
        tasks=[(k,cell) for k in ("bowl","plate") for cell in ("nominal","same","item","room","both")]
        used=[q for q in rows if q["block"]==block]
        a.set_title(label,size=12,pad=15)
        a.set(xlim=(-.45,17.),ylim=(9.5,-.5),yticks=np.arange(10),xticks=[0,5,10,15])
        a.set_yticklabels([k.title()+"   /   "+("familiar" if cell=="same" else cell) for k,cell in tasks] if j==0 else [])
        a.tick_params(axis="y",length=0,pad=9)
        a.axhspan(4.5,9.5,color="#e9f1f3")
        a.spines["left"].set_visible(False)
        a.grid(axis="x",lw=.6,c="#d8e3e8")
        a.set_axisbelow(True)
        a.axvline(10,ls="--",c=red,lw=1.35)
        for i,t in enumerate(tasks):
            r,=[v for v in used if (v["task"],v["cell"])==t]
            if not r["executed"]:
                a.text(.22,i,"No motion",va="center",size=9,color=old)
                continue
            x,y=r["local_peak_N"],r["delayed_peak_N"]
            if max(x,y)>16:
                a.text(16.65,i,f"{x:.1f} → {y:.1f}",ha="right",va="center",size=9.6,
                       color=red,weight="bold",bbox=dict(fc="white",pad=1.,ec="none"))
                continue
            a.plot([x,y],[i-.09,i+.09],lw=1.5,color="#92abb6")
            a.plot(x,i-.09,"o",ms=6.9,mfc="white",mew=1.6,mec=old)
            a.plot(y,i+.09,"o",ms=6.6,c=ink if y<=10 else red)
    for x,txt,c in ((.056,"○  Local observation",old),(.29,"●  Delayed observation",ink),
                    (.56,"– –  10 N screen",red),(.758,"Off scale shown as values",old)):
        fig.text(x,.095,txt,size=10.5,color=c,weight="bold")
    fig.text(.056,.041,"One development request per cell. The two A blocks reuse a depth frame. Overload or failure to act remains incomplete.",size=10.)
    save(fig,"readback")


def report(g,rows,table):
    lines=["# Separating drive delay from sensor delay","",
        "G8e corrects the timing interpretation of the [single-frame trials](sight.md)",
        "and [near-wall trials](sides.md). All commands retain their original",
        "20 ms delay and loss sequence. The added delay is four 5 ms samples",
        "between observing aperture, touch strips and wrist normal force and",
        "using those readings. Encoder and jaw loops remain local.",
        "Both versions have the same scene, initial robot, observation,",
        "planned route and refusal rules. No retries or interventions.",
        "The three development groups share starts. Do not pool the rates.","",
        "![Observed table load under the two readout schedules](figures/readback.svg)","",
        "## Completion and contact","",
        "| Input | Requests | Moved | Wrist feedback | Final states changed | Completed, local → delayed | >10 N, local → delayed |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    def peak_count(d,prefix):
        return sum((r[prefix+"_peak_N"] or 0)>10. for r in d)
    def score(d,prefix):
        return sum(r[prefix+"_accepted"] for r in d)
    for k,title in zip(BLOCKS,LABELS):
        a=[v for v in rows if v["block"]==k]
        assert len(a)==75
        lines.append(f"| {title} | 75 | {sum(v['executed'] for v in a)} | {sum(v['wrist_control'] for v in a)} | "
                     f"{sum(v['motion_changed'] for v in a)} | {score(a,'local')} → {score(a,'delayed')} | "
                     f"{peak_count(a,'local')} → {peak_count(a,'delayed')} |")
    diffs=[r for r in rows if r["local_accepted"]!=r["delayed_accepted"]]
    changed=[r for r in rows if r["motion_changed"]]
    highest=max(changed,key=lambda r:abs(r["excess_delta_N"]))
    drift=max(changed,key=lambda r:abs(r["drift_delta_mm"]))
    lines+=["",f"Individual acceptance changed on {len(diffs)} of 225 matched requests.",
            f"All {sum(not r['wrist_control'] and r['executed'] for r in rows)} executed",
            "pairs without wrist regulation produced identical final states.",
            "Every numeric metric outside the sensor record also matched in",
            "those pairs. The wrist loop can change landing motion on the",
            "plate and bowl. The largest absolute change in peak excess was",
            f"{abs(highest['excess_delta_N']):.3f} N for the {highest['task']} on",
            f"`{highest['delayed_run']}` ({highest['local_peak_N']:.3f} to {highest['delayed_peak_N']:.3f} N).",
            f"The largest absolute drift change was {abs(drift['drift_delta_mm']):.3f} mm",
            f"on `{drift['delayed_run']}`. Forces are 200 Hz samples above static",
            "weight on the spoon, plate and bowl. No continuous force bound follows.","",
            "## Do the strips and aperture detect loss?","",
            "Use the original physical scoring windows and count only executed",
            "requests. A warning is a diagnostic. It does not change this policy.",
            "A missed alert has physical loss with no corresponding signal.",
            "A false alert is a signal without loss in the same scoring window.","",
            "| Input | Readout | Target | Executed | Detected | Missed | False | Correct clear |",
            "|---|---|---|---:|---:|---:|---:|---:|"]
    for t in table:
        if t["target"] in ("retention","release","drift"):
            lines.append(f"| {LABELS[BLOCKS.index(t['block'])]} | {t['signal']} | {t['target']} | "
                         f"{t['executed']} | {t['true_alert']} | {t['missed']} | {t['false_alert']} | {t['clear']} |")
    lines+=["","Closure requires 108 ms of bilateral contact over the last 120 ms.",
            "The carry gate requires contact for at least 90% of the transport.",
            "Retention means both tests passed. The strips do not identify the",
            "contacting body. The aperture test can reject an empty grasp even",
            "when both strips are active. The last 300 ms measure separation.",
            "The drift rows compare the same retention warning to the separate",
            "8 mm motion limit. A sliding object can remain in bilateral contact.",
            "A clear reading is insufficient evidence of placement or task completion.",
            "No physical latency, sensor noise or safety response has been validated.",
            "","[All paired inputs and outcomes](readback.csv) ·",
            "[All scoring windows and confusion counts](readback_alerts.csv) ·",
            "[Protocol correction](../paper/experiments.md)","",
            "```sh","source scripts/env.sh","python -m scripts.readback_report",
            f"python -m robot.run replay {highest['delayed_run']}","```","",*sources(g)]
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    with Budget().reserve(32_000_000):
        g=groups(INPUTS)
        rows=results(g)
        table=counts(rows)
        write_table(E/"readback.csv",rows)
        write_table(E/"readback_alerts.csv",table)
        panel(rows)
        (E/"readback.md").write_text(report(g,rows,table))
