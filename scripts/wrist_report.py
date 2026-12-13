"""F38a. Recover compiled limits and compare full-rate drive demand with task scores."""
import numpy as np
from robot import counter,cycle,sink,stand
from robot.ledger import digest
from robot.machine import AXES
from robot.storage import Budget
from robot.wrist_load import AUDIT_FLAGS
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.loaded_report import task
from scripts.wrist_trials import PICKS,BEVEL

ALL=PICKS+BEVEL

PRIOR="stempilot reachtools reachrack reachsink"
INPUTS=PRIOR+" wristlimit wristbevel"
BUILDER=dict(stand=stand.build,counter=counter.build,cycle=cycle.build,sink=sink.build)
ROUNDING=.50001e-6


def screening(g):
    """Use a bound for each arm. A combined maximum alone loses arm identity."""
    base=[r for n in PRIOR.split() for r in g[n] if r["design"]=="packed155"]
    base.sort(key=lambda z:z["initial"]["matched_case"])
    assert [r["initial"]["matched_case"] for r in base]==list(range(240))
    results=[]
    for r in base:
        c,m=r["initial"],r["metrics"]
        b,model,_,xml,*_=BUILDER[c["model"]](c)
        assert digest(xml.encode())==r["assets_sha256"]
        assert len(b.arms)==2
        row=dict(id=r["id"],task=task(c),mode=r["mode"],matched_case=c["matched_case"],
                 solver="4.1.0" if c["model"]=="sink" else "3.3.7",historical=m["saturated_fraction"])
        candidates=[]
        known=[]
        near=[]
        for axis,peak in zip(AXES,m["effort_peak"],strict=True):
            cap=[model.actuator(k+axis).forcerange[1] for k in "ab"]
            row["a_"+axis],row["b_"+axis]=cap
            row[axis+"_peak"]=peak
            assert peak<=max(cap)+ROUNDING
            matches=[side+axis for side,z in zip("ab",cap,strict=True) if abs(z-peak)<=ROUNDING]
            candidates.extend(matches)
            if matches and peak>min(cap)+ROUNDING:
                known.extend(matches)
            if peak+ROUNDING>=min(cap)*.999:
                near.append(axis)
        results.append(dict(**row,candidates=" ".join(candidates),known_cap=" ".join(known),
                            possible_999=" ".join(near)))
    return results


def checked(r,original):
    c,m=r["initial"],r["metrics"].copy()
    w=m.pop("wrist_audit")
    i=c["wrist_case"]
    assert original["case"]==i and c==dict(original["initial"],wrist_audit=True,wrist_case=i)
    assert all(r[k]==original[k] for k in ("assets_sha256","interventions","mode","seed","retries"))
    before=m["saturated_fraction"]
    m["saturated_fraction"]=w["nominal_fraction"]
    assert m==original["metrics"]
    assert [k for k in r["events"] if k not in AUDIT_FLAGS]==original["events"]
    assert {k:v for k,v in r["event_s"].items() if k not in AUDIT_FLAGS}==original["event_s"]
    assert w["dt_us"]==250 and len(w["axes"])==6
    for axis,a in w["axes"].items():
        assert a["count"]==w["steps"] and a["reconstruction_Nm"]<=1.e-8
        entry=dict(id=r["id"],source=original["id"],wrist_case=i,mode=r["mode"],task=task(c),
            face="Step" if c.get("cutback") else "Full",motor=c["series"]["plant"].upper(),
            axis=axis,previous=w["nominal_fraction"],installed=before,dt_us=w["dt_us"],
            passed=r["outcome"]=="pass",task_pass=original["outcome"]=="pass",events=" ".join(r["events"]))
        entry.update({k:v for k,v in a.items() if k not in ("applied","demand")})
        for law in ("applied","demand"):
            for load in ("equal","split"):
                for key,value in a[law][load].items():
                    entry[law+"_"+load+"_"+key]=value
        yield entry


def observations(g):
    raw=g["wristlimit"]+g["wristbevel"]
    assert [r["initial"]["wrist_case"] for r in raw]==list(ALL)
    return [z for r,i in zip(raw,ALL,strict=True) for z in checked(r,g["reachtools"][i])]


def plot(g):
    rows=observations(g)
    first=min((z for z in rows if z["first_s"] is not None),key=lambda z:z["first_s"])
    worst=max(rows,key=lambda z:z["requested_Nm"]/z["limit_Nm"])
    fig,axes=plt.subplots(2,2,figsize=(13.2,8.4))
    fig.subplots_adjust(left=.084,right=.966,top=.803,bottom=.164,wspace=.24,hspace=.56)
    fig.suptitle("How hard did each wrist have to work?",weight="bold",size=18,x=.038,y=.96,ha="left")
    fig.text(.04,.89,"Position control    /    155 mm hands    /    MuJoCo 3.3.7    /    Matched motions from the longer stem comparison")
    for ax,z,key,label in zip(axes[0],(first,worst),("first","peak"),("First clip","Highest fraction"),strict=True):
        w=next(r["metrics"]["wrist_audit"] for r in g["wristlimit"]+g["wristbevel"] if r["id"]==z["id"])
        v=w["windows"][key]
        assert v["axis"]==z["axis"]
        u,a,_=np.array(v["values"]).T
        step=v["begin"]+np.arange(len(a))
        idx=step%round(5000/w["dt_us"])==0
        x=(step-v["index"])*w["dt_us"]/1000.
        ax.axhline(z["limit_Nm"],lw=.95,ls="--",c="#67616c",label="Installed limit")
        ax.plot(x,np.abs(u),lw=2.1,c=COLORS[1],label="Requested")
        ax.plot(x,np.abs(a),lw=1.8,c=COLORS[0],label="Applied")
        ax.scatter(x[idx],np.abs(a[idx]),s=39,c=COLORS[0],edgecolors="white",lw=.6,zorder=3,label="200 Hz")
        ax.set(xlabel=f"Time relative to {v['index']*w['dt_us']/1e6:.5f} s (ms)",
               ylabel="Torque magnitude (N m)",title=f"{label}    /    {z['wrist_case']}  ·  {z['axis'][0].upper()} {z['axis'][1:]}  ·  {z[key+'_phase']}")
        if key=="first":
            lo,hi=ax.get_ylim()
            ax.set_ylim(lo,hi+.25*(hi-lo))
            ax.legend(loc="upper center",fontsize=8,ncol=4,frameon=False,columnspacing=1.4)
        ax.ticklabel_format(axis="y",useOffset=False)
    for ax,key,title,y,limit in zip(axes[1],("clipped_ms","demand_split_peak_Nm"),
            ("Time beyond installed torque","Larger motor if it takes 60%"),
            ("Duration (ms)","Demand per motor (N m)"),(0.,2.),strict=True):
        for j,(axis,marker) in enumerate(zip(AXES[3:],("o","s","^"),strict=True)):
            for x,i in enumerate(ALL):
                sel=[r for r in rows if r["wrist_case"]==i and r["axis"][1:]==axis]
                ax.plot(x+.18*(j-1),max(r[key] for r in sel),marker,ms=4.5,color=COLORS[(2,1,0)[j]],
                        label=axis.title() if x==0 else None)
        ax.axhline(limit,c="#6d6473",ls="--",lw=1.)
        for border in (11.5,23.5):
            ax.axvline(border,c="#6d6473",lw=.8)
        ax.set(ylabel=y,title=title,xticks=range(0,len(ALL),3),xticklabels=ALL[::3],xlim=(-.7,35.7),
               xlabel="Level mop                 Stick vacuum               Bevel mop")
        lo,hi=ax.get_ylim()
        ax.set_ylim(lo,hi+.17*(hi-lo))
        ax.legend(ncol=3,frameon=False,fontsize=8,loc="upper center")
    fig.text(.04,.048,"Bottom panels show the larger value across arms for each axis. Dashed lines mark zero duration and the 2 N m peak screen. All trials are development repeats.",fontsize=9.2)
    save(fig,"wrist")


def extreme(rows,name):
    return max(r[name] for r in rows)


def report(g):
    sampled=screening(g)
    rows=observations(g)
    trials=g["wristlimit"]+g["wristbevel"]
    write_table(E/"wrist_bounds.csv",sampled)
    write_table(E/"wrist.csv",rows)
    plot(g)
    hits=[x for x in sampled if x["candidates"]]
    flagged=[r for r in rows if r["first_s"] is not None]
    total=sum(r["count"] for r in rows)
    worst=max(rows,key=lambda r:r["requested_Nm"]/r["limit_Nm"])
    first=min(flagged,key=lambda z:z["first_s"])
    vacuum=[z for z in rows if z["task"]=="Stick"]
    heavy=max(vacuum,key=lambda z:z["applied_split_peak_Nm"])
    fraction=.6*2./heavy["applied_split_peak_Nm"]
    lines=["# Wrist limits during tool return and steering","",
        "![Requested and clipped wrist torque and motor share](figures/wrist.svg)","",
        "## F38a · check the counter against the actual model","",
        f"All {len(sampled)} [historical motions](wrist_bounds.csv) reported zero sampled",
        "saturation. Their 200 Hz counter compared the magnitudes on both",
        "arms to nominal limits even though each actuator could lose up",
        "to 5% in the manufacturing model. Original scores stay intact.",
        "Future position-loop counters use 99.9% of the installed limit per",
        "axis and count each sample once if any of the twelve drives reaches",
        "that threshold. The audit below uses actual clipping independently.","",
        "Rebuilt every MJCF with its original input and checked its",
        "SHA-256 before reading the symmetric actuator limits. The",
        "4.1.0 sink XML was read using the 3.3.7 compiler as well.",
        "This is an inspection of the explicit bounds, with no replay of",
        "contacts across versions. At six decimal places the historical",
        f"peak could equal a limit in {len(hits)} motions. In",
        f"{sum(bool(x['known_cap']) for x in hits)} the other arm could not have supplied the reported effort.",
        "The other matches need the full-rate arm identification.",
        "A lower sampled peak leaves unobserved intervals.","",
        "## Matched replays","",
        f"All {len(trials)} motions reproduced their asset hash, task measurements,",
        "interventions, flags and event times exactly when the observer",
        "was removed and the old count was restored. The observer read",
        f"{total:,} axis samples at 4 kHz. The outer loop ran at 200 Hz.",
        "At each solve the actuator length, speed and control reconstruct",
        "the request. Clipping that value reproduced measured torque",
        "within 1e−8 N m before serialization. The audit counts any",
        "demand above the installed range by more than that tolerance.",
        "It tests feasibility of the command on the assumed drive.",
        "The task gates still check the actual motion with finite effort.","",
        "| Motion | Task pass | No clipping | Equal share OK | 60% share OK | All gates | Worst clip ms | Longest ms |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    names={"Level":"Mop 6.57 N","Stick":"Stick 13.45 N","Bevel":"Mop 4.58 N with bevel"}
    for key,name in names.items():
        v=[r for r in rows if r["task"]==key]
        ids=[r for r in v if r["axis"]=="bpitch"]
        def score(event):
            return f"{sum(event not in r['events'].split() for r in ids)}/{len(ids)}"
        lines.append(f"| {name} | {sum(r['task_pass'] for r in ids)}/{len(ids)} | {score('wrist_clamp')} | "
            f"{score('wrist_equal')} | {score('wrist_split')} | {sum(r['passed'] for r in ids)}/{len(ids)} | "
            f"{extreme(v,'clipped_ms'):.2f} | {extreme(v,'longest_ms'):.2f} |")
    lines+=["",f"The first clip at {first['first_s']:.5f} s in {first['id']} was on",
        f"{first['axis']} during {first['first_phase'].lower()}. The highest request relative to its limit",
        f"was {worst['requested_Nm']:.3f} N m against {worst['limit_Nm']:.3f} N m on",
        f"{worst['axis']} at {worst['peak_s']:.5f} s in {worst['id']}.",
        "On the floor routes B holds the upper part of the handle.",
        f"The corrected 200 Hz counter reached {100*extreme(rows,'installed'):.3f}% of samples.",
        "The dense observations also resolve the ambiguous bevel peaks.",
        "The selected replays cannot estimate reliability in new homes.","",
        "## Can two geared motors supply the demand?","",
        "Yaw and roll use direct timing ratios. Pitch uses 5/3.",
        "The model assumes 90% transmission efficiency on all three",
        "axes. One motor supplies 50% or 60% of the effort. Its torque",
        "is the joint torque times its share divided by the reduction",
        "and efficiency, including during braking as an upper estimate.",
        "Signed shaft speed equals joint speed times reduction. The",
        "voltage fraction is the absolute value of the sum of signed",
        "torque over stall and signed speed over free speed. Compare",
        "this proxy with 0.79 and 1. Check a 2 N m pulse allowance,",
        "0.981 N m RMS and 4.72 rad/s separately. An equal-share pass",
        "alone does not establish load sharing. See the",
        "[source assumptions](../design/drives.md).","",
        "| Motion | Effort | Share | Peak N m | RMS N m | Speed rad/s | Voltage fraction | Worst excess ms | Beyond 100% ms |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for key,name in names.items():
        v=[r for r in rows if r["task"]==key]
        for law in ("applied","demand"):
            for share,label in (("equal",50),("split",60)):
                cells=" | ".join(f"{extreme(v,law+'_'+share+'_'+k):.3f}" for k in
                    ("peak_Nm","rms_Nm","shaft_rad_s","duty","adverse_ms","over_full_ms"))
                lines.append(f"| {name} | {law.title()} | {label}% | {cells} |")
    lines+=["","Each maximum is across both arms and all wrist axes in that",
        "group. Excess is the longest total time on any one axis in any",
        "one trial above one or more of the voltage allowance, pulse",
        "torque or speed bounds. RMS covers the whole motion.",
        "Applied values use measured effort after clipping. Demand",
        "uses the unclipped position-loop request at the same speed.",
        "The [axis table](wrist.csv) distinguishes motoring, braking,",
        "positive and negative work, peak timing and all individual",
        "violations. The compact record retains ±5 ms around the first",
        "crossing and worst fractional request including signed values.","",
        f"On {heavy['id']}, {heavy['axis']} needs {heavy['applied_split_peak_Nm']:.3f} N m",
        f"on the larger share during {heavy['peak_phase'].lower()}. In this model the motor must",
        f"take at most {100*fraction:.2f}% of this peak to keep within 2 N m.",
        "That tight tolerance motivates a physical coupling or a ratio",
        "change. No measured current, temperature or load fraction is",
        "available for the actual part. The pole and floor loads are",
        "hypotheses. Check paired inertia and losses before selecting",
        "wrist gearing and revisit the return pressure on the mop.","",
        "### Where did the position loop clip?","",
        "| ID | Original | Mode | Axis | First s | Phase | Peak s | Requested N m | Limit N m | Clipped ms |",
        "|---|---|---|---|---:|---|---:|---:|---:|---:|"]
    for r in flagged:
        lines.append(f"| {r['id']} | {r['source']} | {r['mode']} | {r['axis']} | {r['first_s']:.4f} | "
                     f"{r['first_phase']} | {r['peak_s']:.5f} | {r['requested_Nm']:.4f} | "
                     f"{r['limit_Nm']:.4f} | {r['clipped_ms']:.2f} |")
    lines+=["","Rebuild with `python -m scripts.wrist_report`. Use",
        "[F37g](reach.md) for all original results.","",*sources({n:g[n] for n in ("wristlimit","wristbevel")})]
    (E/"wrist.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        style()
        report(groups(INPUTS))
