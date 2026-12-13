"""G8b–c. Separate visible pose error, planning, low level control and actual retention."""
import numpy as np

from robot import depth_pose,home_layout as layout
from robot.storage import Budget
from scripts.twin_report import row
from scripts.home_report import label
from scripts.cloth_report import E,groups,sources,style,save,plt,write_table

INPUTS="onboard eyefit sightmove sightfilm"
TABLES=("poses","sight")
SENSORS="delay_ms frames_lost frames_sent longest_gap_ms".split()
TOUCH="gap_mm grip present clear flag_grip flag_carry".split()


def by_scene(rows):
    index={}
    for r in rows:
        key=r["metrics"]["room_sha256"]
        assert key not in index
        index[key]=r
    return index


def estimates(g):
    images=by_scene([r for r in g["onboard"] if r["initial"]["camera_mount"]=="right"])
    data=[]
    assert len(images)==len(g["eyefit"])==75
    for r in g["eyefit"]:
        c,m=r["initial"],r["metrics"]
        scene=m["room_sha256"]
        f=images[scene]
        assert f["metrics"]["image_sha256"]==m["image_sha256"]
        assert f["initial"]["task"]==c["task"] and f["initial"]["cell"]==c["cell"]
        assert f["metrics"]["evidence"] and c["camera_mount"]=="right"
        error=m["error"].copy()
        x,y,z=error.pop("size_error_mm")
        assert not m["executed"] and (r["outcome"]=="pass")==error["meets"]
        data.append(dict(task=c["task"],cell=c["cell"],seed=c["seed"],run=r["id"],source=f["id"],
                         room=scene,image=m["image_sha256"],estimate_pixels=m["observation"]["pixels"],
                         **error,depth_error_mm=x,breadth_error_mm=y,height_error_mm=z))
    return data


def detail(r):
    m=r["metrics"]
    values=row(r)
    warn=m.get("touch",{})
    sensed=bool(m["executed"] and r["mode"]!="M")
    assert bool(warn)==sensed
    chosen=m["stops"][m["selected"]] if m.get("selected") is not None else {}
    gap=chosen.get("screen",{}).get("mm")
    assert (gap is not None and gap>=0.)==m["executed"]
    assert (gap is not None and gap<0.)==("predicted_overlap" in r["events"])
    if bool(r["initial"].get("load_audit")) and m["executed"]:
        assert values["peak_N"] is not None
    fault=bool(set(r["events"])&{"acquire","pair"})
    if m["executed"]:
        assert fault==(m["acquired_ms"]<108.-1e-3 or m["carry_fraction"]<.90)
    flag=bool(sensed and (warn["flag_carry"] or warn["flag_grip"]))
    return dict(**values,planned_gap_mm=gap,trajectory=m.get("path_sha256"),
                **{k:m.get(k) for k in SENSORS},**{"sensor_"+k:warn.get(k) for k in TOUCH},
                retention_miss=int(fault) if m["executed"] else None,
                warning=int(flag) if sensed else None,pose=m.get("error",{}).get("meets"))


def results(g):
    fits=estimates(g)
    motions=g["sightmove"]
    assert len(motions)==225
    controls=[by_scene([r for r in motions if r["mode"]==mode]) for mode in "MEA"]
    out=[]
    for q in g["eyefit"]:
        m=q["metrics"]
        triple=[t[m["room_sha256"]] for t in controls]
        for mode,r in zip("MEA",triple,strict=True):
            assert r["initial"]==dict(q["initial"],mode=mode,static_pose=False)
            assert r["assets_sha256"]==q["assets_sha256"]
            assert r["metrics"]["initial_sha256"]==m["initial_sha256"]
            assert not r["interventions"] and not r["retries"]
            out.append(detail(r))
        base,delay,seen=[r["metrics"] for r in triple]
        for key in ("stops","executed","selected","path_sha256","time_s","model_sha256"):
            assert base.get(key)==delay.get(key)
        for key in ("error","estimate","observation","image_sha256"):
            assert m[key]==seen[key]
    return fits,out


def selected(motions):
    """First qualifying trial per category, paired with known-scene E where possible."""
    known=by_scene([r for r in motions if r["mode"]=="E"])
    seen=[r for r in motions if r["mode"]=="A"]
    assert len(known)==len(seen)==75
    choices={}
    for r in seen:
        e=known[r["metrics"]["room_sha256"]]
        a,b=detail(r),detail(e)
        if not a["executed"]:
            if b["accepted"]:
                choices.setdefault("mismatch",(r,e))
            continue
        if a["cell"]=="nominal" and a["task"] in layout.DISHES:
            choices.setdefault("nominal",(r,e))
        if a["cell"]!="nominal" and a["acquired_ms"]>0:
            choices.setdefault("success" if a["accepted"] else "miss",(r,e))
        if a["warning"]:
            choices.setdefault("warning",(r,e))
        if a["task"]=="handoff" and a["accepted"]:
            choices.setdefault("handoff",(r,e))
        if a["accepted"]!=b["accepted"]:
            choices.setdefault("mismatch",(r,e))
    out={}
    for category in ("nominal","success","miss","warning","handoff","mismatch"):
        for item in choices.get(category,()):
            if item["metrics"]["executed"]:
                out.setdefault(item["id"],item)
    return list(out.values())


def subset(rows,**conditions):
    return [r for r in rows if all(r[k]==v for k,v in conditions.items())]


def pairs(rows,one="E",two="A"):
    p,q=(subset(rows,mode=k) for k in (one,two))
    for a,b in zip(p,q,strict=True):
        assert a["room"]==b["room"]
        yield a,b


def count(rows,key="accepted"):
    return sum(r[key] for r in rows)


def cross(rows,first="E",second="A"):
    series=list(pairs(rows,first,second))
    return [sum((a["accepted"],b["accepted"])==c for a,b in series) for c in ((1,1),(1,0),(0,1),(0,0))]


def panel(fits,rows):
    style()
    f,(a,b)=plt.subplots(1,2,figsize=(12.4,7.7),gridspec_kw={"width_ratios":[1.,1.07]})
    f.subplots_adjust(left=.148,right=.955,top=.774,bottom=.17,wspace=.29)
    f.text(.045,.92,"From a single depth frame to simulated contact",size=18,weight="bold")
    f.text(.045,.864,"Same machine and initial state   /   Fifteen actions   /   One nominal and four varied scenes per action   /   Simulation",size=11)
    y=np.arange(len(layout.FULL))
    a.set_title("Pose errors at stow",loc="left",pad=13)
    b.set_title("Requests completed out of five",loc="left",pad=13)
    for j,task in enumerate(layout.FULL):
        part=subset(fits,task=task)
        for i,(k,title,marker,color) in enumerate([
            ("xy_mm","Horizontal","o","#14685f"),("dz_mm","Support","x","#bb512c"),
            ("height_error_mm","Item height","^","#514a93")]):
            if i==2 and task in layout.FURNITURE:
                continue
            a.scatter([abs(v[k]) for v in part],np.full(len(part),j+.24*(i-1)),
                      color=color,s=30,alpha=.76,marker=marker,label=title if not j else None)
    a.set_yticks(y,map(label,layout.FULL))
    a.set_xlabel("Absolute error in mm, linear to 5 mm")
    a.set_xscale("symlog",linthresh=5,linscale=1.)
    a.set_xticks([0,1,2,3,4,5,10,20,45],map(str,[0,1,2,3,4,5,10,20,45]))
    a.set_xlim(-.25,57)
    for cutoff in (5,10):
        a.axvline(cutoff,ls="--",color="#8b909b",lw=1.)
    for i,(mode,title,color) in enumerate(zip("MEA",("Reference","Delayed","Depth"),("#677587","#514a93","#097a71"))):
        numbers=[count(subset(rows,mode=mode,task=k)) for k in layout.FULL]
        tick=y+(i-1)*.26
        b.barh(tick,numbers,.224,color=color,label=f"{title}   {sum(numbers)}/75")
        for j,n in enumerate(numbers):
            if n==0:
                b.text(.06,tick[j],"0",size=7,color=color,va="center",weight="bold")
    b.set_yticks(y,[])
    b.set_xticks(range(6))
    b.set_xlim(0,5.1)
    b.set_xlabel("Approach refusals and excessive support loads count as misses")
    for ax in (a,b):
        ax.set_ylim(14.6,-.6)
        ax.grid(axis="y",visible=False)
        for h in y[:-1]:
            ax.axhline(h+.5,color="#d5dadd",lw=.5)
    a.legend(ncol=3,loc="lower left",frameon=False,bbox_to_anchor=(-.075,-.235),fontsize=9,
             handlelength=1.,columnspacing=1.2)
    b.legend(ncol=3,loc="lower left",frameon=False,bbox_to_anchor=(-.10,-.235),fontsize=9,
             handlelength=1.,columnspacing=1.3)
    save(f,"sight")


def sensor_stats(rows,mode):
    held=subset(rows,mode=mode,executed=1)
    return [len(held),count(held,"retention_miss"),count(held,"warning"),
            len(subset(held,retention_miss=1,warning=1)),len(subset(held,retention_miss=0,warning=1)),
            len(subset(held,retention_miss=1,warning=0)),len(subset(held,sensor_clear=False)),
            len(subset(held,sensor_clear=True,free=False))]


def pose_section(fits):
    def errors(key,rows=fits):
        return np.abs([v[key] for v in rows])
    long=[v for v in fits if v["task"] in depth_pose.LONG]
    free=[v for v in fits if v["task"] not in layout.FURNITURE]
    mugs=subset(fits,task="mug")
    out=["## One calibrated range frame","",
         "Reproduced all 75 image digests of the [right mount](onboard.md). Each estimate "
         "uses one noisy depth map, the requested category, the nominal calibration, a "
         "work region and shape priors. No pixel masks, physics pose or room seed enter "
         "the fit or choose its motion. Unknown depth, clutter geometry and friction must "
         "be approximated. A known category, one salient target and synthetic opaque "
         "surfaces simplify the problem. A correct image fit alone earns no motion credit.","",
         "| Absolute error | Cases | Median | Worst | Criterion |",
         "|---|---:|---:|---:|---:|"]
    for title,vals,threshold in (("Horizontal, mm",errors("xy_mm"),"10"),
             ("Support or opening center, mm",errors("dz_mm"),"5"),
             ("Width or bar diameter, mm",errors("width_error_mm"),"5"),
             ("Height of free item, mm",errors("height_error_mm",free),"6"),
             ("Rectangular axis, °",errors("angle_deg",long),"6"),
             ("Mug yaw modulo 180°, °",errors("angle_deg",mugs),"Reported")):
        out.append(f"| {title} | {len(vals)} | {np.median(vals):.2f} | {max(vals):.2f} | {threshold} |")
    out+=["",f"**{count(fits,'meets')}/75 pose estimates pass.** Circular fits can "
          "leave handles ambiguous. Visible protrusions can set the mug axis. Otherwise the estimate is zero. Detecting "
          "which side a handle is on remains open. The shelf cases underestimate jar height "
          "despite accurate estimates of the support plane. See the [individual fits](poses.csv).",""]
    for v in fits:
        if not v["meets"]:
            out.append(f"- {label(v['task'])} · {v['cell']} · {v['height_error_mm']:+.2f} mm jar height. Replay "
                       f"`python -m robot.run replay {v['run']}`.")
    return out


def report(g,fits,rows):
    m,e,a=[subset(rows,mode=k) for k in "MEA"]
    out=["# G8 · One onboard observation to complete manipulation","",
         f"**{count(a)}/75 requests complete from a depth frame, {count(e)}/75 with known geometry "
         f"and the same delayed feedback.** The known-scene mechanical reference gives "
         f"{count(m)}/75. All are synthetic development starts. M, E and A share the "
         "same physical states, masses, cabinet geometry, initial state hashes and camera. "
         "A can refuse a command based on the fitted world. No scene reset within an action, "
         "human intervention, regrasp or online correction of the estimated object pose.","",
         "![Pose and contact stages](figures/sight.svg)","",*pose_section(fits),"",
         "## Matched actions","",
         "Acceptance requires every ordinary motion gate, including retreat, plus the "
         "10 N sampled excess support screen on bowl, plate and spoon. Reject negative "
         "predicted gaps before motion. Small positive gaps can disappear under load. "
         "The price of this design and the unverified host interface are in the "
         "[camera note](../hardware/view.md). See [all 225 attempts](sight.csv).","",
         "| Action | Fits | M | E | A ran | A passed | E only | A only | A warned |",
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for task in (*layout.FULL,None):
        part=subset(rows,task=task) if task else rows
        seen=subset(part,mode="A")
        _,lost,gain,_=cross(part)
        nums=[count(seen,"pose"),*(count(subset(part,mode=k)) for k in "ME"),count(seen,"executed"),
              count(seen),lost,gain,len(subset(seen,warning=1))]
        out.append(f"| {label(task) if task else 'Total'} | "+" | ".join(map(str,nums))+" |")
    out+=["","| Starts | Scheduled | M | E | A | M only vs E | E only vs M | E only vs A | A only vs E |",
          "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for title,part in (("Nominal",subset(rows,cell="nominal")),("Varied",[r for r in rows if r["cell"]!="nominal"])):
        _,m_only,e_only,_=cross(part,"M","E")
        _,lost,gain,_=cross(part)
        totals=[len(part)//3,*(count(subset(part,mode=k)) for k in "MEA"),m_only,e_only,lost,gain]
        out.append(f"| {title} | "+" | ".join(map(str,totals))+" |")
    out+=["",f"On {count(a,'pose')} fits within tolerance the robot completes "
          f"{count(subset(a,pose=True))} actions. On the remaining {len(subset(a,pose=False))} it "
          f"completes {count(subset(a,pose=False))}. An observed failure can combine pose error, "
          "a change of approach, low-level contact and limitations of the mechanism. "
          "E estimates the change when accurate geometry is supplied to the same control law. "
          "The exact E and M paths are identical on every paired start. "
          "A does not receive the exact E path.","",
          "## Every failed depth-guided request","",
          "| Action | Scene | Known E | Predicted clearance, mm | Reported flags | Record |",
          "|---|---|---|---:|---|---|"]
    for exact,seen in pairs(rows):
        if seen["accepted"]:
            continue
        gap=seen["planned_gap_mm"]
        status=seen["flags"]
        if (seen["peak_N"] or 0)>10:
            status+=f" excess {seen['peak_N']:.1f} N"
        gap="—" if gap is None else f"{gap:.2f}"
        out.append(f"| {label(seen['task'])} | {seen['cell']} | {'pass' if exact['accepted'] else 'miss'} | "
                   f"{gap} | {status.strip()} | `{seen['run']}` |")
    losses=[v for u,v in pairs(rows) if u["accepted"] and not v["accepted"]]
    sides=[v for v in losses if "side_return" in v["contact"]]
    assert len(losses)==9 and len(sides)==5
    assert sorted(r["task"] for r in sides)==["bin","bin","cupboard","cupboard","plate"]
    mug,=subset(losses,task="mug")
    bowl,=subset(losses,task="bowl")
    assert not mug["warning"] and not bowl["warning"]
    out+=["","## Which changes could recover the nine lost actions?","",
          "Five wrist housings hit a side return despite good target estimates. Both cupboard "
          "requests used arm A, where E had switched to B. The bin and plate lost the high "
          "approach. All five plans assumed an open work area. Test whether the same depth "
          "frame can supply the missing wall geometry before changing the wrist.","",
          f"The mug drifted {mug['drift_mm']:.2f} mm against an 8 mm limit with a "
          f"{mug['sensor_gap_mm']:.1f} mm grip. The bowl completed placement but reached "
          f"{bowl['peak_N']:.2f} N excess load. A finger presence signal cannot distinguish "
          "either problem. The other losses were a rack refusal and a palm brush carrier "
          "strike on the handle. The rigid sponge also misses every known-geometry wipe. "
          "Test [real pad compliance](../hardware/dry-pad.md) before judging that motion.","",
          "| Control | Frames lost / sent | Longest gap, ms | Passes at 4 mm screened gap |",
          "|---|---:|---:|---:|"]
    for k in ("E","A"):
        t=subset(rows,mode=k,executed=1)
        out.append(f"| {k} | {count(t,'frames_lost'):,} / {count(t,'frames_sent'):,} | "
                   f"{max(v['longest_gap_ms'] for v in t):.1f} | {count(subset(t,screen_mm=4.))}/75 |")
    out+=["","The command gap excludes the fixed delay. All five side strikes had "
          "4 mm predicted clearance, the screen maximum. A larger threshold cannot "
          "protect against a missing obstacle."]
    return "\n".join(out+contact_section(g,rows))+"\n"


def contact_section(g,rows):
    out=["","## Did the fingers notice?","",
         "The command channel has delay and loss. The local observer samples the binary "
         "strips and opening directly, without transport delay. This deviates from the "
         "intended delayed observation. Use those local signals for a shadow "
         "warning at grip or carry. Score against actual target contact by the "
         "commanded pair on each required hand for at least 90% of the final 120 ms "
         "of grip and at least 90% of carry. A release warning means any sensed "
         "contact in the final 300 ms. These signals did not change the motion.","",
         "| Mode | Ran | Contact misses | Warned | Caught | False alarms | Missed | Release warning | False clear |",
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for mode in "EA":
        out.append(f"| {mode} | "+" | ".join(map(str,sensor_stats(rows,mode)))+" |")
    out+=["","A pair can retain an item that slides, hits clutter, carries too much "
          "load or misses its destination. Binary strips also lack object identity. "
          "The comparison above concerns target contact only. Inspect each warning, "
          "missed contact and false assurance separately.","",
          "During three of the six target contact failures, the plate and both bin cases, "
          "the strips indicated a continuous purchase. The zero opening flags all three. "
          "The five side impacts already happened before the contact check. Earlier "
          "monitoring and a controlled stop are still needed.",""]
    for r in rows:
        if r["warning"] is None or not (r["retention_miss"] or r["warning"] or not r["sensor_clear"] or not r["free"]):
            continue
        out.append(f"- `{r['run']}` {label(r['task'])} · {r['cell']} · {r['mode']}. "
                   f"Grip {r['sensor_grip']:.3f} sensed and {r['acquired_ms']/120.:.3f} actual. "
                   f"Carry {r['sensor_present']:.3f} and {r['carry_fraction']:.3f}. "
                   f"Opening {r['sensor_gap_mm']:.1f} mm. Warning {bool(r['warning'])}. "
                   f"Released {r['sensor_clear']} sensed and {r['free']} actual.")
    originals=selected(g["sightmove"])
    assert len(g["sightfilm"])==len(originals)
    frames=sum(r["graphics"]["samples"] for r in g["sightfilm"])
    out+=["","## Evidence","",
          f"The [continuous recordings](sightfilm.json) contain {len(originals)} complete attempts, "
          f"{frames:,} frames in total. Record the first eligible A examples and executable E "
          "counterparts in source order within each category. Select failures with measured "
          "target contact. A refusal has no footage. All program inputs, events and metrics "
          "are checked against the sources. The [paired edit](sight_cut.json) shows all "
          "ten time series and the starting depth frames. Peak drift in the cut is sampled "
          "at video rate. Use the 200 Hz records for decisions. "
          f"Replay `python -m robot.run replay {originals[0]['id']}`. "
          "Rebuild these tables and figure using `python -m scripts.sight_report`. The source "
          "pass column below precedes any additional excess-load exclusions.","",*sources(g)]
    return out


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        data=results(g)
        for name,table in zip(TABLES,data,strict=True):
            write_table(E/(name+".csv"),table)
        panel(*data)
        (E/"sight.md").write_text(report(g,*data))
