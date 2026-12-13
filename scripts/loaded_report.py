"""F34j. One transmission and two fingertip shapes across the non-cloth work."""
from collections import Counter
import numpy as np

from robot.storage import Budget
from robot.run import expand
import json
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources

INPUTS="loadedhand"
TASKS=("Stick","Level","Bevel","Counter","Load","Unload","Sink")
FACES=("Full","Step")
MODES=("M","E","A")


def task(c):
    if c["task"]!="floor":
        return c["task"].title()
    return "Stick" if c["tool"]=="stick" else ("Bevel" if c["rise"] else "Level")


def context(c):
    return {**{k:v for k,v in c.items() if k not in ("origin_case","cutback","mode","shoe","size_trace","series")},
            "series":{k:v for k,v in c["series"].items() if k!="plant"}}


def entry(r):
    c=r["initial"]
    m=r["metrics"]
    j=list(m["jaw_drive"].values())
    h=m.get("rim",{})
    z=m.get("support",{})
    u=m.get("witness",{})
    d=m["deepest"]
    def highest(k):
        return max(a[k] for a in j)
    return dict(id=r["id"],ordinal=r["case"],seed=r["seed"],task=task(c),mode=r["mode"],
                face=FACES[int(c.get("cutback")==.014)],motor=c["series"]["plant"].upper(),
                passed=r["outcome"]=="pass",events=" ".join(r["events"]),
                duration_s=m["duration_s"],slip_mm=m["slip_mm"],tip_mm=m["tip_mm"],
                wrist_N=m["wrist_N"],wrist_Nm=m["wrist_Nm"],wheel_slip_mm=m["wheel_slip_mm"],
                duty_ratio=m["duty_ratio"],active_duty=m.get("active_duty"),reach_min_mm=m["reach_min_mm"],
                shaft_mm_s=highest("speed_mm_s"),slider_mm_s=highest("slider_mm_s"),
                drive_curve=highest("curve"),drive_Nm=highest("peak_Nm"),rms_Nm=highest("rms_Nm"),
                spring_N=highest("peak_N"),spring_mm=highest("deflection_mm"),
                grip_ratio=m.get("grip_ratio"),p05=z.get("ratio_p05"),min_ratio=z.get("ratio_min"),
                pad_N=z.get("peak_pad_N"),gap_mm=h.get("bound_mm"),guide_N=h.get("guide_N"),
                depth_mm=d["mm"],pair=" ".join(d["pair"]),at_s=d["t"],witness_mm=u.get("violation_mm"),
                early_fast_mm=m.get("early_fast_mm"),late_fast_mm=m.get("late_fast_mm"),
                brush_N=max(m["brush_peak_N"]) if "brush_peak_N" in m else None,
                retries=r["retries"],interventions=r["interventions"],wall_s=r["wall_s"],
                worker_mib=r["worker_peak_kib"]/1024)


def observations(g):
    data=g["loadedhand"]
    assert len(data)==240
    inputs=expand(json.loads((E/"configs/loadedhand.json").read_text())["settings"])
    for i in range(0,len(data),12):
        cells=data[i:i+12]
        start=context(inputs[i])
        assert all(context(inputs[r["case"]])==start for r in cells)
        assert [(r["mode"],r["initial"].get("cutback"),r["initial"]["series"]["plant"]) for r in cells]==[
                 (mode,d,p) for mode in MODES for d in (None,.014) for p in ("m1","m6")]
    rows=[entry(r) for r in data]
    assert len(set(r["seed"] for r in rows))==20
    return rows


def paired(rows,by):
    """Within the same seed change one factor. Lower slip and speed are preferred."""
    for field,levels in [("face",FACES),("motor",("M1","M6")),("mode",("M","E")),("mode",("E","A"))]:
        def pairs(level):
            return {tuple(r[k] for k in ("seed","mode","face","motor") if k!=field):r
                    for r in rows if r[field]==level and (not by or r["mode"]==by)}
        if field=="mode" and by:
            continue
        a,b=map(pairs,levels)
        assert a.keys()==b.keys()
        for k,r in a.items():
            s=b[k]
            delta={f"delta_{metric}":s[metric]-r[metric] if r[metric] is not None else None
                   for metric in ("slip_mm","slider_mm_s","gap_mm","p05","spring_N","duty_ratio","tip_mm")}
            yield dict(first=r["id"],second=s["id"],task=r["task"],mode=by or "All",
                       factor=field,change=" → ".join(levels),rescued=s["passed"] and not r["passed"],
                       lost=r["passed"] and not s["passed"],**delta)


def plot(g):
    rows=observations(g)
    fig,(a,b,d)=plt.subplots(1,3,figsize=(13.8,5.6),gridspec_kw={"width_ratios":[1,1,1]})
    fig.subplots_adjust(left=.077,right=.975,bottom=.20,top=.75,wspace=.36)
    fig.suptitle("The loaded hand   /   Where the grip runs out of margin",x=.033,y=.967,ha="left",weight="bold",size=18)
    fig.text(.034,.853,"240 assisted simulations     •     20 starts, two face shapes, two drive models, three observation modes     •     3.3.7 CPU at 4 kHz")
    matrix=np.empty((7,3))
    for i,t in enumerate(TASKS):
        for j,mode in enumerate(MODES):
            sel=[r for r in rows if r["task"]==t and r["mode"]==mode]
            n=sum(r["passed"] for r in sel)
            matrix[i,j]=n/len(sel)
            a.text(j,i,f"{n}/{len(sel)}",ha="center",va="center",color="#ffffff" if n==len(sel) else "#283246",weight="bold")
    from matplotlib.colors import ListedColormap
    a.imshow(matrix==1.,cmap=ListedColormap(["#f4ddca",COLORS[0]]),vmin=0,vmax=1,aspect="auto")
    a.set_xticks(range(3),["Known","Tracking","Depth"])
    a.set_yticks(range(7),TASKS)
    a.set_title("Task screens passed",pad=14)
    for ax,task_name,key,limit,title,ylabel in [(b,"Unload","gap_mm",2.,"Dishwasher return","Guide clearance bound (mm)"),
                                            (d,"Sink","slider_mm_s",40.,"Brush fixture","Peak slide speed (mm/s)")]:
        ax.axhline(limit,ls="--",lw=1,c=COLORS[1])
        for i,p in enumerate(paired([r for r in rows if r["task"]==task_name],None)):
            if p["factor"]!="face":
                continue
            first,second=[next(r for r in rows if r["id"]==p[k]) for k in ("first","second")]
            x=MODES.index(first["mode"])+.095*(i%4-1.5)
            y=[r[key] for r in (first,second)]
            ax.plot([x-.023,x+.023],y,color="#90a5af",lw=1.5)
            for j,v in enumerate(y):
                ax.plot(x+(-.023,.023)[j],v,"os"[j],c=COLORS[2*j],ms=5,mec="white",mew=.5)
        ax.set_xticks(range(3),["Known","Tracking","Depth"])
        ax.set_title(title,pad=14)
        ax.set(ylabel=ylabel,xlim=(-.42,2.42),ylim=(0,ax.get_ylim()[1]*1.06))
    fig.text(.036,.058,"Matched points     ●  Full face      ■  Stepped face        /        Each line keeps the same seed and motor. Dashed lines show the 2 mm minimum and 40 mm/s maximum.",fontsize=9.5)
    save(fig,"loaded")

def matched_table(rows):
    ps=list(paired(rows,None))
    assert len(ps)==400
    for mode in (None,*MODES):
        group=ps[240:] if mode is None else list(paired(rows,mode))
        for factor in dict.fromkeys(p["change"] for p in group):
            cases=[p for p in group if p["change"]==factor]
            def signs(k):
                delta=[p["delta_"+k] for p in cases if p["delta_"+k] is not None]
                counts=Counter(np.sign(d) for d in delta)
                return "/".join(str(counts[i]) for i in (-1,0,1))
            yield (f"| {mode or 'Across'} | {factor} | {len(cases)} | {sum(p['rescued'] for p in cases)} | "
                   f"{sum(p['lost'] for p in cases)} | {signs('slip_mm')} | {signs('slider_mm_s')} | "
                   f"{signs('gap_mm')} | {signs('p05')} |")


def report(g):
    rows=observations(g)
    write_table(E/"loaded.csv",rows)
    write_table(E/"loaded_pairs.csv",list(paired(rows,None)))
    plot(g)
    bad=[r for r in rows if not r["passed"]]
    def extreme(k,fn=max):
        return fn(r[k] for r in rows if r[k] is not None)
    notes=["# Can one gripper drive cover the other chores?","",
        "[240 scored simulations](loaded.csv) · [400 matched contrasts](loaded_pairs.csv) · [Release audit](wash.md)","",
        "![Screen results and paired clearance and slide speeds](figures/loaded.svg)","",
        "## F34j · repeat the earlier task matrix","",
        f"The same spring drive passed {len(rows)-len(bad)} of {len(rows)} simulation screens.",
        "The comparison uses twenty development starts. Eight involve",
        "a switch on a synthetic stick vacuum. Each start crosses both",
        "tips, both motor models and the three evaluation modes.",
        "These observations reuse locations, objects and approximations.",
        "The physical tools and endurance remain untested.","",
        "All floor tools start on a passive rest. The scrub implement",
        "and cup start on a calibrated counter. The rack has a manual",
        "sleeve and the plate starts upright. The sink uses sprung",
        "brush rails and locating trays. Keep these assisted results",
        "separate from free pickup and hand-held washing. The full and",
        "stepped hands both have an 8 mm rounded nose. The 14 mm",
        "shoulder shortens the wide portion of the stepped face.",
        "Each start uses an open grip, the loaded actuator and the",
        "same MuJoCo 3.3.7 solver at 4 kHz and 1 nm tolerance.","",
        "| Task | Mode | Pass | Worst slip mm | Peak wrist N m | Minimum tip reserve mm | Peak slide mm/s | Largest duty ratio |",
        "|---|---|---:|---:|---:|---:|---:|---:|"]
    for task_name in TASKS:
        for mode in MODES:
            z=[r for r in rows if r["task"]==task_name and r["mode"]==mode]
            n=sum(r["passed"] for r in z)
            notes+=[f"| {task_name} | {mode} | {n}/{len(z)} | {max(r['slip_mm'] for r in z):.3f} | "
                  f"{max(r['wrist_Nm'] for r in z):.3f} | {min(r['tip_mm'] for r in z):.2f} | "
                  f"{max(r['slider_mm_s'] for r in z):.3f} | {max(r['duty_ratio'] for r in z):.3f} |"]
    notes+=["","M uses known state. E introduces execution error. A uses",
        "the synthetic depth observations available to its planner.",
        "Duty uses the complete motion. On floor strokes the active",
        f"section alone reached {extreme('active_duty'):.3f}. Maximum wrist force was",
        f"{extreme('wrist_N'):.2f} N, wheel slip {extreme('wheel_slip_mm'):.3f} mm and reach reserve",
        f"at least {extreme('reach_min_mm',min):.2f} mm. The switch moved up to",
        f"{extreme('early_fast_mm'):.3f} mm early and {extreme('late_fast_mm'):.3f} mm late against a 1.8 mm gate.","",
        "## Matched effects","",
        "Entries are counts of decrease / equality / increase at",
        "logged precision, including failed tasks. Higher clearance",
        "and measured retention are desirable. Gap compares only",
        "rack transfers. P05 compares all dish transfers. Rescue",
        "and loss are flips in the complete task screen. The CSV",
        "gives second minus first for every paired metric and both",
        "source IDs. None of these contrasts is a fresh holdout.","",
        "| Mode | Change | Pairs | Rescue | Loss | Slip | Peak slide | Gap | P05 |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",*matched_table(rows),"",
        "## Limits reached","",
        f"Minimum nominal static retention was {extreme('grip_ratio',min):.3f} times gravity.",
        f"The least fifth percentile using measured pad reactions was {extreme('p05',min):.3f}",
        f"against 1.5. The minimum individual ratio was {extreme('min_ratio',min):.3f}. A favorable",
        "static ratio cannot certify torsion, moving rim slip or release.",
        f"Pad reactions peaked at {extreme('pad_N'):.2f} N. The spring reached",
        f"{extreme('spring_N'):.3f} N of 36 N and {extreme('spring_mm'):.3f} mm of 3 mm. The",
        f"31.5 N command is distinct from the transient spring reaction.",
        f"Shaft speed reached {extreme('shaft_mm_s'):.3f} mm/s, under the 40 mm/s gate.",
        f"Maximum torque reached {extreme('drive_Nm'):.3f} N m, RMS up to",
        f"{extreme('rms_Nm'):.3f} N m and peak fraction of the assumed torque-speed",
        f"curve {extreme('drive_curve'):.3f}. Verify against a loaded motor and encoder.","",
        f"The smallest 200 Hz guide bound was {extreme('gap_mm',min):.3f} mm.",
        f"Peak measured guide reaction was {extreme('guide_N'):.3f} N.",
        "A failed margin alone does not establish collision. Test",
        "longer stems with the extra mass charged to both arms.",
        f"The largest contact depth anywhere was {extreme('depth_mm'):.3f} mm against",
        "the 5 mm inspection flag. No pair broke the constructive",
        "depth bound. Direction checks remain essential. The brush",
        "spike on case 173 needs the F37c review. The four slider",
        "overruns exceed the instantaneous limit regardless of averages.","",
        "| Failed run | Seed | Mode | Face | Motor | Slip mm | Guide bound mm | Slider mm/s | Flags |",
        "|---|---:|---|---|---|---:|---:|---:|---|"]
    for r in bad:
        gap=f"{r['gap_mm']:.3f}" if r["gap_mm"] is not None else "—"
        notes+=[f"| {r['id']} | {r['seed']} | {r['mode']} | {r['face']} | {r['motor']} | "
                f"{r['slip_mm']:.3f} | {gap} | {r['slider_mm_s']:.3f} | {r['events']} |"]
    notes+=["","## Resources","",
        f"The CPU spent {sum(r['wall_s'] for r in rows)/3600:.2f} aggregate worker-hours on completed paths,",
        f"with median {np.median([r['wall_s'] for r in rows]):.1f} s per motion, maximum {extreme('wall_s'):.1f} s",
        f"and peak {extreme('worker_mib'):.1f} MiB per worker. Parallel workers overlap.",
        f"Logged {sum(r['interventions'] for r in rows)} interventions and {sum(r['retries'] for r in rows)} in-motion retries.",
        "Interrupted attempts remain in the source table. Rebuild with",
        "`python -m scripts.loaded_report`. The numerical flag column",
        "below uses the shared simulation event list. The individual",
        "gripper checks and numerical concerns are reported above.","",*sources(g)]
    (E/"loaded.md").write_text("\n".join(notes)+"\n")


if __name__=="__main__":
    with Budget().reserve(18_000_000):
        style()
        report(groups(INPUTS))
