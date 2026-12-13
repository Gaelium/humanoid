"""F38b and c. Separate passive wrist changes from motor authority and command changes."""
import numpy as np

from robot.storage import Budget
from robot.wrist_load import AUDIT_FLAGS,Plant,RATIOS,TRAVEL
from robot.rack import STALL,NO_LOAD
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.loaded_report import task
from scripts.wrist_inertia import MATCH,trials as passive
from scripts.wrist_gears import trials as geared,intermediate
from scripts.wrist_timing import trials as timed,choose,challenge

INPUTS="wristlimit wristbevel wristmass wristgear wristmid wristtime wristother wristslow"
GEARS=("stock","pair","mid","near","three")
TASKS=("Stick","Level","Bevel")
TYPES=("Prior","Inertia","Losses","Stock","40/40","42/38","43/37","44/36")
CONTROL=(*AUDIT_FLAGS,"motor_travel")


def entry(r,original):
    c,m=r["initial"],r["metrics"]
    spec=c.get("wrist_plant")
    i=c["wrist_case"]
    assert original["initial"]["wrist_case"]==i and c["mode"]==original["mode"]
    controls={k:v for k,v in c.items() if k not in ("wrist_plant","park_down","tempo")}
    assert controls=={k:v for k,v in original["initial"].items() if k not in ("park_down","tempo")}
    factor=round(c["tempo"]/original["initial"]["tempo"],4)
    p=Plant(**spec) if spec else None
    k=0 if p is None else 1+int(p.losses) if p.gears is None else 3+GEARS.index(p.gears)
    if p:
        assert c["series"]["plant"]==p.model
    assert c["rail"] and c["swap"] and c["design"]=="packed155"
    axes=m["wrist_audit"]["axes"]
    issues=[e for e in r["events"] if e not in CONTROL]
    def high(field):
        return max(z[field] for z in axes.values())
    def worst(field):
        return min(axes,key=lambda a:-axes[a]["demand"]["split"][field])
    def largest(law,key,share="split"):
        return max(z[law][share][key] for z in axes.values())
    def min_room(key):
        return min(z[key] for z in axes.values()) if k>=3 else None
    ratio=RATIOS if p is None else p.ratio
    extra={}
    for j,name in enumerate(("yaw","pitch","roll")):
        for hand in "ab":
            axis=hand+name
            a=axes[axis]
            assert abs(a["ratio"]-ratio[j])<1.e-6
            extra[axis+"_cap_Nm"]=a["limit_Nm"]
            extra[axis+"_request_Nm"]=a["requested_Nm"]
            extra[axis+"_clip_ms"]=a["clipped_ms"]
            split=a["demand"]["split"]
            assert abs(abs(split["torque_at_Nm"]/STALL+split["speed_at_rad_s"]/NO_LOAD)-split["duty"])<2.e-6
            if name=="yaw":
                for key in ("peak_Nm","speed_at_rad_s","torque_at_Nm","at_s","duty","shaft_rad_s"):
                    extra[axis+"_"+key]=split[key]
            if k>=3:
                assert a["home_rad"]==p.home[j]
                assert a["limit_Nm"]<=3.*ratio[j]+1.e-6
                assert a["limit_Nm"]>=2.85*ratio[j]-1.e-6
        extra[name+"_ratio"]=ratio[j]
        extra[name+"_J"]=p.passive(j,0.)[0] if p else (.009,.009,.006)[j]
    split=worst("peak_Nm")
    voltage=worst("duty")
    z=axes[split]
    changed=c.get("park_down",0.)<0
    label=TYPES[k]
    return dict(id=r["id"],source=original["id"],task=task(c),wrist_case=i,plant=label,mode=r["mode"],
        factor=factor,tempo=c["tempo"],retries=r["retries"],interventions=r["interventions"],
        motor=c["series"]["plant"].upper(),face="Step" if "cutback" in c else "Full",
        reduced=changed,park_bias_mm=1000*(c["stand_down"]+c["park_down"]) if c.get("stand_down") else None,
        task_pass=not issues,drive_pass=not set(CONTROL).intersection(r["events"]),passed=r["outcome"]=="pass",
        events=" ".join(r["events"]),task_events=" ".join(issues),
        limit_hit="wrist_clamp" in r["events"],equal_ok="wrist_equal" not in r["events"],
        split_ok="wrist_split" not in r["events"],peak_axis=split,peak_phase=z["peak_phase"],
        peak_s=z["peak_s"],voltage_axis=voltage,voltage_s=axes[voltage]["demand"]["split"]["at_s"],
        requested_Nm=high("requested_Nm"),excess_Nm=high("excess_Nm"),clipped_ms=high("clipped_ms"),
        park_clipped_ms=high("park_clipped_ms") if p else None,applied_peak_Nm=largest("applied","peak_Nm"),
        demand_peak_Nm=largest("demand","peak_Nm"),applied_duty=largest("applied","duty"),
        demand_duty=largest("demand","duty"),rms_Nm=largest("applied","rms_Nm"),
        over_ms=largest("demand","adverse_ms"),position_room_rad=min_room("position_room_rad"),
        command_room_rad=min_room("command_room_rad"),peak_spring_N=max(a["peak_N"] for a in m["jaw_drive"].values()),
        ground_park=m["ground_by_phase"]["Park"],housing_mm=min(a["mm"] for a in m["housing"].values()),
        **{n:m.get(n) for n in ("active_duty","duty_ratio","speed_ratio","slip_mm","tip_mm","loss_ms",
                    "contact","park_mm","park_deg","end_mm","early_fast_mm","late_fast_mm","trigger_fraction",
                    "trigger_end_mm","wheel_slip_mm","wrist_Nm","wrist_N","duration_s")},**extra)


def results(g):
    original={r["initial"]["wrist_case"]:r for r in g["wristlimit"]+g["wristbevel"]}
    assert set(original)=={j+i for j in MATCH for i in (0,4,8)}
    assert [r["initial"] for r in g["wristmass"]]==list(passive())
    assert [r["initial"] for r in g["wristgear"]]==list(geared())
    assert [r["initial"] for r in g["wristmid"]]==list(intermediate())
    assert [r["initial"] for r in g["wristtime"]]==list(timed())
    assert [r["initial"] for r in g["wristother"]]==list(challenge(choose(g["wristtime"])))
    assert [r["initial"] for r in g["wristslow"]]==list(challenge(1.4))
    return [entry(r,original[r["initial"]["wrist_case"]]) for n in INPUTS.split() for r in g[n]]


def subset(rows,plant,reduced=False,factor=1.):
    z=[r for r in rows if r["plant"]==plant and r["mode"]=="M" and r["factor"]==factor
       and (r["reduced"]==reduced or r["task"]=="Stick")]
    assert sorted(r["wrist_case"] for r in z)==list(MATCH)
    return z


def plot(g):
    rows=[r for r in results(g) if r["mode"]=="M" and r["factor"]==1.]
    fig,axes=plt.subplots(2,3,figsize=(14.7,8.7))
    fig.subplots_adjust(top=.807,left=.072,right=.973,bottom=.195,hspace=.52,wspace=.32)
    fig.suptitle("Gear reduction can protect the wrist and change the grip",size=18,x=.034,y=.96,ha="left",weight="bold")
    fig.text(.035,.897,"Known state    /    Four starts per tool route    /    Same 155 mm jaws and two paired motor estimates    /    4 kHz integration")
    fields=(("demand_peak_Nm","Larger motor at 60% load","Peak requested (N m)",2.),
            ("demand_duty","Larger motor voltage","Peak fraction of bus",.79),
            ("clipped_ms","Time at joint limit","Worst axis (ms)",None),
            ("slip_mm","Grip drift","Maximum (mm)",10.),
            ("position_room_rad","Travel left at motor","Worst position (rad)",0.),
            ("contact","Floor contact","Fraction of stroke",.98))
    for ax,(key,title,unit,limit) in zip(axes.flat,fields,strict=True):
        for i,label in enumerate(TYPES):
            for group,taskname in enumerate(TASKS):
                for r in rows:
                    if r["task"]!=taskname or r["plant"]!=label or r[key] is None:
                        continue
                    x=i+(group-1)*.235+(r["wrist_case"]%4-1.5)*.027
                    color=COLORS[(2,0,1)[group]]
                    ax.plot(x,r[key],"s" if r["reduced"] else "o",ms=4.4,
                            mfc=color if r["passed"] else "white",mec=color,mew=1.1)
        if limit is not None:
            ax.axhline(limit,c="#76626a",ls="--",lw=1.)
        ax.axvline(2.5,color="#a0aeb7",lw=.8)
        ax.set(title=title,ylabel=unit,xticks=range(len(TYPES)),xlim=(-.5,len(TYPES)-.5))
        ax.set_xticklabels(TYPES,fontsize=9.,rotation=20)
    for k,name in enumerate(("Stick vacuum","Level mop","Bevel mop")):
        fig.text(.035+.113*k,.103,name,weight="bold",color=COLORS[(2,0,1)[k]],fontsize=9.2)
    fig.text(.399,.103,"Circle   original park     /     Square   less pressure     /     Solid   all gates pass",fontsize=9.2)
    fig.text(.035,.047,"First three isolate inertia and drag. Stock adds the motor cap and travel. Last four change pitch and roll as well, with the indicated yaw teeth.",fontsize=9.)
    save(fig,"plant")

def turnplot(rows):
    fig,axes=plt.subplots(2,2,figsize=(12,7.9))
    fig.subplots_adjust(left=.083,right=.972,top=.813,bottom=.166,hspace=.48,wspace=.245)
    fig.suptitle("The vacuum needs torque below. The mop needs speed above.",weight="bold",
                 size=17,x=.031,y=.955,ha="left")
    fig.text(.033,.88,"Known state    /    Same arm positions, full parking pressure    /    Demands on the motor taking 60% of each pair's load")
    labels=["40/40","42/38","43/37","44/36","×1.20","×1.40"]
    data=[subset(rows,label) for label in labels[:4]]+[subset(rows,"44/36",factor=q) for q in (1.2,1.4)]
    for ax,(key,title,unit,limit) in zip(axes.flat,[
        ("ayaw_peak_Nm","A · lower hand yaw","Peak torque (N m)",2.),
        ("byaw_peak_Nm","B · upper hand yaw","Peak torque (N m)",2.),
        ("ayaw_duty","A · lower hand yaw","Maximum bus fraction",.79),
        ("byaw_duty","B · upper hand yaw","Maximum bus fraction",.79)],strict=True):
        for j,z in enumerate(data):
            for r in z:
                k=TASKS.index(r["task"])
                x=j+.222*(k-1)+.035*(r["wrist_case"]%4-1.5)
                c=COLORS[(2,0,1)[k]]
                ax.plot(x,r[key],"o",mfc=c if r["passed"] else "white",mec=c,ms=5.,mew=1.1)
        ax.axhline(limit,lw=1.,ls="--",c="#76626a")
        ax.axvline(3.5,color="#8599a3",lw=.8)
        ax.set(title=title,xticks=range(6),xticklabels=labels,xlim=(-.5,5.5),ylabel=unit)
    for k,name in enumerate(("Stick vacuum","Level mop","Bevel mop")):
        fig.text(.035+.13*k,.090,name,weight="bold",color=COLORS[(2,0,1)[k]],fontsize=9.2)
    fig.text(.447,.090,"Open   at least one gate failed     /    Solid   all gates pass",fontsize=9.2)
    fig.text(.035,.038,"First four settings vary yaw teeth. Last two use 44/36 with a longer stroke. Dashed lines mark motor limits. Pitch 44/20 and roll 44/34 throughout.",fontsize=9.)
    save(fig,"turnload")


def report(g):
    rows=results(g)
    assert len(rows)==216
    write_table(E/"plant.csv",rows)
    plot(g)
    turnplot(rows)
    def worst(z,key,func=max):
        return func(r[key] for r in z if r[key] is not None)
    def val(z,key,func=max):
        return f"{worst(z,key,func):.3f}"
    def n(z,k="passed"):
        return f"{sum(r[k] for r in z)}/{len(z)}"
    def line(z,name):
        p=lambda k:val(z,k)
        return (f"| {name} | {n(z,'task_pass')} | {n(z,'drive_pass')} | {n(z)} | {p('clipped_ms')} | "
                f"{p('demand_peak_Nm')} | {p('demand_duty')} | {p('slip_mm')} | {p('active_duty')} |")
    head=["| Wrist | Task | Drive | Both | Clip ms | Motor N m | Voltage | Slip mm | Active duty |",
          "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    lines=["# What limits the tool turn?","",
        "![Torque, voltage, clip, slip, travel and contact](figures/plant.svg)","",
        "## F38b and F38c · assisted tool stands","",
        "Repeat the [wrist diagnostic](wrist.md) on the same rail and heel",
        "stand motions with two motor fits and two jaw shapes. Each",
        "group contains a stick vacuum, a level mop and a bevel mop,",
        "four starts each. These are development examples with assumed",
        "tools and known state. The mode tables separate execution and",
        "autonomy checks. No new household or friction distribution.","",
        "The first two changes replace wrist inertia and then passive",
        "losses. Two motor estimates from [the pendulum](../design/pendulum.md)",
        "give 2 J r² at ratio r. Viscous and dry friction refer through",
        "r² and r, respectively. They are hypotheses about a different",
        "motor sample. The M6 drag is a lower bound. The 24 compiled",
        "changes keep all controls, clips, random draws and joint limits.",
        "The tests check the full XML after removing the modified passive",
        "fields on each pair of arms.","",
        "Stock adds a 60% motor share clip and a one-turn bound at the",
        "prior ratios. The next four rows use 44/20 pitch, 44/34 roll",
        "and the listed yaw teeth. Use 0.90 efficiency, 2 N m pulses,",
        "the manufacturing draw and an ideal internal position loop.",
        "The last two rows use 44/36 with longer working strokes.",
        "Approach and parking times stay fixed.","",*head]
    for key in TYPES:
        lines.append(line(subset(rows,key),key))
    for factor in (1.2,1.4):
        lines.append(line(subset(rows,"44/36",factor=factor),f"44/36 ×{factor:.2f}"))
    lines+=["","Task includes all existing motion and gripper checks. Drive",
        "checks wrist clipping, electrical envelope for requested and",
        "applied effort at both load splits, and available travel where",
        "modeled. Clip is the worst single-axis total above its joint",
        "limit. The last four columns give worst requested shaft torque,",
        "simultaneous voltage fraction, hand slip and active RMS ratio.",
        "One can fail the drive check while completing a motion. Torque",
        "beyond the modeled clip is requested by the loop. The motor",
        "does not deliver that effort.","",
        "## Retain pressure, change timing","",
        "![Upper and lower hand yaw by gear ratio and timing](figures/turnload.svg)","",
        "With the replacement losses, pitch needs as much as "+
            val(subset(rows,"Losses"),"bpitch_request_Nm")+" N m.",
        "The added pitch reduction clears the pitch clip. At stock yaw,",
        "the lower hand reaches its limit on each vacuum turn. The",
        "higher reduction avoids that failure but worsens upper yaw",
        "voltage on the mop. In the original 44/36 bevel test at",
        "19.05 s the motor needs about 0.891 of the supply. The gate",
        "is 0.79. Pressure reduction alone cannot correct this turn.","",
        "| Yaw | Vacuum | Level | Bevel | Mops at 3 mm | Ground failures at 3 mm |",
        "|---|---:|---:|---:|---:|---:|"]
    for key in TYPES[3:]:
        z=subset(rows,key)
        low=[r for r in rows if r["plant"]==key and r["reduced"]]
        counts=" | ".join(n([r for r in z if r["task"]==t]) for t in TASKS)
        lines.append(f"| {key} | {counts} | {n(low) if low else '—'} | "
                     f"{sum('ground' in r['events'].split() for r in low) if low else '—'} |")
    factor=choose(g["wristtime"])
    selected=[r for r in rows if r["factor"]==factor]
    assert len(selected)==36
    lines+=["","All mop starts in the first three outcome columns retain",
        "the 6 mm return bias. Only the final two columns use the",
        "reduced 3 mm command. Pressure changes were tested only on",
        "the original three alternatives. The added ratios followed",
        "partial results. The subsequent timing tests were chosen",
        "after inspecting all yaw comparisons.","",
        f"## Selected factor {factor:.2f} · full 36-start check","",*head]
    for name in TASKS:
        for mode in ("M","E","A"):
            z=[r for r in selected if r["task"]==name and r["mode"]==mode]
            assert len(z)==4
            lines.append(line(z,f"{name} {mode}"))
    lines+=["","M is the known-state reference. E adds sensed execution.",
        "A uses the simulated observation path. Every trial uses the",
        "same provisional plant. Nominal vacuum time grows by 2.68 s",
        "and mop time by 3.35 s. The unchanged approach and return",
        "can still fail. These timings exclude any retries.","",
        f"Overall {n(selected)} cleared all checks. Minimum remaining",
        f"shaft angle {val(selected,'position_room_rad',min)} rad on motion and",
        f"{val(selected,'command_room_rad',min)} rad on command. Peak shaft RMS",
        f"{val(selected,'rms_Nm')} N m. Minimum tipping margin {val(selected,'tip_mm',min)} mm.",
        f"Minimum floor contact {val(selected,'contact',min)}, peak return error",
        f"{val(selected,'park_mm')} mm, peak contact loss {val(selected,'loss_ms')} ms.",
        f"Interventions {sum(r['interventions'] for r in selected)}, retries {sum(r['retries'] for r in selected)}.",""]
    for r in selected:
        if not r["passed"]:
            lines.append(f"* {r['id']} · {r['task']} {r['mode']} · {r['events']}")
    slower=[r for r in rows if r["factor"]==1.4]
    before={r["wrist_case"]:r for r in selected}
    after={r["wrist_case"]:r for r in slower}
    assert len(before)==len(after)==36 and before.keys()==after.keys()
    lines+=["","## Longer stroke on the same sensed starts","",*head]
    for name in TASKS:
        for mode in ("M","E","A"):
            z=[r for r in slower if r["task"]==name and r["mode"]==mode]
            assert len(z)==4
            lines.append(line(z,f"{name} {mode}"))
    lines+=["","The lower yaw clip appeared only after adding the control",
        "and observation errors to the 1.20 stroke, on M1 vacuums.",
        "The subsequent 1.40 repeats are a follow-up on these starts.",
        "The vacuum stroke now lasts 18.76 s and the mop 23.45 s.",
        "Compare the worst request with the actual joint bound.",
        "The duration columns count integration solves above the clip.","",
        "| Start | Limit N m | 1.20 N m | 1.20 ms | 1.40 N m | 1.40 ms |",
        "|---|---:|---:|---:|---:|---:|"]
    for i,a in sorted(before.items()):
        b=after[i]
        if not a["passed"] or not b["passed"]:
            assert a["ayaw_cap_Nm"]==b["ayaw_cap_Nm"]
            lines.append(f"| {i} {a['mode']} | {a['ayaw_cap_Nm']:.4f} | {a['ayaw_request_Nm']:.4f} | "
                         f"{a['ayaw_clip_ms']:.2f} | {b['ayaw_request_Nm']:.4f} | {b['ayaw_clip_ms']:.2f} |")
    lines+=["",f"At 1.40, {n(slower)} met every gate. The worst requested motor",
        f"needed {val(slower,'demand_peak_Nm')} N m. The worst voltage fraction was {val(slower,'demand_duty')}.",
        f"Minimum shaft angle room was {val(slower,'position_room_rad',min)} rad in motion and",
        f"{val(slower,'command_room_rad',min)} rad on command. Peak active duty ratio {val(slower,'active_duty')}.",
        f"Interventions {sum(r['interventions'] for r in slower)}, retries {sum(r['retries'] for r in slower)}.","",
        "The original response assumes a continuous internal drive.",
        "Next constrain actual voltage with sampled position and speed,",
        "quantize shaft readings and compare clocks. Fit, paired-motor",
        "share, backlash, thermal rejection, current and arm clearances",
        "remain open. No purchase or hardware qualification follows.","",
        "[All 216 motions](plant.csv) include both yaw axes at the",
        "simultaneous voltage peaks, reference and measured margins,",
        "trigger and parking data, and all 36 prior controls. Rebuild",
        "with `python -m scripts.plant_report`.","",*sources(g)]
    (E/"plant.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        style()
        report(groups(INPUTS))
