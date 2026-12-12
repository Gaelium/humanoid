"""Registered package envelope, wet contact and motor-speed comparisons."""
from collections import Counter
import numpy as np

from robot.storage import Budget
from robot import package,rack
from scripts.cloth_report import groups,write_table,style,save,plt,E,COLORS,sources
from scripts.bridge_report import trial,rate,ROUTES
from scripts.shoulder_trials import trials
from scripts.backing_follow import select

INPUTS="packfirst packraise packremote tipreach packfull jawcheck"
AUDIT=(0,9,15,21,27,33,39,31,47,50)
MOTORS=("speed_mm_s","peak_W","curve","coast_ms","driven_ms","outside_ms","rms_Nm","max_mm","peak_Nm")


def checks(g):
    first,high,pilot,tips,full,audit=g.values()
    assert len(full)==60 and len(audit)==10 and len(pilot)==22
    assert [r["initial"] for r in tips]==trials() and select()==[.010,.014]
    for x,y,z in zip(first,high,pilot[:20],strict=True):
        assert x["initial"]|{"bridge":.18}==y["initial"]
        assert x["initial"]|{"remote_yaw":True}==z["initial"]
    for j,i in enumerate(AUDIT):
        x=pilot[20 if i==39 else j]
        a,b=full[i],audit[j]
        assert all(a[k]==x[k] for k in ("metrics","events","initial","assets_sha256"))
        assert a["assets_sha256"]==b["assets_sha256"]
        assert a["initial"]|dict(jaw_drive="audit")==b["initial"]
        assert a["metrics"]=={k:v for k,v in b["metrics"].items() if k!="jaw_drive"}
        assert not a["events"] and b["events"]==["jaw_speed","jaw_free","jaw_power"]


def entry(r):
    q=trial(r)
    c,m=r["initial"],r["metrics"]
    patch=m.get("rim")
    drive=m.get("jaw_drive",{})
    q.update(cutback_mm=1000*c.get("cutback",.018 if c["shoe"]=="stepped" else 0.),
             mast_mm=m.get("mast_mm"),mast_s=m.get("mast_s"),
             remote_yaw=c.get("remote_yaw",False),beam_step_mm=c["bridge"]*1000)
    for k in MOTORS:
        q["drive_"+k]=max((x[k] for x in drive.values()),default=None)
    q.update(rim_s=None,dx_mm=None,dy_mm=None,dz_mm=None,width_mm=None,
             backing_Ns=None,strip_Ns=None,nose_Ns=None)
    if patch and patch.get("displacement_mm"):
        dx,dy,dz=patch["displacement_mm"]
        total,strip,nose=np.sum(patch["normal_impulse_Ns"],axis=0)
        q.update(rim_s=patch["peak_at_s"],dx_mm=dx,dy_mm=dy,dz_mm=dz,
                 width_mm=min(x[0] for x in patch["span_at_peak_mm"]),
                 backing_Ns=total,strip_Ns=strip,nose_Ns=nose)
    return q


def plot(g):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.4,5.3),width_ratios=[.94,1.25])
    fig.subplots_adjust(left=.066,right=.98,wspace=.50,bottom=.215,top=.76)
    fig.text(.04,.912,"Where the rim rests and how quickly the hand moves",fontsize=17,weight="bold")
    fig.text(.04,.836,"Left, the same light wet plate leaves its rack. Right, each point is a peak on one arm in the motor audit.")
    for j,(tag,marker) in enumerate(zip(("M","E","A","M, remote yaw"),("o","s","D","x"))):
        group=g["tipreach"][(j if j<3 else 6)::7]
        a.plot([entry(r)["cutback_mm"] for r in group],[r["metrics"]["slip_mm"] for r in group],
               label=tag,color=COLORS[j],lw=1.5,marker=marker)
    a.axhline(10.,color="#627283",ls="--",lw=1.)
    a.set(xticks=[10,14,18,22],xlabel="Narrow tip projection (mm)",ylabel="Peak plate drift (mm)",ylim=(8.,11.9))
    a.legend(ncol=2,loc="upper left",fontsize=8,frameon=False)
    data=g["jawcheck"]
    for j,arm in enumerate(("a","b")):
        pts=[r["metrics"]["jaw_drive"][arm]["speed_mm_s"] for r in data]
        b.scatter(pts,np.arange(10)+.11*(2*j-1),c=COLORS[j],s=29,marker=["o","s"][j],label="Arm "+arm.upper())
    b.axvline(1000*rack.FREE,color="#627283",ls="--",lw=1.,label="No load")
    b.set(xlim=(-25,775),ylim=(9.7,-.7),yticks=range(10),xlabel="Peak half-gap speed (mm/s)",
          yticklabels=[f"{trial(r)['route']} · {r['mode']} {r['seed']}" for r in data])
    b.legend(loc="center",frameon=False,fontsize=9)
    for ax in (a,b):
        ax.set_axisbelow(True)
        ax.grid(alpha=.18)
    fig.text(.04,.048,"All ten audited commands exceed the motor envelope. A geometry pass alone cannot qualify a transfer.",fontsize=9)
    save(fig,"package")


def result(g):
    checks(g)
    plot(g)
    table=[entry(r) for rows in g.values() for r in rows]
    write_table(E/"package.csv",table)
    notes="""# What fits inside a working gripper?

Ten motions repeated with speed measurement reject the unbounded
jaw motor used for this clearance study. Use these results to
locate interference and compare contact patches only.
All trials are simulated. No motor performance was measured.

![Rim displacement and measured speed](figures/package.svg)

## F30a–c · allow space for the drives

The 151 mm pitch-axis to pad offset leaves room for pitch, roll
and jaw drive envelopes. [Geometry](../robot/package.py) uses
seven motor boxes per wrist, each 45.4 × 38 × 24.8 mm. The pilot
repeats ten commands with both pad profiles. Use the original
251 mm valve approach for the first three rows.

| Assembly | Full R8 | Stepped R8, 18 mm | Minimum housing mm | First interference pairs |
|---|---:|---:|---:|---|""".splitlines()
    for name,label in (("packfirst","120 mm step"),("packraise","180 mm step"),("packremote","120 mm, remote yaw")):
        a=g[name][:20]
        hits=Counter(trial(r)["interference_pair"] for r in a if trial(r)["interference_pair"])
        desc=", ".join(f"{k} ({v})" for k,v in hits.items())
        notes.append(f"| {label} | {rate(a[:10])} | {rate(a[10:])} | {min(trial(r)['mm'] for r in a):.2f} | {desc} |")
    pilot=g["packremote"]
    notes+=["","Raising the housings moved collisions from the palm to the tube.",
            f"Moving the yaw motors {1000*package.REMOTE:.0f} mm toward the elbow cleared that conflict.",
            "The modeled belt cover is 46 mm wide. The extra reach also",
            "brought the opposite upper arm too close to the lift mast.","",
            "| Face | Valve pre-position mm | Mast gap mm | Time s | Outcome |","|---|---:|---:|---:|---|"]
    for j in (6,20,16,21):
        r=pilot[j]
        notes.append(f"| {r['initial']['shoe']} | {1000*r['initial'].get('valve_pre',.251):.0f} | "
                     f"{r['metrics']['mast_mm']:.3f} | {r['metrics']['mast_s']:.3f} | {r['outcome']} |")
    notes+=["","## F29c · shorten the narrow end","",
            "Compare matched unload 24000 in known state using the earlier",
            "arm. Displacements are the tool center relative to the plate,",
            "in plate coordinates at peak drift. Width is the smaller",
            "horizontal span of contacts over 0.05 N across the two pads.",
            "The last columns cover all seven registered starts per shape.","",
            "| Projection mm | Span mm | Δx / Δy / Δz mm | Peak s | Worst mm | Pass |",
            "|---:|---:|---|---:|---:|---:|"]
    for j in range(0,28,7):
        a=g["tipreach"][j:j+7]
        q=entry(a[0])
        notes.append(f"| {q['cutback_mm']:.0f} | {q['width_mm']:.2f} | "
                     f"{q['dx_mm']:.2f} / {q['dy_mm']:.2f} / {q['dz_mm']:.2f} | {q['rim_s']:.3f} | "
                     f"{max(trial(r)['slip_mm'] for r in a):.3f} | {rate(a)} |")
    tips=[q for q in table if q["backing_Ns"] is not None]
    assert all(q["strip_Ns"]==q["nose_Ns"]==0. and q["backing_Ns"]>0. for q in tips)
    notes+=["",f"In all {len(tips)} measured plate transfers the broad backing carried the entire",
            "recorded normal impulse at 200 Hz. On the registered rule",
            "10 mm ranks ahead of 14 mm. Retain both for the full arm and",
            "cloth comparisons. The small clearance makes them provisional.","",
            "## F30d · remote pair with the full-width pads","",
            "All ten pilot repeats match the inputs, asset hashes, flags",
            "and original metrics exactly. Each development start appears",
            "in three modes. A fresh home would require a separate trial.","",
            "| Route | Task gates | Housing mm | Slip mm | Tip margin mm | Wrist N m | Arm RMS / limit |",
            "|---|---:|---:|---:|---:|---:|---:|"]
    for name in ROUTES:
        group=[r for r in g["packfull"] if trial(r)["route"]==name]
        a=list(map(trial,group))
        notes.append(f"| {name} | {rate(group)} | {min(x['mm'] for x in a):.2f} | {max(x['slip_mm'] for x in a):.3f} | "
                     f"{min(x['tip_mm'] for x in a):.2f} | {max(x['wrist_Nm'] for x in a):.2f} | "
                     f"{max(x['duty_ratio'] for x in a):.3f} |")
    fits=package.fit(remote=True)
    notes+=["",f"The least static containment or box clearance is {min(fits.values()):.2f} mm.",
            "Fasteners, cable bend radii, tolerance stacks, the belt path,",
            "fabrication and any change in mass need separate checks.","",
            "## F32a · motor audit","",
            "At 10 mm rack pitch radius the nominal free speed is",
            f"{1000*rack.FREE:.2f} mm/s per side. Demand at the shaft uses",
            "the joint force sum, 82% efficiency and pre-step velocity.",
            "Report the worst hand for each metric. The last column is time",
            "over the 40 mm/s target while motor effort opposes motion",
            "or vanishes. Positive mechanical power excludes braking.","",
            "| Source ID | F30d case | Peak mm/s | Peak W | RMS N m | Max travel mm | Over curve ms | Coast ms |",
            "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for i,r in zip(AUDIT,g["jawcheck"],strict=True):
        x=entry(r)
        notes.append(f"| {r['id']} | {i} | "+" | ".join(f"{x['drive_'+k]:.2f}" for k in
                     ("speed_mm_s","peak_W","rms_Nm","max_mm","outside_ms","coast_ms"))+" |")
    notes+=["","All ten match the original simulated physics, apart from",
            "the added measurements. All fail speed, free speed and",
            "positive power gates. Retain this as a geometry study.",
            "Earlier force-only hands share the unresolved speed issue.",
            "Next, impose finite voltage and check pickup and release timing.","",
            "[Per-attempt data](package.csv) · [Registered comparisons](../paper/experiments.md)",
            "· [Drive assumptions](../design/drives.md). Regenerate with",
            "`python -m scripts.package_report`.","",*sources(g)]
    (E/"package.md").write_text("\n".join(notes)+"\n")


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        style()
        result(groups(INPUTS))
