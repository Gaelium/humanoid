"""Third-party motor test data. Local raw records, compact derivative summaries."""
import numpy as np

from robot import pendulum as pend
from robot.motor_data import SHA,logs
from robot.storage import Budget
from scripts.cloth_report import groups,sources,write_table,style,save,plt,E,COLORS
from scripts.pendulum_trials import fit

INPUTS="motordrop motorfit motortrack"
LABELS=dict(light="M1 with light rotor",m1="M1",m6="M6")
ORDER=tuple(LABELS)


def group(rows,name,dt=.0005):
    return [r for r in rows if r["design"]==name and r["initial"]["dt"]==dt]


def stat(rows,key,f=np.mean):
    return f([r["metrics"][key] for r in rows])


def rate(rows):
    return f"{sum(not r['events'] for r in rows)}/{len(rows)}"


def table(r):
    c=r["initial"]
    return dict(id=r["id"],batch=r["batch"],case=r["case"],log=c["log"],plant=r["design"],
                task=c["task"],trajectory=c["trajectory"],gain=c["kp"],dt=c["dt"],kg=c["mass"],
                m=c["length"],arm_kg=c["arm_mass"],outcome=r["outcome"],events=" ".join(r["events"]),
                log_sha256=r["assets_sha256"],**r["metrics"])


def paired(rows,name):
    old={r["initial"]["log"]:r for r in group(rows,name)}
    fine=group(rows,name,.00025)
    diffs=[]
    changed=0
    passed=0
    for r in fine:
        x=old[r["initial"]["log"]]
        assert x["initial"]|dict(dt=.00025)==r["initial"] and r["assets_sha256"]==x["assets_sha256"]
        delta=abs(x["metrics"]["mae_rad"]-r["metrics"]["mae_rad"])
        changed+=x["outcome"]!=r["outcome"]
        passed+=x["outcome"]==r["outcome"] and delta<=.005
        diffs.append(delta)
    return f"{passed}/{len(fine)}",changed,max(diffs)


def plot(g):
    rows=g["motordrop"]
    sample=next(r for r in rows if r["initial"]["log"]==94)
    d,sha=pend.sample(94)
    assert sample["assets_sha256"]==sha and (d["length"],d["mass"],d["kp"])==(.15,.61,32)
    seq=pend.inputs(d,True)
    t=np.linspace(0,2.,121)
    fig,(a,b)=plt.subplots(1,2,figsize=(12,5.3),width_ratios=[1.13,1.])
    fig.subplots_adjust(left=.079,right=.98,wspace=.31,bottom=.233,top=.76)
    fig.text(.04,.91,"Inertia revealed by a falling pendulum",fontsize=17,weight="bold")
    fig.text(.04,.838,"Pendulum release, 12 V Feetech STS3215   /   610 g at 150 mm on the left   /   all 24 releases on the right")
    a.plot(t,np.interp(t,seq[:,0],seq[:,1]),label="Bench encoder",color="#243747",lw=3.4)
    for j,k in enumerate(ORDER):
        pred,_,_=pend.integrate(d,pend.MODELS[k],seq,.0005)
        a.plot(t,np.interp(t,seq[:,0],pred),color=COLORS[(1,2,0)[j]],lw=1.9,ls=(":","--","-")[j],
               label=LABELS[k])
        byload=sorted(group(rows,k),key=lambda r:(r["initial"]["length"],r["initial"]["mass"],r["initial"]["kp"]))
        b.scatter(np.arange(24)+(j-1)*.16,[x["metrics"]["mae_rad"] for x in byload],
                  marker=("x","s","o")[j],color=COLORS[(1,2,0)[j]],s=21,alpha=.88)
    a.set(xlim=(0,2),ylim=(-1.65,1.25),ylabel="Output angle (rad)",xlabel="Seconds since power off")
    a.legend(loc="lower right",frameon=False,fontsize=8)
    b.axhline(.05,ls="--",lw=1.,color="#6a7283")
    b.axvline(11.5,lw=.85,color="#6a7283")
    b.set(xticks=np.arange(6)*4+1.5,xticklabels=["210","410","610"]*2,yscale="log",
          xlabel="Tip mass (g), four starts per load",ylabel="Mean absolute error (rad)")
    for x,label in ((.24,"100 mm"),(.76,"150 mm")):
        b.text(x,.925,label,ha="center",transform=b.transAxes,fontsize=9)
    b.set_ylim(.001,1.4)
    for ax in (a,b):
        ax.set_axisbelow(True)
        ax.grid(axis="y",alpha=.17)
    fig.text(.04,.05,"Log 94, first two seconds shown. The dashed horizontal line marks the 0.05 rad error gate. Same apparatus across trials.",fontsize=9)
    save(fig,"pendulum")


def result(g):
    drop,transfer,track=g.values()
    assert list(map(len,g.values()))==[144,72,212]
    rows=[r for x in g.values() for r in x]
    data=[d for _,d in logs()]
    for r in rows:
        c=r["initial"]
        assert c["source"]==SHA and r["assets_sha256"]==pend.sample(c["log"])[1]
    plot(g)
    write_table(E/"pendulum.csv",[table(r) for r in rows])
    notes="""# The output inertia changes the design

A fitted 12 V motor model with load-dependent friction best
reproduced the unpowered measurements. The low-inertia substitution
missed the response on every release. Recheck the jaw drive before
using its simulated approach for a grasp.

![Feetech pendulum motion and mean errors](figures/pendulum.svg)

## F33a · unpowered intervals

Use only the first observation of each disabled interval as a
boundary condition. Each row below uses 24 releases at a 0.5 ms
integration step. The early error is sampled at 100 ms.

| Apparent plant | J kg m² | Passes | Mean early rad | Mean MAE rad | Worst MAE rad | Wrong drop |
|---|---:|---:|---:|---:|---:|---:|""".splitlines()
    for k in ORDER:
        x=group(drop,k)
        notes.append(f"| {LABELS[k]} | {pend.MODELS[k].inertia:.6f} | {rate(x)} | "
                     f"{stat(x,'early_rad'):.4f} | {stat(x,'mae_rad'):.4f} | {stat(x,'mae_rad',max):.4f} | "
                     f"{sum('breakaway' in r['events'] for r in x)} |")
    notes+=["","## F33b · replay the recorded targets","",
            "Use every log, including any disabled intervals. The fitted",
            "electrical effort is a model output. Extrapolation above the",
            "proposed motor’s stall rating disqualifies its use for sizing.","",
            "| Fit | Passes | Mean MAE rad | Worst p95 rad | Peak N m | Logs over stall | Worst time over ms |",
            "|---|---:|---:|---:|---:|---:|---:|"]
    for k in ORDER[1:]:
        x=group(track,k)
        notes.append(f"| {LABELS[k]} | {rate(x)} | {stat(x,'mae_rad'):.4f} | {stat(x,'p95_rad',max):.4f} | "
                     f"{stat(x,'peak_Nm',max):.3f} | {sum(r['metrics']['over_stall_ms']>0 for r in x)} | "
                     f"{stat(x,'over_stall_ms',max):.2f} |")
    notes+=["","M6 misses " + ", ".join(f"{r['id']} ({', '.join(r['events'])})"
                  for r in group(track,"m6") if r["events"])+".","",
            "The figure uses log 94, the largest test load at 150 mm",
            "with gain 32 before release. [Input and model provenance](../design/pendulum.md).","",
            "### Step refinement","",
            "Compare 0.50 and 0.25 ms with exactly the same target data.",
            "Every passive interval is included. Powered repeats cover",
            "the unloaded motion and all 610 g motions at gain 32.","",
            "| Task | Model | Matched within gate | Decisions changed | Largest ΔMAE rad |",
            "|---|---|---:|---:|---:|"]
    for label,tests,names in (("Drop",drop,ORDER),("Targets",track,ORDER[1:])):
        for k in names:
            score,changed,error=paired(tests,k)
            notes.append(f"| {label} | {LABELS[k]} | {score} | {changed} | {error:.6f} |")
    notes+=["","## F33c · estimate inertia using only the 100 mm drops","",
            "Overlapping windows share measurements. Each offset reuses",
            "the same releases. The 150 mm trials use the same apparatus",
            "and are an exploratory transfer test. Errors in the last two",
            "columns refer only to the longer arm.","",
            "| Zero rad | Windows | J kg m² | Dry N m | Viscous N m s/rad | Residual RMS N m | 100 mm | 150 mm | Early rad | MAE rad |",
            "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for k,zero in zip(("lag","zero","lead"),(-.10,0.,.10)):
        plant,n,error=fit(data,zero)
        x=group(transfer,k)
        assert all(all(abs(plant[tag]-r["initial"]["fit"][tag])<1e-6 for tag in plant) for r in x)
        train,test=[[r for r in x if r["initial"]["length"]==L] for L in (.10,.15)]
        notes.append(f"| {zero:+.2f} | {n} | {plant['inertia']:.6f} | {plant['friction']:.4f} | "
                     f"{plant['viscous']:.4f} | {error:.4f} | {rate(train)} | {rate(test)} | "
                     f"{stat(test,'early_rad'):.4f} | {stat(test,'mae_rad'):.4f} |")
    notes+=["","The initial acceleration is much less sensitive to the",
            "gravity offset than the full swing and final resting angle.",
            "Even the smallest of the three inertia estimates is thousands",
            "of times the old two-slider armature. Treat the two published",
            "fits as competing hypotheses for the real hand. Test one",
            "loaded rack with independent force and travel measurements.","",
            "[All attempts](pendulum.csv) · [Protocol](../paper/experiments.md).",
            "Run `python -m robot.motor_data` then `python -m scripts.motor_report`.","",*sources(g)]
    (E/"pendulum.md").write_text("\n".join(notes)+"\n")


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        style()
        result(groups(INPUTS))
