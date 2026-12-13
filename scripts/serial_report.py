"""F38h. Match three delayed buses by exact command and test step refinement."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,E,write_table,style,save,plt,COLORS,sources
from scripts.drive_sample import pair,high,low,change,count,traffic
from scripts.transfer_report import DRIVEN,driven
from scripts.loaded_report import TASKS,MODES
from scripts.wire_transfer import starts,batches
from scripts.wire_trials import select,modify
from scripts.valve_timing import choose

BATCHES="wiretools wirerack wirewash wirefine washfine"
INPUTS=DRIVEN+" wiretime valvelead tapcheck "+BATCHES


def corrected(g):
    before=driven(g)
    lead=choose(g["valvelead"])
    used=set()
    for r in g["valvelead"]+g["tapcheck"]:
        c=r["initial"]
        if c["valve_lead"]==lead and c["dt"]==.00025:
            i=c["matched_case"]
            assert i not in used
            used.add(i)
            a=before[i]
            assert dict(a["initial"],valve_lead=lead)==c and r["assets_sha256"]==a["assets_sha256"]
            before[i]=r
    assert len(used)==24
    return before


def order(rows,dt):
    out={}
    for r in rows:
        c=r["initial"]
        i=c["matched_case"]
        assert c["dt"]==dt and i not in out
        out[i]=r
    return dict(sorted(out.items()))


def sets(g):
    schedule=select(g)
    lead=choose(g["valvelead"])
    required=batches(schedule,lead)
    for name in BATCHES.split():
        assert [r["initial"] for r in g[name]]==required[name]
    reuse=[r for r in g["wiretime"] if r["initial"]["wrist_clock"]["wire"]==schedule]
    base=order(reuse+g["wirerack"]+g["wiretools"]+g["wirewash"],.00025)
    finer=order(g["wirefine"]+g["washfine"],.000125)
    assert len(reuse)==14 and len(base)==240 and len(finer)==80
    assert {i:r["initial"] for i,r in base.items()}==starts(schedule,lead)
    assert {i for i,r in base.items() if r["mode"]=="M"}==set(finer)
    return base,finer


def results(g):
    before=corrected(g)
    rows=[]
    base,finer=sets(g)
    for i,r in base.items():
        a=before[i]
        assert r["assets_sha256"]==a["assets_sha256"]
        assert r["initial"]==modify(a["initial"],"three")
        rows.append(dict(**pair(r,a),**traffic(r)))
    for i,r in finer.items():
        a=base[i]
        assert r["initial"]==dict(a["initial"],dt=.000125)
        b,d=traffic(a),traffic(r)
        for k in b:
            if k.endswith("_us") or k in ("order","schedule"):
                assert b[k]==d[k]
        rows.append(dict(**pair(r,a),**d))
    assert len(rows)==320 and all(r["schedule"]=="three" for r in rows)
    return rows


def slices(rows):
    return [[r for r in rows if r["task"]==t] for t in TASKS]


def plot(g):
    rows=results(g)
    coarse=rows[:240]
    datasets=[[r for r in coarse if r["mode"]=="M"],rows[240:]]
    assert [r["wrist_case"] for r in datasets[0]]==[r["wrist_case"] for r in datasets[1]]
    fig,axs=plt.subplots(2,2,figsize=(11.8,8.3))
    fig.subplots_adjust(left=.079,right=.969,bottom=.123,top=.817,hspace=.54,wspace=.26)
    fig.suptitle("A delayed grip still slips at the finer step",x=.036,y=.97,ha="left",weight="bold",fontsize=18)
    fig.text(.036,.888,"Assisted starts   /   same 80 mechanical commands   /   three buses   /   5 ms wrist cycle   /   1 ms jaw update",fontsize=10.6)
    for index,(a,key,title,unit,get,bound) in enumerate(zip(axs.flat,
            ("slip_mm","torque_reserve_Nm","slider_mm_s","spring_N"),
            ("Largest grip drift","Least wrist effort reserve","Fastest jaw slide","Peak coupling force"),
            ("mm","N m","mm/s","N per side"),(high,low,high,high),(None,0.,None,36.))):
        for j,data in enumerate(datasets):
            vals=[get(t,key) for t in slices(data)]
            a.scatter(np.arange(7)+.07*(2*j-1),vals,color=COLORS[j],s=31,marker="o^"[j],
                      label=("4 kHz","8 kHz")[j])
        if bound is not None:
            a.axhline(bound,ls=":",lw=1,color="#646a72")
        if not index:
            a.hlines(10.,3.7,5.3,ls="--",lw=1.2,color="#993332")
            a.text(3.5,10.3,"Rack limit",ha="right",fontsize=8.5,color="#993332")
            a.legend(frameon=False,ncol=2,fontsize=9,loc="upper left")
        a.set_title(f"{'ABCD'[index]}    {title}",loc="left")
        a.set_xticks(range(7),TASKS,rotation=20)
        a.set_xlim(-.5,6.5)
        a.set_ylabel(unit)
        a.grid(axis="y",alpha=.16)
    fig.text(.036,.026,"Shared scenarios, paired by ordinal. Full and stepped faces and both drive models are included. The rack limit applies to loading and unloading.",fontsize=9.2)
    save(fig,"serial")

def report(g):
    rows=results(g)
    a,b=rows[:240],rows[240:]
    assert count(a)==240 and count(b)==79 and count(a+b,"drive")==320
    assert [r["wrist_case"] for r in rows if r["changed"]]==[143,111]
    lines=["# Delayed commands across the seven assisted motions","",
           "![Weakest margins under step refinement](figures/serial.svg)","",
           "## F38h · every original gate retained","",
           "With the earlier valve and three buses, 240/240 assisted",
           "motions pass at 4 kHz. At 8 kHz the same 80 known-state",
           "commands pass 79/80. All 320 pass the modeled drive limits.",
           "The motion failure is wet grip drift during plate loading.",
           "Hold qualification. Neither the support nor actuator screens",
           "substitute for the retention test.","",
           "| Motion | M | E | A | Finer M | Finer drift (mm) | Min wrist reserve (N m) |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    def score(x):
        return f"{count(x)}/{len(x)}"
    for name,s,t in zip(TASKS,slices(a),slices(b),strict=True):
        standard=" | ".join(score([r for r in s if r["mode"]==k]) for k in MODES)
        lines.append(f"| {name} | {standard} | {score(t)} | {high(t,'slip_mm'):.3f} | "
                     f"{low(s+t,'torque_reserve_Nm'):.4f} |")
    lines+=["","M has known state. E includes sensing and execution errors.",
            "A uses the existing synthetic observations. The trial set",
            "reuses starts, two pad shapes and two drive estimates.",
            "The floors and tools use surveyed stations or stands.",
            "Rack handling uses handle aids and a receiving tray.",
            "Sink tests use fixed brush rails, two trays and the v4.1.0",
            "solver. All other paths use MuJoCo 3.3.7. These are paired",
            "development results on synthetic inputs. No home, wet-pad",
            "property or packet schedule has been qualified.","",
            "## Timing and margins","",
            "Two wrist links each read six motors in 250 µs slots,",
            "then apply at 2 ms within the 5 ms cycle. The shared jaw",
            "link reads at 0 and 250 µs, applying both commands 750 µs",
            "into the 1 ms cycle. The [320 paired measurements](serial.csv)",
            "include actual simulated reads, writes, skew and per-side",
            "duty. Every original control evaluated at the standard",
            "step has an identical asset digest to its delayed match.","",
            "The 240 controls use [F38e](transfer.md) with the 24 sinks",
            "replaced by [F38f](valve.md) at 250 ms advance. Their only",
            "changed flag is unload 143. Drift falls from 10.037 to",
            "4.348 mm. This improvement does not recur uniformly. At",
            "the finer step load 111 changes from 8.253 to 10.904 mm",
            "even though the lower clearance bound is 12.069 mm.",
            "See the [unload diagnostic](creep.md) for the distinction",
            "between projection and contact motion.","",
            "| Screen | Delayed 4 kHz | Delayed M, 8 kHz |",
            "|---|---:|---:|"]
    for label,fun,key in (("Peak shaft speed (mm/s)",high,"shaft_mm_s"),
                          ("Peak jaw speed (mm/s)",high,"slider_mm_s"),
                          ("Peak spring load (N per side)",high,"spring_N"),
                          ("Largest spring travel (mm)",high,"spring_mm"),
                          ("Wrist torque reserve (N m)",low,"torque_reserve_Nm"),
                          ("Wrist duty command",high,"pwm"),("Sustained duty ratio",high,"duty_ratio"),
                          ("Guide clearance (mm)",low,"lower_mm"),
                          ("Lowest fifth percentile grip ratio",low,"p05"),
                          ("Brush load (N)",high,"brush_N"),
                          ("Renewed sink contact (N)",high,"return_N"),
                          ("Last return contact (ms)",high,"last_ms"),
                          ("Max change in peak shaft speed (mm/s)",change,"shaft_mm_s"),
                          ("Max change in peak slide speed (mm/s)",change,"slider_mm_s"),
                          ("Max change in peak drift (mm)",change,"slip_mm")):
        lines.append(f"| {label} | {fun(a,key):.4f} | {fun(b,key):.4f} |")
    lines+=["","Extrema use applicable rows only. The change columns",
            "compare the original and delayed at 4 kHz, then the two",
            "delayed grid settings. Peak spring force approaches 36 N.",
            "The tightest wrist reserve occurs on a stick trial.",
            "Measure turnarounds, update cadence and loaded motor response",
            "before treating these delays or efforts as hardware evidence.","",
            "## Replay","",
            "`python -m scripts.wire_transfer` prepares wiretools,",
            "wirerack, wirewash, wirefine and washfine. The 14 reused",
            "three-bus [F38g](wire.md) commands appear once. Use",
            "`python -m scripts.serial_report` after the batches.",
            "Every table row has a case ID, clock, original ID and",
            "control flags. The input listing includes all earlier",
            "schedules needed to check selection. It is not a pooled",
            "trial count.",""]
    return "\n".join(lines+sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        style()
        g=groups(INPUTS)
        write_table(E/"serial.csv",results(g))
        plot(g)
        (E/"serial.md").write_text(report(g))
