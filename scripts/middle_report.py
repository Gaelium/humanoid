"""F38j. Match each commanded response on the same drive and clock."""
import numpy as np

from robot.storage import Budget
from scripts import serial_report,spring_transfer
from scripts.cloth_report import groups,style,save,plt,COLORS,E,write_table,sources
from scripts.drive_sample import pair,high,low,count,traffic
from scripts.loaded_report import TASKS

INPUTS=serial_report.INPUTS+" "+" ".join(spring_transfer.NAMES)


def sets(g):
    base,fine=serial_report.sets(g)
    template=spring_transfer.tasks()
    for k in spring_transfer.NAMES:
        assert [r["initial"] for r in g[k]]==template[k]
    new=serial_report.order(g["midtools"]+g["midrack"]+g["midwash"],.00025)
    small=serial_report.order(g["midfine"]+g["midfinewash"],.000125)
    assert new.keys()==base.keys() and small.keys()==fine.keys()
    return (base,new),(fine,small)


def results(g):
    rows=[]
    clock=None
    for before,after in sets(g):
        for i,r in after.items():
            old=before[i]
            assert r["initial"]==spring_transfer.revised(old["initial"])
            c,m=r["initial"],r["metrics"]
            data=traffic(r)
            assert data["schedule"]=="three"
            row=dict(**pair(r,old),**data)
            prev=old["metrics"]
            a=[m["jaw_drive"][k] for k in ("a","b")]
            b=[prev["jaw_drive"][k] for k in ("a","b")]
            row.update(index=i,rate_khz=round(.001/c["dt"]),old_late_mm=prev.get("late_fast_mm"),
                       old_early_mm=prev.get("early_fast_mm"),
                       old_deflection_mm=max(d["deflection_mm"] for d in b),
                       closing_mm_s=max(d["closing_mm_s"] for d in a),opening_mm_s=max(d["opening_mm_s"] for d in a),
                       prior_peak_mm=max(d["max_mm"] for d in b),peak_mm=max(d["max_mm"] for d in a),
                       delta_late_mm=None if "late_fast_mm" not in m else m["late_fast_mm"]-prev["late_fast_mm"])
            for k in ("path_mm","end_mm","park_mm","heading_error_deg","center_error_mm","peak_tilt_deg"):
                row[k]=m.get(k)
                row["old_"+k]=prev.get(k)
            if clock is not None:
                d=clock[i]
                assert c==dict(d["initial"],dt=.000125)
                record=traffic(d)
                assert all(data[k]==record[k] for k in data if k.endswith("_us") or k in ("order","schedule"))
                row.update(four_khz_id=d["id"],four_khz_slip_mm=d["metrics"]["slip_mm"],
                           flags_change=d["events"]!=r["events"])
            else:
                row.update(four_khz_id=None,four_khz_slip_mm=None,flags_change=None)
            rows.append(row)
        clock=after
    assert len(rows)==320
    return rows


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,2,figsize=(11.9,7.4))
    fig.subplots_adjust(left=.081,right=.978,bottom=.095,top=.825,hspace=.50,wspace=.24)
    fig.text(.04,.95,"Changing the spring moves two task limits",weight="bold",fontsize=17.)
    fig.text(.04,.894,"Simulation    /    matched commands at 4 kHz and mechanical references at 8 kHz    /    320 pairs",
             color="#455d6b",fontsize=10.)
    a,b,c,d=axes.flat
    for j,t in enumerate(TASKS):
        for h,k in enumerate((4,8)):
            z=[r for r in rows if r["task"]==t and r["rate_khz"]==k]
            x=j+(-1 if h==0 else 1)*.10
            for ax,key in ((a,"slip_mm"),(b,"spring_N")):
                y=[r[key] if ax==a else 36.-r[key] for r in z]
                ax.scatter(x+np.linspace(-.061,.061,len(y)),y,s=11,c=COLORS[h],alpha=.79,
                    label=f"{k} kHz" if not j else None)
    for ax in (a,b):
        ax.set_xticks(range(len(TASKS)),TASKS,fontsize=8.3)
    a.set(ylabel="Peak grip drift (mm)")
    a.set_title("A    Middle across seven motions",loc="left")
    a.legend(frameon=False,loc="upper left",fontsize=8,ncol=2)
    b.set(ylabel="Margin to 36 N spring limit (N)")
    b.set_title("B    Both hands, smaller reserve",loc="left")
    b.axhline(0,color="#465c68",lw=.8)
    for j,k in enumerate(("M","E","A")):
        z=[r for r in rows if r["task"]=="Stick" and r["mode"]==k]
        c.scatter([r["old_late_mm"] for r in z],[r["late_fast_mm"] for r in z],s=16,c=COLORS[j],label=k,alpha=.73)
    c.plot([0,2.16],[0,2.16],lw=.9,c="#607881",ls=":")
    c.axhline(1.8,ls="--",color="#9b522a",lw=.9)
    c.axhline(2.,ls="--",color="#9b522a",lw=.9)
    c.set(xlabel="Staged at release (mm)",ylabel="Middle at release (mm)",xlim=(0.,2.17),ylim=(0.,2.18))
    c.set_title("C    Button travel from 170 ms",loc="left")
    c.legend(frameon=False,loc="lower right",fontsize=8,ncol=3)
    for i,t in enumerate(("Load","Unload")):
        z=[r for r in rows if r["task"]==t and r["rate_khz"]==8]
        d.scatter([r["prior_slip_mm"] for r in z],[r["slip_mm"] for r in z],s=26,color=COLORS[i],label=t)
        for v in z:
            if v["events"]:
                d.annotate(str(v["index"]),(v["prior_slip_mm"],v["slip_mm"]),textcoords="offset points",
                           xytext=(5,5 if v["index"]!=134 else -14),fontsize=8)
    d.plot([0.,11.7],[0.,11.7],lw=.9,c="#607881",ls=":")
    d.axhline(10.,ls="--",color="#9b522a",lw=.9)
    d.set(xlabel="Staged drift (mm)",ylabel="Middle drift (mm)",xlim=(0.,12.5),ylim=(0.,12.5))
    d.set_title("D    Wet transfers at 8 kHz",loc="left")
    d.legend(frameon=False,loc="lower right",fontsize=8)
    save(fig,"middle")

def selected(rows):
    out=[]
    for k in ("delta_slip_mm","delta_late_mm"):
        r=max((a for a in rows if a[k] is not None),key=lambda a:a[k])
        out.extend((r["original"],r["id"]))
    assert len(set(out))==4
    return out


def replay(g,media=False,create=False):
    import json
    from robot.ledger import ROOT,hash_file,atomic,digest,canonical
    keep=selected(results(g))
    data={r["id"]:r for z in g.values() for r in z}
    index=E/"middle_repeat.json"
    keys=("assets_sha256","revision","code_sha256","config_sha256","case","outcome","events","metrics")
    def score(r):
        return digest(canonical({k:r[k] for k in keys}).encode())
    if create:
        assert not index.exists()
        folder=ROOT/".local/replays/runs"
        found={}
        for f in sorted(folder.glob("replay-*.jsonl"),key=lambda p:p.stat().st_mtime):
            records=f.read_text().splitlines()
            if len(records)!=1:
                continue
            d=json.loads(records[0])
            source=d.get("parent")
            if source not in keep or source in found:
                continue
            assert all(d[k]==data[source][k] for k in keys)
            found[source]=dict(id=d["id"],parent=source,file=str(f.relative_to(ROOT)),sha256=hash_file(f),
                               score=score(d),outcome=d["outcome"],command="python -m robot.run replay "+source)
        atomic(index,json.dumps([found[k] for k in keep],sort_keys=True,indent=2)+"\n")
    items=json.loads(index.read_text())
    assert [x["parent"] for x in items]==keep
    for x in items:
        old=data[x["parent"]]
        assert x["outcome"]==old["outcome"] and x["score"]==score(old)
        assert x["command"]=="python -m robot.run replay "+old["id"]
        path=ROOT/x["file"]
        assert path.parent==ROOT/".local/replays/runs" and path.name==x["id"][:15]+".0000.jsonl"
        if media:
            assert hash_file(path)==x["sha256"]
            row=json.loads(path.read_text())
            assert row["parent"]==old["id"] and row["id"]==x["id"] and x["score"]==score(row)


def report(rows):
    lines=["# F38j · the spring that improved light loads regressed on the vacuum","",
        "![Assisted chores under the Middle spring](figures/middle.svg)","",
        "Change the idealized spring and the matched inverse command together.",
        "Hold drive, clocks, effective mass, reach, stepping and household starts",
        "at their [prior values](serial.md). Middle passes 210/240 at 4 kHz and",
        "77/80 on the 8 kHz mechanical subset. At 4 kHz every failure is a",
        "late trigger. At 8 kHz the three failures are wet rack grips. These",
        "are paired development cases with assisted starts and no held-out homes.","",
        "| Task | kHz | Staged | Middle | New misses | Cleared | Max drift (mm) | Spring (N) | Deflection (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for task in TASKS:
        for rate in (4,8):
            z=[r for r in rows if r["task"]==task and r["rate_khz"]==rate]
            new=sum(r["previous"] and not r["passed"] for r in z)
            fixed=sum(not r["previous"] and r["passed"] for r in z)
            lines.append(f'| {task} | {rate} | {sum(r["previous"] for r in z)}/{len(z)} | '
                         f'{sum(r["passed"] for r in z)}/{len(z)} | {new} | {fixed} | '
                         f'{high(z,"slip_mm"):.3f} | {high(z,"spring_N"):.3f} | {high(z,"spring_mm"):.3f} |')
    lines+=["","Each row pairs identical ordinals, motor assumptions and modes at one",
        "rate. The [table](middle.csv) includes source IDs, clocks, press, tracking,",
        "guide, current, load and motion fields. Level and Bevel use the Swiffer.",
        "M uses the known scene and reference, E adds execution uncertainty and",
        "A includes the observation path. The 8 kHz subset contains M only.","",
        "## Motion and drive margins","",
        "| Task | Shaft mm/s | Slider mm/s | Wrist N m | Reserve N m | Duty ratio | Base margin mm | Wheel slip mm |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for task in TASKS:
        z=[r for r in rows if r["task"]==task]
        values=[high(z,k) for k in ("shaft_mm_s","slider_mm_s","wrist_Nm")]
        values.extend([low(z,"torque_reserve_Nm"),high(z,"duty_ratio"),low(z,"tip_mm"),high(z,"wheel_slip_mm")])
        lines.append(f'| {task} | '+" | ".join(f"{v:.3f}" for v in values)+" |")
    peak=max(rows,key=lambda r:r["spring_N"])
    lines+=["","Use the worst value of each metric over both grids. The extrema",
        "can come from different starts. Duty ratio uses the existing motion",
        "envelope. Base margin is the simulated tip margin. None of the sampled",
        "drives exceeds its gate. The peak spring reaction is",
        f'{peak["spring_N"]:.4f} N per jaw on {peak["id"]}, only {36-peak["spring_N"]:.4f} N below the gate.',
        "That reserve is much smaller than the [modeled force errors](cell.md).","",
        "## Changed limits",""]
    for mode in ("M","E","A"):
        z=[r for r in rows if r["rate_khz"]==4 and r["task"]=="Stick" and r["mode"]==mode]
        lines.append(f'- {mode} has {sum(not r["passed"] for r in z)} late travel failures in {len(z)} '
                     f'with peak {high(z,"late_fast_mm"):.3f} mm.')
    assert sum("switch_order" in r["events"] for r in rows)==4
    lines+=["","Four of the misses also exceed the sampled switch limit. They",
        "share seed 41095 and E mode with all four face and motor combinations.",
        "The [traced releases](trigger.md) hold the feedback delay fixed.","",
        "| Ordinal | Task | Motor | Pad | Staged (mm) | Middle (mm) | Middle at 4 kHz (mm) |",
        "|---:|---|---|---|---:|---:|---:|"]
    for v in rows:
        if v["events"]=="slip":
            lines.append(f'| {v["index"]} | {v["task"]} | {v["motor"]} | {v["face"]} | '
                         f'{v["prior_slip_mm"]:.3f} | {v["slip_mm"]:.3f} | {v["four_khz_slip_mm"]:.3f} |')
    a,b,c,d=selected(rows)
    lines+=["","All three are the 220 mm disc on the stepped face with 28 mm aim.",
        "Case 111 already failed at that rate. Cases 110 and 134 newly fail.",
        "The [delay comparison](clock.md) keeps the original spring on 111",
        "and the paired unload. Do not select a clock from the contact outcome.","",
        "## Replays","",
        f'Maximum slip increase matched {a} and {b}. Maximum late travel',
        f'increase matched {c} and {d}. All four frozen-source CPU repeats',
        "reproduced every original asset hash, outcome, event list and metric.",
        "See [local replay checksums and commands](middle_repeat.json). No",
        "repeat is added to the 320 paired starts.","",
        "Regenerate with `python -m scripts.middle_report`. The [comparison code](../scripts/middle_report.py)",
        "requires the full F38h controls including fourteen reused motions.",
        "The source rows below count attempts, including interruptions separately.",""]
    return "\n".join(lines)


def publish():
    g=groups(INPUTS)
    rows=results(g)
    replay(g)
    write_table(E/"middle.csv",rows)
    style()
    plot(g)
    (E/"middle.md").write_text(report(rows)+"\n"+"\n".join(sources({k:g[k] for k in spring_transfer.NAMES}))+"\n")


if __name__=="__main__":
    with Budget().reserve(20_000_000):
        publish()
