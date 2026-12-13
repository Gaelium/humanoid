"""F38p. Separate actual carry losses from disagreement under refinement."""
import numpy as np

from robot.storage import Budget
from scripts import early_transfer,early_report
from scripts.drive_sample import reading,traffic,high,low,count
from scripts.cloth_report import groups,style,save,plt,COLORS,E,write_table,sources

INPUTS="earlyrack heelspan"
BASE=("Full","14 × 44")
SHAPES=(*BASE,"12 × 44","10 × 44")


def label(c):
    if c["shoe"]=="round_pair":
        return "Full"
    length=round(c["cutback"]*1000.,3)
    return f'{length:g} × {c.get("strip_span",.044)*1000:g}'


def normal(c):
    drop=("cutback","shoe","strip_span","wrist_case","matched_case","dt")
    return {k:v for k,v in c.items() if k not in drop}


def compare(g,new,shapes):
    prior=g["earlyrack"]
    assert [r["initial"] for r in prior]==early_transfer.cohorts(("early",.024))["earlyrack"]
    records=[r for r in prior if r["mode"]=="M"]+new
    by_start={}
    for r in records:
        c=r["initial"]
        i=c["matched_case"]+(2 if c["shoe"]=="round_pair" else 0)
        key=(label(c),i,c["dt"])
        assert key not in by_start and c["mode"]=="M"
        by_start[key]=r
    assert len(by_start)==len(shapes)*16
    rows=[]
    indices=sorted({x[1] for x in by_start})
    assert len(indices)==8
    for shape in shapes:
        for i in indices:
            old=by_start[BASE[1],i,.00025]
            paired=[]
            for dt in (.00025,.000125):
                r=by_start[shape,i,dt]
                c,m=r["initial"],r["metrics"]
                assert normal(c)==normal(old["initial"]) and c["lip"]==.028
                item=reading(r)
                item["face"]=shape
                bus=traffic(r)
                assert bus["schedule"]=="three"
                ar=early_report.rim(r)
                tr=np.array(m["rim"]["motion"])
                # Sum only the narrow strip and the cylindrical end, across both sides.
                active=tr[:,5:7].sum(axis=1)>.05
                n=np.asarray(m["rim"]["normal_at_peak_N"]).sum(axis=0)
                total=np.asarray(m["rim"]["normal_impulse_Ns"]).sum(axis=0)
                row=dict(**item,**bus,index=i,rate_khz=int(.001/dt),
                         reference=by_start[BASE[1],i,dt]["id"],full=by_start[BASE[0],i,dt]["id"],
                         **ar,carry_samples=len(active),end_active=int(sum(active)),
                         end_losses=int(sum(active[:-1]&~active[1:])),
                         end_peak_share=n[1:].sum()/n.sum(),end_impulse_share=total[1:].sum()/total.sum())
                row["target"]=bool(item["passed"] and item["lower_mm"]>=2. and item["slip_mm"]<=8.
                                   and item["drive"])
                paired.append(row)
            a,b=paired
            delta=b["slip_mm"]-a["slip_mm"]
            for u,v in ((a,b),(b,a)):
                assert all(u[k]==v[k] for k in ("mode","motor","task","seed","wrist_us","slot_us"))
                u.update(partner=v["id"],delta_mm=delta,consistent=abs(delta)<=1.,
                         both_pass=bool(u["target"] and v["target"] and abs(delta)<=1.))
            rows.extend(paired)
    return rows


def results(g):
    new=g["heelspan"]
    assert [r["initial"] for r in new]==list(early_transfer.projections(("early",.024)))
    return compare(g,new,SHAPES)


def table(rows,shapes):
    lines=["| Pad (mm) | Operating /16 | Target /16 | Pairs /8 | Worst drift (mm) | Max clock change (mm) | Min guide gap (mm) | Min end share at peak |",
           "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for label in shapes:
        z=[r for r in rows if r["face"]==label]
        assert len(z)==16
        lines.append(f'| {label} | {count(z)} | {count(z,"target")} | {count(z,"both_pass")//2} | '
                     f'{high(z,"slip_mm"):.3f} | {max(abs(r["delta_mm"]) for r in z):.3f} | '
                     f'{low(z,"lower_mm"):.3f} | {low(z,"end_peak_share"):.1%} |')
    return lines


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,2,figsize=(11.8,7.55))
    fig.subplots_adjust(left=.083,right=.975,bottom=.100,top=.815,hspace=.46,wspace=.23)
    fig.text(.042,.934,"A longer heel helps retention, but the two clocks disagree",fontsize=17,weight="bold")
    fig.text(.042,.878,"Eight assisted routes each    /    M commands at 4 and 8 kHz    /    same 28 mm offset above the rim    /    projection × nose width, mm",fontsize=10.)
    a,b,p,q=axes.flat
    for i,label in enumerate(SHAPES):
        z=[r for r in rows if r["face"]==label]
        for j,(u,v) in enumerate(zip(z[::2],z[1::2],strict=True)):
            x=i+(j-3.5)*.087
            a.plot([x,x],[u["slip_mm"],v["slip_mm"]],color="#9cabb0",lw=1.)
            for k,h in enumerate((u,v)):
                a.scatter(x,h["slip_mm"],color=COLORS[k],s=20,marker="o^"[k],label=f'{h["rate_khz"]} kHz' if i+j==0 else None)
            b.scatter(x,abs(u["delta_mm"]),marker="o" if u["task"]=="Load" else "s",s=23,
                      color=COLORS[1] if abs(u["delta_mm"])>1. else COLORS[0])
    for ax,bar in ((a,8.),(b,1.)):
        ax.axhline(bar,lw=.9,ls="--",color="#965c2f")
        ax.set_xticks(range(len(SHAPES)),SHAPES)
    a.legend(loc="upper left",frameon=False,fontsize=8.5)
    a.set_title("A    Peak displacement",loc="left")
    a.set_ylabel("Drift (mm)")
    b.set_title("B    Clock sensitivity",loc="left")
    b.set_ylabel("Absolute change (mm)")
    for ax,title,key,yl in ((p,"C    Smaller vertical span","span","Span (mm)"),
                            (q,"D    Drift through placement","slip","Drift (mm)")):
        for i,tag in enumerate(SHAPES):
            x=next(r for r in rows if r["face"]==tag and r["rate_khz"]==8 and r["index"]==110)
            obs=[x["first_"+key+"_mm"] if key=="span" else x["first_half_slip_mm"],
                 x["peak_span_mm" if key=="span" else "slip_mm"],x["last_"+key+"_mm"]]
            ax.plot(np.arange(3)+.02*(i-1.5),obs,color=COLORS[i],lw=1.4,label=tag,marker="o^sD"[i],ms=5)
        ax.set_xticks(range(3),["First" if key=="span" else "First 0.5 s","Peak drift","Final carry"])
        ax.set_ylabel(yl)
        ax.set_title(title+"   /   220 mm load",loc="left")
    p.legend(loc="lower left",ncols=2,fontsize=8.4,frameon=False)
    p.set(ylim=(9.2,25.2))
    save(fig,"heelspan")


def report(g):
    rows=results(g)
    failed=[r for r in rows if r["rate_khz"]==4 and not r["both_pass"]]
    lines=[
        "# Extend the heel while keeping a narrow tip","",
        "![Paired retention and time step comparison](figures/heelspan.svg)","",
        "The 10 mm projection stays under the 8 mm drift target on",
        "all 16 transfers. Two matched starts still disagree by more",
        "than 1 mm between the clocks. The 12 mm projection loses",
        "a plate grip on a load and on an unload. Retain the full",
        "face as the control and test a wider nose separately.","",
        "## What the shorter tips change","",
        *table(rows,SHAPES),"",
        "Sizes are projection ahead of the heel × central nose width.",
        "The full face is 104 mm wide. All are modeled at 65 g per",
        "finger pad. The operating test preserves the 10 mm drift limit.",
        "Target adds ≤8 mm and the original 2 mm clearance requirement.",
        "A pair needs both targets and ≤1 mm change. The end share is",
        "normal force on the strip and curved nose combined, divided by",
        "total grip force at peak drift. Every stepped nose remains",
        "above the contact band for these peaks. The full face shares",
        "the load with its distal cylinder.","",
        "| Missed pair | 4 kHz record | 8 kHz record | 4 kHz (mm) | 8 kHz (mm) | Change (mm) |",
        "|---|---|---|---:|---:|---:|"]
    for r in failed:
        v=next(a for a in rows if a["id"]==r["partner"])
        lines.append(f'| {r["face"]} | {r["id"]} | {v["id"]} | {r["slip_mm"]:.3f} | {v["slip_mm"]:.3f} | {r["delta_mm"]:+.3f} |')
    lines+=["","The last two panels show the 8 kHz reference on M1, load 110.",
        "The final sample can understate peak motion when the plate",
        "returns to support. The first span uses the first recorded",
        "sample. The early drift uses the last sample in the first 0.5 s.",
        "The intervals differ and the colors indicate pad geometry.","",
        "The controls reuse the exact M starts from [F38o](early.md).",
        "F38p adds 32 scored trials. An interruption before completion",
        "is retained as a separate record. These are aided transfers",
        "of modeled flat discs with a manual door grip and a V tray.",
        "Actual grip on wet dishes and any loss of access when lifting",
        "cloth remain unmeasured.","",
        "[All motions](heelspan.csv) include start, peak and last",
        "forces and spans, both integration clocks, displacement at",
        "the contact and in the wrist frame, drive and clearance checks.","",
        "```sh",g["heelspan"][16]["replay"],g["heelspan"][26]["replay"],
        "python -m scripts.heel_report","```","","## Sampling note","",
        "The time-grid assertion allows 0.1 ns for subtraction of",
        "rounded seconds. Case 24 ends at 69.2 s and the last sample",
        "is at 69.1 s. No mechanical tolerance has changed.","",*sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        style()
        write_table(E/"heelspan.csv",results(g))
        plot(g)
        (E/"heelspan.md").write_text(report(g))
