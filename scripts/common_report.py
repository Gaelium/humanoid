"""F38v,y. Paired comparisons of a single 64 mm nose and two controls."""
from collections import defaultdict
import numpy as np
from robot.ledger import canonical
from robot.storage import Budget
from scripts import common_nose as hand,heel_report,early_report,park_report,release_grid
from scripts import switch_auto,switch_wide,switch_report
from scripts.cloth_report import E,groups,write_table,sources,plt,style,save,COLORS
from scripts.drive_sample import reading,traffic,low,high,count
from scripts.loaded_report import TASKS

NEW="widetools widerack widewash widestick wideswitch"
INPUTS=NEW+" earlytools earlyrack earlywash parkall nosearea switchauto switchcorners"
FACES=("Full","14 × 44","14 × 64")


def matched(g):
    def key(r):
        c=r["initial"]
        return c["matched_case"],round(.001/c["dt"])
    assert hand.choose(hand.results(g))==hand.CHOSEN
    for b,desired in hand.cohorts().items():
        assert [r["initial"] for r in g[b]]==desired
    for old,name in hand.NAMES.items():
        by_key={key(r):r for r in g[old]}
        assert len(by_key)==len(g[old])
        z=g[name]
        if name=="widerack":
            z=z+[r for r in g["nosearea"] if r["initial"]["strip_span"]==.064]
        for w in z:
            i,h=key(w)
            p=by_key.pop((i,h))
            f=by_key.pop((i-2,h))
            assert heel_report.normal(p["initial"])==heel_report.normal(f["initial"])
            assert w["initial"]==hand.update(p["initial"])
            assert len({r["assets_sha256"] for r in (f,p,w)})==3
            yield i,h,f,p,w
        assert not by_key


def audit(r):
    c,m=r["initial"],r["metrics"]
    a=reading(r)
    bus=traffic(r)
    assert bus["schedule"]=="three"
    assert not r["interventions"] and not r["retries"]
    assert c["series"]["spring"]=="early"
    reserve=extra=button=hold=travel=None
    cycle=c["model"]=="cycle"
    if a["task"]=="Stick":
        assert c["series"]["opening"]==.024
        state=release_grid.observe(r)
        park=park_report.audit(r)
        reserve=state["reserve"]
        extra=state["extra"]
        button=state["worst_early_late_mm"]
        hold=park["least_contact_N"]
        travel=park["least_travel_mm"]
    else:
        assert c["series"]["opening"]==.021
    first=share=pad=None
    if cycle:
        wear=early_report.rim(r)
        first=wear["first_half_span_mm"]
        load=np.asarray(m["rim"]["normal_impulse_Ns"]).sum(axis=0)
        share=load[1:].sum()/load.sum()
        pad=wear["sampled_min_span_mm"]
    check=bool(a["passed"] and a["drive"] and max(a["shaft_mm_s"],a["slider_mm_s"])<=40.
               and a["spring_N"]<=36. and reserve is not False and
               (not cycle or (a["lower_mm"]>=2. and a["slip_mm"]<=8.)))
    row={k:a[k] for k in ("id","ordinal","task","motor","mode","seed","events","passed","motion","drive",
         "duration_s","slip_mm","tip_mm","wrist_N","wrist_Nm","wheel_slip_mm","duty_ratio","p05",
         "slider_mm_s","shaft_mm_s","spring_N","spring_mm","drive_Nm","rms_Nm","lower_mm","upper_mm",
         "peak_shaft_rad_s","torque_reserve_Nm","pwm","rms_A","head_N","coverage","pressure_band",
         "scrub_peak_N","depth_mm","grip_ratio","retries","interventions","brush_N","contact_loss_ms")}
    row.update(band=check,reserve=reserve,extra=extra,button_mm=button,hold_N=hold,travel_mm=travel,
               first_half_mm=first,min_span_mm=pad,end_share=share,wrist_us=bus["wrist_us"],
               slot_us=bus["slot_us"],face=heel_report.label(c),batch=r["batch"],
               shaft_room_mm_s=40.-a["shaft_mm_s"],slider_room_mm_s=40.-a["slider_mm_s"],
               spring_room_N=36.-a["spring_N"])
    return row


def results(g):
    data=[]
    pairs=defaultdict(dict)
    for i,khz,f,p,w in matched(g):
        z=list(map(audit,(f,p,w)))
        assert tuple(r["face"] for r in z)==FACES
        for r in z:
            r.update(index=i,khz=khz,full=f["id"],narrow=p["id"],wide=w["id"])
            assert khz not in pairs[i,r["face"]]
            pairs[i,r["face"]][khz]=r
            for label,ref in zip(("full","narrow"),z[:2],strict=True):
                for k in ("slip_mm","spring_N","lower_mm","button_mm","wrist_Nm","duty_ratio","tip_mm"):
                    r["vs_"+label+"_"+k]=r[k]-ref[k] if r[k] is not None else None
        data.extend(z)
    assert len(data)==576
    for by_clock in pairs.values():
        a,b=by_clock[4],by_clock.get(8)
        if b:
            assert all(a[k]==b[k] for k in ("seed","motor","task","mode","wrist_us","slot_us"))
            delta=b["slip_mm"]-a["slip_mm"]
        else:
            assert a["mode"]!="M" and a["task"]!="Stick"
            delta=None
        for r in by_clock.values():
            available=b is not None
            r.update(coarse=a["id"],fine=b and b["id"],clock_mm=delta,
                     pair_pass=available and bool(a["band"] and b["band"] and abs(delta)<=1.)
                        if available else None)
    return data


def switches(g):
    prior={canonical(r["initial"]):r for k in ("switchauto","switchcorners") for r in g[k]}
    ordered=g["wideswitch"]
    assert [r["initial"] for r in ordered]==list(switch_wide.cases())
    by_pair={}
    for a,b in switch_auto.marks(ordered[:32]):
        assert a["metrics"]["estimated"]!=b["metrics"]["estimated"]
        for q in (a,b):
            by_pair[q["id"]]=(a,b)
    by_clock={}
    data=[]
    for r in ordered:
        c=r["initial"]
        ref=prior.get(canonical({k:v for k,v in c.items() if k!="strip_span"}))
        item=switch_report.extract(r)
        p=switch_report.extract(ref) if ref else None
        if ref:
            assert ref["assets_sha256"]!=r["assets_sha256"]
        pair=by_pair.get(r["id"])
        if pair:
            delta=hand.park_request.max_button(pair[1])-hand.park_request.max_button(pair[0])
        original=p and p["worst_early_late_mm"]
        item.update(width_mm=64,old=ref and ref["id"],old_extra=p and p["extra"],old_mm=original,
                    width_delta_mm=(item["worst_early_late_mm"]-original) if p else None,
                    worst_input=switch_wide.worst(c),mark_delta_mm=delta if pair else None,
                    mate=pair and pair[int(item["mark_mm"]<0.)]["id"])
        key=canonical({k:v for k,v in c.items() if k!="dt"})
        if item["khz"]==4:
            assert key not in by_clock
            by_clock[key]=item
        a=by_clock[key]
        item.update(coarse=a["id"],clock_mm=item["worst_early_late_mm"]-a["worst_early_late_mm"])
        data.append(item)
    assert len(by_clock)==18 and len(data)==39 and len(by_pair)==32
    return data

def plot(g):
    z=results(g)
    marks=switches(g)
    fig,axes=plt.subplots(2,2,figsize=(12.,7.4),gridspec_kw=dict(width_ratios=(1.19,1.)))
    a,b,p,q=axes.flat
    fig.subplots_adjust(left=.08,right=.969,top=.803,bottom=.126,hspace=.461,wspace=.212)
    fig.text(.035,.932,"The same 64 mm tip across seven assisted motions",fontsize=16,weight="bold")
    fig.text(.035,.876,"Uniform mass model   /   both motors   /   all available 4 and 8 kHz trials   /   ideal two-stage spring with delayed drive",fontsize=9.7,color="#455d6b")
    for j,name in enumerate(FACES):
        v=[r for r in z if r["face"]==name]
        x=np.arange(len(TASKS))+(j-1)*.22
        y=[high([r for r in v if r["task"]==t],"slip_mm") for t in TASKS]
        a.bar(x,y,.205,color=COLORS[(4,1,0)[j]],label=name)
        for i,mode in enumerate("MEA"):
            pool=[r for r in v if r["mode"]==mode and r["task"] in ("Load","Unload")]
            xx=i+(j-1)*.212
            b.scatter([xx]*len(pool),[r["spring_room_N"] for r in pool],
                      c=COLORS[(4,1,0)[j]],alpha=.67,s=17,marker="so^"[j])
    a.set(xticks=np.arange(len(TASKS)),xticklabels=TASKS,ylabel="Largest drift (mm)",ylim=(0,12.))
    a.tick_params(axis="x",labelsize=8.4)
    a.legend(ncol=1,loc="upper left",fontsize=8,frameon=False,bbox_to_anchor=(.04,1.034))
    a.plot([3.61,5.39],[8.,8.],ls="--",c="#3d4b58",lw=1.)
    a.set_title("A    The narrowest end loses a plate check",loc="left",fontsize=11.)
    b.axhline(0.,lw=1,ls="--",c="#ba4325")
    b.set(xticks=range(3),xticklabels=("Reference","Execution","Registration"),
          ylabel="36 N minus peak spring force (N)",ylim=(-.09,None))
    b.set_title("B    Little spring margin on unload",loc="left",fontsize=11.)
    pair=marks[:32]
    for ax in (p,q):
        ax.axhline(1.50,color="#798589",ls="--",lw=1.1)
        ax.axhline(1.60,color=COLORS[1],ls=":",lw=1.25)
    for i,k in enumerate((-1,1)):
        h=[r for r in pair if r["mark_mm"]*k>0]
        for r in h:
            p.plot([r["old_mm"]]*2,[r["old_mm"],r["worst_early_late_mm"]],color="#bdc6cf",lw=.8)
        p.scatter([r["old_mm"] for r in h],[r["worst_early_late_mm"] for r in h],
                  c=COLORS[(1,0)[i]],marker="o^"[i],s=21,label=f'{.4*k:+.1f} mm mark',zorder=3)
    limits=(min(low(pair,k) for k in ("old_mm","worst_early_late_mm"))-.02,1.63)
    p.plot(limits,limits,color="#56687b",lw=.7)
    p.set(xlim=limits,ylim=limits,xlabel="44 mm tip residual travel (mm)",ylabel="64 mm tip residual (mm)")
    p.legend(loc="lower right",frameon=False,fontsize=8.3)
    p.set_title("C    All 32 registration pairs",loc="left",fontsize=11.)
    for i,mode in enumerate("MEA"):
        u=sorted((r for r in marks if r["worst_input"] and r["mode"]==mode),key=lambda r:r["khz"])
        assert [r["khz"] for r in u]==[4,8,16]
        q.plot(range(3),[r["worst_early_late_mm"] for r in u],c=COLORS[i],lw=1.5,
               marker="o^D"[i],ms=5,label=mode)
    q.set(xticks=range(3),xticklabels=("4","8","16"),xlabel="Integration rate (kHz)",
          xlim=(-.26,2.26),ylim=(1.14,1.64),ylabel="64 mm tip residual (mm)")
    q.legend(ncol=1,fontsize=8.6,frameon=False,loc="center right",bbox_to_anchor=(1.02,.367))
    q.set_title("D    Previously tight 36 mm handle",loc="left",fontsize=11.)
    fig.text(.034,.021,"Dashed lines mark 8 mm plate drift and the 1.50 mm release goal. Dotted lines mark the 1.60 mm requirement. M, E and A are in panel B order.",fontsize=9.,color="#445e6b")
    save(fig,"common")


def report(g):
    z=results(g)
    s=switches(g)
    f,n,w=z[::3],z[1::3],z[2::3]
    assert [count(t,"band") for t in (f,n,w)]==[192,187,192]
    assert all(r["passed"] and r["extra"] for r in s)
    assert len(set(r["id"] for r in z))==576
    used=[r for r in w if r["task"] in ("Load","Unload")]
    tight=min(w,key=lambda r:r["spring_room_N"])
    near=min(used,key=lambda r:r["lower_mm"])
    lines=["# F38v and F38y · one end across assisted chores","",
        "![Seven assisted motions and vacuum release](figures/common.svg)","",
        "The 64 mm end meets all 192 targets, tied with the full",
        "control. The 44 mm step misses five. On both stepped",
        "ends the fingertip projects 14 mm from a 104 mm heel.",
        "Keep the 64 mm end for cloth and mass checks. These",
        "results give no reason to eliminate the full pad.",
        "Every pose, handle family and installation here is synthetic.","",
        "## What is matched","",
        "There are 176 new trials plus 16 identical reference",
        "transfers from [F38s](nosearea.md), each compared with the",
        "same motion using the full and 44 mm ends. Matched case,",
        "clock, seed, mode and motor are fixed. Each widened input",
        "differs from the earlier stepped input in strip width alone.",
        "Every model hash changes. [Compilation tests](../tests/test_common_nose.py)",
        "check the actual collision shapes on all fingers, aliases,",
        "equal masses and changing inertia on each route. These",
        "versions have a uniform 65 g pad and the original carrier.",
        "The Early spring is idealized, with the programmed 24 mm/s",
        "opening on the stick tool and 21 mm/s on the others.","",
        "Motion and drive flags are separated. No retries or",
        "interventions. A target includes original checks, 36 N",
        "spring and 40 mm/s shaft and slide limits, 8 mm plate",
        "drift and 2 mm guide distance on rack motion, 1.60 mm",
        "button and 36 mm/s on the stick vacuum. The last column",
        "requires both targets and ≤1 mm drift change at the second",
        "rate. Only paired runs can enter that column.","",
        "| End (mm) | Motion /192 | Drive /192 | Targets /192 | Plate targets /32 | 4 and 8 kHz /72 |",
        "|---|---:|---:|---:|---:|---:|"]
    for name,a in zip(FACES,(f,n,w),strict=True):
        plates=[r for r in a if r["lower_mm"] is not None]
        fine=[r for r in a if r["khz"]==8]
        lines.append(f'| {name} | {count(a,"motion")} | {count(a,"drive")} | {count(a,"band")} | '+
                     f'{count(plates,"band")} | {count(fine,"pair_pass")} |')
    lines+=["",
        "## Measured maxima on the 64 mm simulation","",
        "Drift means movement relative to the held object reference.",
        "Plate distances use the full tracked route and an audited",
        "lower bound. Clock Δ is absolute, for paired cases only.",
        "Tip margin is the smallest modeled stability distance.",
        "See the [trial rows](common.csv) for wheel slip, pressure,",
        "contact, wrist duty, jaw stroke and paired changes.","",
        "| Task | Runs | Drift (mm) | Clock Δ (mm) | Wrist (N m) | Spring (N) | Shaft (mm/s) | Slide (mm/s) | Tip min (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for t in TASKS:
        a=[r for r in w if r["task"]==t]
        change=max(abs(r["clock_mm"]) for r in a if r["clock_mm"] is not None)
        lines.append(f'| {t} | {len(a)} | {high(a,"slip_mm"):.3f} | {change:.3f} | {high(a,"wrist_Nm"):.3f} | '+
                     f'{high(a,"spring_N"):.4f} | {high(a,"shaft_mm_s"):.3f} | {high(a,"slider_mm_s"):.3f} | {low(a,"tip_mm"):.2f} |')
    lines+=["","## Keep control and sensing separate","",
        "| Mode | Targets | Peak plate drift (mm) | Minimum plate clearance (mm) | Least spring room (N) |",
        "|---|---:|---:|---:|---:|"]
    for mode,name in zip("MEA",("M · exact reference","E · execution","A · limited sensing"),strict=True):
        a=[r for r in w if r["mode"]==mode]
        q=[r for r in used if r["mode"]==mode]
        lines.append(f'| {name} | {count(a,"band")}/{len(a)} | {high(q,"slip_mm"):.3f} | '+
                     f'{low(q,"lower_mm"):.3f} | {low(a,"spring_room_N"):.4f} |')
    lines+=["",
        "4 kHz covers all three modes. The higher rate repeats M",
        "for every task, plus E and A on stick returns. The two",
        "narrowest margins on the wider plate hand both occur on",
        f'unload with seed {tight["seed"]}. E index {tight["index"]} has {tight["spring_room_N"]:.4f} N spring room.',
        f'A index {near["index"]} has {near["lower_mm"]:.3f} mm minimum plate distance.',
        "Both need the new housing and 8 kHz checks. This is a",
        "much smaller clearance than M suggests.","",
        "These are assisted cycles with synthetic stations, known",
        "storage, the existing trajectories and registration checks.",
        "Level and bevel are Swiffer proxies. The counter has a",
        "known obstacle arrangement. Rack tests still use a tray",
        "and sleeve. Sink trials keep the fixed brush and valve.",
        "A counts limited sensing in these prepared scenes only.",
        "Neither real tools nor a held-out ordinary home were used.","",
        "## Marked handle challenge",""]
    pairs=s[:32]
    late=max(pairs,key=lambda r:r["old_mm"])
    assert late["worst_input"]
    better=sum(r["width_delta_mm"]<0. for r in pairs)
    lines+=[
        f'On the larger end all 32 registered A button cases meet',
        f'1.50 mm, up from {count(pairs,"old_extra")}/32 with the 44 mm tip. {better}/32 improve.',
        f'The change ranges from {low(pairs,"width_delta_mm"):+.4f} to {high(pairs,"width_delta_mm"):+.4f} mm.',
        f'The largest new A reading on these pairs is {high(pairs,"worst_early_late_mm"):.4f} mm.',
        f'At fixed width, changing only the mark changes all 16',
        f'pose estimates. The largest absolute button change is',
        f'{max(abs(r["mark_delta_mm"]) for r in pairs):.4f} mm. The 4 to 8 kHz change reaches',
        f'{max(abs(r["clock_mm"]) for r in pairs):.4f} mm. An assumed label is assistance.',
        "",
        "Keep the previous worst A start at 36 mm diameter,",
        "−0.4 mm mark, +20 mm switch and 1,200 N/m return spring.",
        "Add M and E, then refine all three. The following residuals",
        "are in mm. Button motion is required, followed by release.",
        "The 1.50 mm target is separate from the 1.60 mm gate.","",
        "| Mode | 4 kHz | 8 kHz | 16 kHz |",
        "|---|---:|---:|---:|"]
    for mode in "MEA":
        rows=sorted((r for r in s if r["worst_input"] and r["mode"]==mode),key=lambda r:r["khz"])
        values=" | ".join(f'{r["worst_early_late_mm"]:.6f}' for r in rows)
        lines.append(f"| {mode} | {values} |")
    lines+=["",
        f'The initial tight A reading drops from {late["old_mm"]:.6f} to',
        f'{late["worst_early_late_mm"]:.6f} mm at unchanged timing. All 39 finish with the',
        f'button released. Peak drive speed is {high(s,"peak_axis_mm_s"):.3f} mm/s. Through',
        f'the hold the smallest observed contact is {low(s,"least_contact_N"):.3f} N',
        f'and minimum pressed travel {low(s,"least_travel_mm"):.3f} mm. This is one selected',
        "start family. Mark accuracy and real button loads remain open.",
        "Assess the CAD moments before using the larger tip on a prototype.","",
        "[39 switch tests](wideswitch.csv) · [earlier marked release](switches.md) ·",
        "[Protocol](../paper/experiments.md). Run `python -m scripts.common_report`.","",
        *sources({k:g[k] for k in NEW.split()}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        g=groups(INPUTS)
        write_table(E/"common.csv",results(g))
        write_table(E/"wideswitch.csv",switches(g))
        style()
        plot(g)
        (E/"common.md").write_text(report(g))
