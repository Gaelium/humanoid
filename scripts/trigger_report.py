"""F38l–m. Trigger release at fixed delay and unchanged guard times."""
import numpy as np
from robot.storage import Budget
from scripts import release_return,trigger_margin,press_broad,middle_report
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import reading,traffic,high

INPUTS=middle_report.INPUTS+" lastpress pressmargin"
LAWS=(*release_return.VARIANTS,("early",.024),("middle",.027))
TITLES=("Staged 21","Middle 21","Early 21","Middle 24","Early 24","Middle 27")


def test_trace(r,laws=LAWS):
    c,m=r["initial"],r["metrics"]
    trace=m["separation"]
    data=np.array(trace["series"])
    assert data.shape==(101,14)
    t=data[:,0]
    tick=c["dt"]*1000
    np.testing.assert_allclose(t,np.arange(-10.,240.01,2.5)+tick,atol=1.e-6,rtol=0.)
    command=trace["command_ms"]
    assert command==(0. if r["mode"]=="M" else 25.)
    assert t[data[:,1]>0][0]==command+tick
    assert abs(trace["slider_mm_s"]-max(abs(x) for x in trace["peak"][6:8]))<2.e-6
    assert trace["slider_mm_s"]>=np.abs(data[:,6:8]).max()-1.e-6
    # Grip effort is negative during closure. Use the first force reversal
    # from the 2.5 ms samples. This is different from button disengagement.
    opening=np.flatnonzero((t>=command)&(data[:,8]>=0.))
    before=data[4]
    check=data[72]
    assert check[0]==170.+tick and check[13]==m["late_fast_mm"]
    assert (max(m["early_fast_mm"],m["late_fast_mm"])>=1.8)==("switch_margin" in r["events"])
    assert (max(m["early_mm"],m["late_mm"])>=2.)==("switch_order" in r["events"])
    return dict(index=c["matched_case"],khz=round(1.e-3/c["dt"]),profile=c["series"]["spring"],
        opening_mm_s=1000*c["series"]["opening"],condition=laws.index(press_broad.key(r)),
        request_ms=command,unloaded_ms=t[opening[0]]-tick if len(opening) else None,
        at_guard_ms=check[0],trigger_mm=check[13],early_mm=m["early_mm"],late_mm=m["late_mm"],
        shaft_change_mm=check[2]-before[2],shaft_at_mm=check[2],spring_at_N=check[8],
        init_spring_mm=.5*(before[4]+before[5])-before[2],
        spring_at_mm=.5*(check[4]+check[5])-check[2],
        rack_change_mm=.5*(check[4]+check[5]-before[4]-before[5]),
        center_mm=check[11],window_slide_mm_s=trace["slider_mm_s"],
        window_shaft_mm_s=trace["shaft_mm_s"],peak_axis_mm_s=press_broad.max_speed(r),
        worst_early_late_mm=press_broad.max_button(r),release_margin_mm=1.60-press_broad.max_button(r))


def results(g):
    assert press_broad.choose(g)==("early",.024)
    (before,after),(fine,small)=middle_report.sets(g)
    rows=[]
    for name,expected in (("lastpress",release_return.sticks()),("pressmargin",trigger_margin.cases())):
        for r,c in zip(g[name],expected,strict=True):
            assert r["initial"]==c
            d=c["series"]
            prior=None
            if d["opening"]==.021 and d["spring"]!="early":
                pool=(before,after) if c["dt"]==.00025 else (fine,small)
                control=pool[int(d["spring"]=="middle")].get(c["matched_case"])
                if control:
                    assert c==dict(control["initial"],release_trace=True)
                    assert r["assets_sha256"]==control["assets_sha256"]
                    assert r["events"]==control["events"]
                    assert {k:v for k,v in r["metrics"].items() if k!="separation"}==control["metrics"]
                    prior=control["id"]
            rows.append(dict(**reading(r),**traffic(r),**test_trace(r),parent=prior))
    assert len(rows)==72 and sum(bool(r["parent"]) for r in rows)==16
    return rows


def plot(g):
    rows=results(g)
    ids={r["id"]:r for k in ("lastpress","pressmargin") for r in g[k]}
    fig,axes=plt.subplots(2,3,figsize=(13.4,7.25))
    fig.subplots_adjust(left=.068,right=.98,bottom=.104,top=.84,hspace=.48,wspace=.28)
    fig.text(.03,.95,"A delayed opening leaves the trigger depressed longer",fontsize=17.,weight="bold")
    fig.text(.03,.899,"Assisted stick return    /    12 matched starts per panel    /    title gives spring and shaft command in mm/s",
             color="#455d6b",fontsize=10.)
    for j,a in enumerate(axes.flat):
        q=[r for r in rows if r["condition"]==j]
        for r in q:
            data=np.array(ids[r["id"]]["metrics"]["separation"]["series"])
            h=("M","E","A").index(r["mode"])
            a.plot(data[:,0],data[:,13],color=COLORS[h],lw=1.16,ls="-" if r["khz"]==8 else "--",alpha=.86)
        a.axvline(170.,lw=.9,color="#334856",ls=":")
        a.plot([170.,241.],[1.80,1.80],lw=1.4,c="#b3412d")
        a.plot([170.,241.],[1.60,1.60],lw=1.35,c="#587482",ls="--")
        a.set(xlim=(-10,241),ylim=(-.08,3.92))
        peak=high(q,"trigger_mm")
        a.set_title(f'{chr(65+j)}    {TITLES[j]}     /     {peak:.3f} mm',loc="left",fontsize=10.7)
        if not j%3:
            a.set_ylabel("Button travel (mm)")
        if j>=3:
            a.set_xlabel("Time from release (ms)")
    for j,label in enumerate(("M","E","A")):
        axes[0,0].plot([],[],c=COLORS[j],label=label)
    axes[0,0].legend(ncol=3,fontsize=8,frameon=False,loc="lower left")
    fig.text(.07,.019,"Labels give the largest reading at the guard. Solid curves use 8 kHz. Dashed curves use 4 kHz. Limits from 170 ms are 1.80 mm (red) and 1.60 mm (gray).",
             fontsize=9.,color="#455d6b")
    save(fig,"trigger")


def rates(g):
    z=results(g)
    ids={r["id"]:r for k in ("lastpress","pressmargin") for r in g[k]}
    fig,axes=plt.subplots(1,2,figsize=(11.8,4.9))
    fig.subplots_adjust(left=.079,right=.98,bottom=.215,top=.78,wspace=.22)
    fig.text(.036,.918,"Faster opening spends the available drive speed",fontsize=16.,weight="bold")
    fig.text(.036,.85,"Release window    /    maximum absolute speed over 12 approaches per setting",
             color="#455d6b",fontsize=10.)
    for j,a in enumerate(axes):
        for i,key in enumerate(("window_shaft_mm_s","window_slide_mm_s")):
            rows=[r for r in z if r["condition"]==4+j]
            data=np.array([ids[r["id"]]["metrics"]["separation"]["series"] for r in rows])
            cmd_time=data[:,:,0]-np.array([1./r["khz"] for r in rows])[:,None]
            np.testing.assert_allclose(cmd_time,np.tile(np.arange(-10.,240.01,2.5),(len(rows),1)),atol=1.e-6,rtol=0.)
            axes_at=[3] if i==0 else [6,7]
            y=np.abs(data[:,:,axes_at]).max(axis=(0,2))
            peak=high(rows,key)
            assert y.max()<=peak+2.e-6
            label=("Shaft","Slides")[i]
            a.plot(cmd_time[0],y,color=COLORS[i],lw=1.8,label=f"{label}    /    {peak:.2f} mm/s")
        a.axvline(25.,color="#677b86",ls=":",lw=1.)
        a.axvline(170.,color="#677b86",ls=":",lw=1.)
        a.axhline(36.,lw=1.2,c="#b3412d")
        a.set(xlim=(-10.,240.),ylim=(-1.,38.),xlabel="Time from release (ms)")
        a.set_title(TITLES[4+j]+" mm/s",loc="left",fontsize=11.)
        a.legend(loc="lower right",fontsize=8.,framealpha=.92)
    axes[0].set_ylabel("Speed (mm/s)")
    fig.text(.053,.047,"Samples every 2.5 ms. Legends give full-rate local peaks. Dotted lines mark delayed onset and guard. Red marks the 36 mm/s screen.",fontsize=9.)
    save(fig,"trigger_speed")


def report(g):
    z=results(g)
    lines=["# F38l and F38m · unloading the vacuum switch","",
        "![Button travel at matched rates](figures/trigger.svg)","",
        "The earlier second spring with 24 mm/s opening passes this small",
        "transfer screen. Its largest button travel outside the permitted",
        "period is 1.514 mm. Changing just the speed to 27 mm/s with the",
        "Middle spring also recovers the ordinary gate. Its 1.637 mm exceeds",
        "the stricter 1.60 mm reserve criterion.","",
        "Use the same assisted stick reference and stepped M6 jaw for",
        "two seeds in M, E and A at 4 and 8 kHz. M starts opening at",
        "release. E and A first send positive demand 25 ms later.",
        "Keep all delays and tests fixed. Fast travel must stay within",
        "1.80 mm, with the sampled switch below 2.00 mm. The F38m",
        "screen also reserves 4 mm/s on the 40 mm/s motion gate.","",
        "| Spring and mm/s | Ordinary passes | Max travel (mm) | Room to 1.60 (mm) | Peak speed (mm/s) | Max wrist (N m) | Min tip (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for j,title in enumerate(TITLES):
        q=[r for r in z if r["condition"]==j]
        worst=max(q,key=lambda r:r["worst_early_late_mm"])
        assert len(q)==12 and worst["index"]==199 and worst["trigger_mm"]==worst["worst_early_late_mm"]
        lines.append(f'| {title} | {sum(r["passed"] for r in q)}/12 | {worst["trigger_mm"]:.4f} | '
             f'{worst["release_margin_mm"]:+.4f} | {high(q,"peak_axis_mm_s"):.2f} | '
             f'{high(q,"wrist_Nm"):.2f} | {min(r["tip_mm"] for r in q):.2f} |')
    lines+=["","The speed column takes the peak over the full task, both hands,",
        "both slides and the corresponding shaft speeds at the pinion.",
        "Staged is the earlier control. It missed [light grip targets](seat.md).",
        "Early 21 and Middle 24 both narrowly fail on the same E start at",
        "8 kHz. The first 48 cases include 16 exact control repetitions",
        "against [F38h](serial.md) and [F38j](middle.md), after removing",
        "only the extra observer. All common scores, events and asset hashes match.","",
        "## What the hand does on E 199 at 8 kHz","",
        "| Spring and mm/s | Shaft opens (mm) | Racks open (mm) | Initial flex (mm) | Flex at guard (mm) | Spring (N) | Button (mm) | Unloaded (ms) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in sorted((r for r in z if r["index"]==199 and r["khz"]==8),key=lambda r:r["condition"]):
        assert r["request_ms"]==25. and r["mode"]=="E"
        cols=("shaft_change_mm","rack_change_mm","init_spring_mm","spring_at_mm","spring_at_N","trigger_mm")
        lines.append(f'| {TITLES[r["condition"]]} | '+" | ".join(f"{r[k]:.3f}" for k in cols)+
                     f' | {r["unloaded_ms"]:.1f} |')
    lines+=["","Values are travel per side, with a mean over the two racks.",
        "Flex is rack position minus shaft travel. At the same 24 mm/s,",
        "the shaft moves almost equally for both springs. Earlier engagement",
        "stores less travel before opening and relieves more button pressure",
        "by the guard. A negative spring force still holds the grip. Unloading",
        "is the first nonnegative spring force sample and can occur well after",
        "the button clears. The instrument reads command and force at the",
        "start of the step and state at its end. Guard readings are at 170 ms",
        "plus one step. The 2.5 ms observation interval limits timing precision.","",
        "![Drive envelopes](figures/trigger_speed.svg)","",
        "Use Early 24 only for the wider assisted stick regression. Keep",
        "the controls for the other tasks and preserve the same mechanical",
        "spring across chores for that comparison. No measured switch,",
        "calibrated [spring pack](cell.md) or free-standing pickup is implied.","",
        "[All observations](trigger.csv) include IDs, prior matches, guard",
        "times, both sampled and fast measurements and drive limits.",
        "Traces are in the source records. Regenerate with `python -m scripts.trigger_report`.","",
        *sources({k:g[k] for k in ("lastpress","pressmargin")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        g=groups(INPUTS)
        write_table(E/"trigger.csv",results(g))
        style()
        plot(g)
        rates(g)
        (E/"trigger.md").write_text(report(g))
