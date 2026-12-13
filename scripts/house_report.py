"""F40b. Unchanged non-plate starts with revised jaw masses and guard."""
from collections import defaultdict

import mujoco
import numpy as np

from robot import stand,counter,sink
from robot.ledger import canonical,digest
from robot.storage import Budget
from scripts import common_report as prior,profile_report as loads,guard_house as gh
from scripts import switch_wide,switch_report
from scripts.cloth_report import E,groups,sources,write_table,style,save,COLORS,plt

INPUTS=" ".join(list(gh.INPUTS.values())+list(gh.INPUTS))
LEVELS=("estimate",*gh.BUILD)
NAMES=("Original","Assembly","Enclosure","Allowance")
PANELS=("Stick","Level","Bevel","Counter","Sink","Switch")
TABLES=("houseguard","houseclock","household","switch16")
MEASURES=("slip_mm","spring_N","wrist_N","wrist_Nm","tip_mm","shaft_mm_s","slider_mm_s","button_mm",
          "brush_N","scrub_peak_N","coverage","pressure_band","travel_mm")
BUILDERS={"stand":stand.build,"counter":counter.build,"sink":sink.build}


def verify_group(rows):
    control=rows["estimate"]
    c=control["initial"]
    builder=BUILDERS[c["model"]]
    _,m,_,xml,*_=builder(c)
    assert digest(xml.encode())==control["assets_sha256"],control["id"]
    changes={"estimate":(0,0.)}
    for level in gh.BUILD:
        r=rows[level]
        assert r["initial"]==dict(c,build_mass=level)
        xml_hash,n,e=loads.compiled(r["initial"],m,builder)
        assert xml_hash==r["assets_sha256"] and n==7
        changes[level]=(n,e)
    return changes


def ordered(g,n):
    old=gh.INPUTS[n]
    refs=g[old]
    inputs=[r["initial"] for r in refs]
    extra=gh.complete(inputs)
    assert [r["initial"] for r in g[n]]==list(gh.tests(inputs))
    known={(canonical(r["initial"]),r["initial"].get("build_mass","estimate")):r for r in refs+g[n]}
    assert len(known)==4*(len(refs)+len(extra))
    for x in inputs+extra:
        row={k:known[canonical(x if k=="estimate" else dict(x,build_mass=k)),k] for k in LEVELS}
        yield row


def compile_sink():
    assert mujoco.__version__=="4.1.0"
    g=groups("widewash guardwash")
    tests=[verify_group(r) for r in ordered(g,"guardwash")]
    assert len(tests)==24
    print(mujoco.__version__,len(tests)*4,"compiled",max(t[k][1] for t in tests for k in LEVELS))


def delta(a,b,k):
    return b[k]-a[k] if a[k] is not None else None


def observation(panel,r):
    a=prior.audit(r)
    c,m=r["initial"],r["metrics"]
    button=panel=="guardsense"
    state=switch_report.extract(r) if button else {}
    speed=max(a["shaft_mm_s"],a["slider_mm_s"])
    a.update(panel="Switch" if button else a["task"],level=c.get("build_mass","estimate"),
             index=c["matched_case"],khz=round(1./c["dt"]/1000.),
             start=gh.key(c),speed_mm_s=speed,
             stricter=bool(a["band"] and a["slip_mm"]<=8. and a["extra"] is not False),
             mark_mm=state.get("mark_mm"),offset_mm=state.get("button_mm"),
             worst_input=switch_wide.worst(c) if button else None,
             registration_mm=m.get("position_mm"),verified_mm=m.get("verified_mm"),
             first_s=min(r["event_s"].values(),default=None))
    assert a["face"]=="14 × 64" and a["retries"]==a["interventions"]==0
    if a["task"]=="Stick":
        assert a["reserve"]==(a["passed"] and a["button_mm"]<=1.60 and speed<=36.)
        assert a["extra"]==(a["passed"] and a["button_mm"]<=1.50 and speed<=36.)
    return a


def compare(panel,rows):
    changes=verify_group(rows)
    old=None
    for k in LEVELS:
        r=rows[k]
        a=observation(panel,r)
        if old is None:
            old=a
            reference=a
        for key in ("seed","motor","mode","wrist_us","slot_us","khz","panel"):
            assert old[key]==a[key]
        a.update(control=reference["id"],previous=old["id"],changed=old["events"]!=a["events"],
                 measured_bodies=changes[k][0],tensor_rel=changes[k][1])
        for field in MEASURES:
            a["delta_"+field]=delta(reference,a,field)
        yield a
        old=a


def clock(a,b):
    assert b["khz"]==2*a["khz"]
    for k in ("level","mode","panel","index","motor","seed","wrist_us","slot_us"):
        assert a[k]==b[k]
    drift=abs(b["slip_mm"]-a["slip_mm"])
    status=bool(a["band"] and b["band"] and max(a["slip_mm"],b["slip_mm"])<=8.)
    return dict(coarse=a["id"],fine=b["id"],level=a["level"],panel=a["panel"],mode=a["mode"],index=a["index"],
                motor=a["motor"],low_khz=a["khz"],high_khz=b["khz"],drift_mm=drift,stable=drift<=1.,
                same_events=a["events"]==b["events"],passed=status,paired=status and drift<=1.,
                stricter=a["stricter"] and b["stricter"] and drift<=1.,
                **{"change_"+k:delta(a,b,k)for k in MEASURES if k!="slip_mm"})


def peak(z,k):
    return max((r[k] for r in z if r[k] is not None),default=None)


def summarize(z,pairs,k,panel,mode):
    x=[r for r in z if (r["level"],r["panel"],r["mode"])==(k,panel,mode)]
    y=[r for r in pairs if (r["level"],r["panel"],r["mode"])==(k,panel,mode) and r["low_khz"]==4]
    assert len(x)==2*len(y)+int(panel=="Switch")
    return dict(level=k,panel=panel,mode=mode,n=len(x),passed=sum(q["passed"] for q in x),
                band=sum(q["band"] for q in x),extra=sum(q["stricter"] for q in x),
                clocks=len(y),paired=sum(q["paired"] for q in y),stable=sum(q["stable"] for q in y),
                worst_delta_mm=peak(y,"drift_mm"),worst_pair=max(y,key=lambda r:r["drift_mm"])["coarse"],
                **{name:peak(x,name) for name in ("speed_mm_s","wrist_N","wrist_Nm","spring_N",
                                  "slip_mm","button_mm","brush_N","scrub_peak_N","tip_mm")})


def results(g):
    base=gh.controls()
    for n in gh.INPUTS.values():
        assert [r["initial"] for r in g[n]]==base[n]
    data=[]
    clocks=defaultdict(dict)
    for panel in gh.INPUTS:
        for rows in ordered(g,panel):
            for r in compare(panel,rows):
                key=(panel,r.pop("start"),r["level"])
                assert r["khz"] not in clocks[key]
                clocks[key][r["khz"]]=r
                data.append(r)
    pairs=[]
    checks=[]
    for group in clocks.values():
        a,b=group[4],group[8]
        pair=clock(a,b)
        pairs.append(pair)
        assert bool(a["worst_input"])==(16 in group)
        if 16 in group:
            d=group[16]
            high=clock(b,d)
            pairs.append(high)
            checks.append(dict(level=a["level"],mode=a["mode"],index=a["index"],coarse=a["id"],middle=b["id"],
                               fine=d["id"],drift4=a["button_mm"],drift8=b["button_mm"],drift16=d["button_mm"],
                               residual_mm=high["change_button_mm"],reserve16=d["reserve"],extra16=d["extra"],
                               slip8_16_mm=high["drift_mm"],slip4_8_mm=pair["drift_mm"]))
    stats=[summarize(data,pairs,k,p,m) for k in LEVELS for p in PANELS for m in "MEA"]
    assert (len(data),len(pairs),len(checks))==(924,468,12)
    return data,pairs,stats,checks


def subset(data,*,panel=None,level=None):
    return [r for r in data if (panel is None or panel==r["panel"]) and
            (level is None or level==r["level"])]


def caption(k):
    return NAMES[LEVELS.index(k)]


def plot(tables):
    rows,pairs,_,checks=tables
    style()
    fig,axes=plt.subplots(2,2,figsize=(12.3,7.5))
    fig.subplots_adjust(left=.088,right=.963,bottom=.102,top=.831,wspace=.27,hspace=.53)
    fig.suptitle("The vacuum switch is still close to its release limit",x=.028,y=.979,ha="left",
                 weight="bold",fontsize=17)
    fig.text(.028,.914,"64 mm tip   /   231 matched observations × 4 configurations   /   development cases with assists",
             fontsize=11)
    a,b,c,d=axes.ravel()
    names=("Vacuum","Level","Bevel","Counter","Sink","Switch")
    for ax,title in zip(axes.ravel(),("A   Largest grip drift","B   Highest spring force",
        "C   Change in grip drift between 4 and 8 kHz","D   Switch motion outside the press window"),strict=True):
        ax.set_title(title,loc="left",fontsize=11,pad=10)
        ax.grid(axis="y",alpha=.22)
    for ax in (a,b,c):
        ax.set_xticks(range(6),names,fontsize=9)
    a.set_ylabel("Grip drift  (mm)")
    a.set_ylim(1.5,8.3)
    b.set_ylabel("Spring load  (N)")
    b.set_ylim(34.,36.15)
    c.set_ylabel("Absolute change  (mm)")
    a.axhline(8.,color="#843a33",ls="--",lw=1.)
    b.axhline(36.,color="#843a33",ls="--",lw=1.)
    for i,k in enumerate(LEVELS):
        dx=(i-1.5)*.16
        x=np.arange(len(PANELS))+dx
        for ax,field in ((a,"slip_mm"),(b,"spring_N")):
            maxima=[peak(subset(rows,panel=p,level=k),field) for p in PANELS]
            ax.scatter(x,maxima,color=COLORS[i],s=33,label=NAMES[i],zorder=4)
        for j,p in enumerate(PANELS):
            values=[r["drift_mm"] for r in subset(pairs,panel=p,level=k) if r["low_khz"]==4]
            c.scatter(np.full(len(values),x[j]),values,color=COLORS[i],s=14,alpha=.7)
        for h,marker in ((4,"o"),(8,"^"),(16,"s")):
            obs=[r["button_mm"] for r in subset(rows,panel="Switch",level=k) if r["khz"]==h]
            d.scatter(i+{4:-.18,8:0.,16:.18}[h]+np.linspace(-.045,.045,len(obs)),obs,marker=marker,
                      color=COLORS[i],alpha=.88,s=24)
    d.set_xticks(np.arange(4),NAMES,fontsize=9)
    d.set_ylabel("Peak early or late drift  (mm)")
    d.axhline(1.50,lw=1.2,color="#ad7820",ls="--")
    d.axhline(1.60,lw=1.2,color="#843a33",ls="--")
    d.set_ylim(.84,1.635)
    d.text(-.36,.888,"4 kHz   ●     8 kHz   ▲     16 kHz   ■",fontsize=8)
    a.legend(loc="lower left",ncol=2,fontsize=8,framealpha=.95,markerscale=.8)
    save(fig,"houseguard")


def report(g,tables):
    rows,pairs,stats,checks=tables
    tests=[r for r in pairs if r["low_khz"]==4]
    narrow=[r for r in rows if not r["stricter"]]
    button=subset(rows,panel="Switch")
    wash=subset(rows,panel="Sink")
    counters=subset(rows,panel="Counter")
    n=len(rows)
    total=sum(len(g[k]) for k in gh.INPUTS)
    assert n==924 and total==725
    assert all(r["band"] and r["slip_mm"]<=8. and not r["changed"] for r in rows)
    assert all(r["paired"] for r in pairs)
    assert all(r["reserve"] and r["mode"]=="A" and r["offset_mm"]==-20 and
               not r["worst_input"] for r in narrow)
    assert all(r["extra16"] for r in checks)
    result=[]
    for p in PANELS:
        z=subset(rows,panel=p)
        s=subset(tests,panel=p)
        result.append(f"| {p} | {len(z)} | {len(s)} | {peak(s,'drift_mm'):.4f} | {peak(z,'slip_mm'):.3f} | "
                      f"{peak(z,'spring_N'):.3f} | {peak(z,'speed_mm_s'):.3f} | {peak(z,'wrist_Nm'):.3f} | "
                      f"{min(r['tip_mm'] for r in z):.1f} |")
    build=[]
    for level in LEVELS:
        z=subset(rows,level=level)
        a=subset(tests,level=level)
        y=subset(button,level=level)
        build.append(f"| {caption(level)} | {sum(r['paired'] for r in a)}/{len(a)} | {peak(z,'spring_N'):.3f} | "
                     f"{max(abs(r['delta_spring_N']) for r in z):.3f} | "
                     f"{max(abs(r['delta_slip_mm']) for r in z):.3f} | {peak(y,'button_mm'):.4f} | "
                     f"{sum(r['extra'] for r in y)}/{len(y)} |")
    lines=[f"| {caption(r['level'])} | {r['mode']} | {r['drift4']:.5f} | {r['drift8']:.5f} | "
           f"{r['drift16']:.5f} | {r['residual_mm']:+.5f} |" for r in checks]
    misses=[f"| {r['id']} | {caption(r['level'])} | {r['khz']} | {r['mark_mm']:+.1f} | "
            f"{r['button_mm']:.6f} | {r['delta_button_mm']:+.6f} |" for r in narrow]
    return "\n".join(["# What changed when the hand gained its full housing?","",
        f"F40b · {total} new non-plate simulations and {n-total} original controls.",
        "All meet their original task and drive limits. All 456 matched",
        f"4 and 8 kHz pairs agree on grip drift within {peak(tests,'drift_mm'):.4f} mm.",
        f"The 1.50 mm switch target misses {len(narrow)} of {len(button)} additional switch",
        "observations. Keep the 1.60 mm result and the tighter misses separate.",
        "These repeated starts cannot estimate success rates in unseen homes.","",
        "![Hand changes and vacuum switch](figures/houseguard.svg)","",
        "## Matched starts","",
        "Return the synthetic stick vacuum or Swiffer, scrub the counter",
        "or present a supported plate to the stationary sink implement.",
        "Fixtures, dock, assumed tool envelope, marking and reference paths",
        "remain in place. Interpret the wash as assisted. The counter",
        "test measures swept cells and pressure. Neither establishes soil",
        "removal. Stick includes the standard return. Switch is a separate",
        "panel of button, marking and registration conditions.","",
        "Each level has 96 ordinary vacuum observations, 48 Swiffer, 24",
        "counter, 24 sink and 39 switch. The 32 missing 8 kHz controls",
        "are counted once. M uses the exact reference. E adds execution",
        "error. A includes limited synthetic registration. None is general",
        "autonomy. No new search, grasp, transfer, release, stroke, support,",
        "coverage or pressure faults. No retries or human corrections.","",
        "| Motion | Runs | Rate pairs | Δ drift mm | Drift mm | Spring N | Speed mm/s | Wrist Nm | Min tip margin mm |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",*result,"",
        "Columns after rate pairs give worst values over all builds, modes",
        "and clocks. Speed is the larger of shaft and slide linear speeds.",
        f"The largest drift leaves {8.-peak(rows,'slip_mm'):.3f} mm to the 8 mm screen.",
        f"Minimum counter coverage is {100*min(r['coverage'] for r in counters):.2f}%,",
        f"minimum pressure-band fraction {100*min(r['pressure_band'] for r in counters):.2f}%,",
        f"and highest instantaneous counter force {peak(counters,'scrub_peak_N'):.2f} N.",
        f"The sink brush metric spans {min(r['brush_N'] for r in wash):.2f}–{peak(wash,'brush_N'):.2f} N.","",
        "## Build changes","",
        "[Original](common.md) has the previous mass estimate. Assembly",
        "uses the wrapper, core and the computed inertias. Enclosure grows",
        "the two carrier envelopes. Allowance includes the uncertain masses.",
        "The fixed tensors predate the small F41a carrier change. Keep",
        "[plate transfer failures](plateguard.md) in their original study.","",
        "| Build | Rate pairs | Spring N | Largest Δ N | Largest Δ drift mm | Button mm | ≤1.50 mm |",
        "|---|---:|---:|---:|---:|---:|---:|",*build,"",
        "Changes are absolute differences from the prior estimate on the",
        "same start. Compile every XML, compare the recorded asset hashes",
        "and check gains, damping, limits, friction and all geometries.",
        "Only the two carrier boxes can change when the guard is added.",
        f"Recover {sum(r['measured_bodies'] for r in rows):,} body tensors across the three revised builds.",
        f"Maximum relative inertia error {peak(rows,'tensor_rel'):.3g} in the 3.3.7 audit.",
        "The sink trajectories use CPU MuJoCo 4.1.0. Recompile those 96",
        "models separately in that pinned environment as a control.","",
        "## When the tighter switch target misses","",
        "All button returns meet 1.60 mm and 36 mm/s. These additional misses",
        "occur on A at 36 mm diameter with a −20 mm switch offset and 1,200 N/m",
        "return spring. The mark column is assumed diameter error. Compare",
        "to the same observation with original inertias.","",
        "| ID | Build | kHz | Mark mm | Excursion mm | Change mm |",
        "|---|---|---:|---:|---:|---:|",*misses,"",
        "The registered 16 kHz starts instead use +20 mm and −0.4 mm",
        "mark error. Here is the larger of early and late button excursion",
        "at each clock and the signed change from 8 to 16 kHz.","",
        "| Build | Mode | 4 kHz | 8 kHz | 16 kHz | Change mm |",
        "|---|---|---:|---:|---:|---:|",*lines,"",
        "Refine the negative offset at both mark errors, holding every",
        "other command fixed. Check the effect on the whole return before",
        "changing a release spring or accepting a measurement tolerance.","",
        "```bash","python -m scripts.house_report",
        "source scripts/gpu-env.sh",'"$GPU_PYTHON" -c \'from scripts.house_report import compile_sink; compile_sink()\'',
        "```","",
        "[All observations](houseguard.csv) · [Clock pairs](houseclock.csv)",
        "· [Task and control stratum](household.csv) · [Fine controls](switch16.csv)","",
        *sources(g),""])


if __name__=="__main__":
    with Budget().reserve(20_000_000):
        g=groups(INPUTS)
        tables=results(g)
        for k,rows in zip(TABLES,tables,strict=True):
            write_table(E/(k+".csv"),rows)
        plot(tables)
        (E/"houseguard.md").write_text(report(g,tables))
