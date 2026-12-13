"""F39q. Use fitted play to offset the signed shoulder and rate errors."""
import numpy as np
from robot.ledger import canonical
from robot.storage import Budget
from scripts import bin_report,pin_match,pin_bins,pin_report
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import low,high

INPUTS="pinbench pinbins pinmatch"
NAMES=tuple(pin_match.PAIRS)
STAGES=("A · 8 kHz","A · 48 kHz","B · 48 kHz")


def initial(c):
    return dict(pin_bins.COMMON,seed=0,mode="M",**c)


def key(r):
    return tuple(r[k] for k in ("motor","inverse","slide_um","N","shift_um","side"))


def sample(r):
    d=pin_report.observe(r)
    group,ends=next((name,pair) for name,pair in pin_match.PAIRS.items() if d["fit"] in pair)
    stage=pin_match.PHASES.index((d["khz"],d["slot"]))
    measured=r["metrics"].get("count_trace")
    changes=None
    values=None
    if measured is not None:
        assert measured["um"]==d["slide_um"] and len(measured["codes"])==40
        a=np.array(measured["codes"])
        changes=int(np.count_nonzero(np.diff(a)))
        values=" ".join(map(str,np.unique(a)))
        if d["slide_um"]==100:
            assert (changes,values)==(d["changes_100um"],d["codes_100um"])
    return dict(d,group=group,side=("Low","High")[ends.index(d["fit"])],stage=stage,
        registers=values,changes=changes,reused=r["batch"]=="pinbins")


def results(g):
    before={canonical(r["initial"]):r for name in ("pinbench","pinbins") for r in g[name]}
    replays=[]
    assert [r["initial"] for r in g["pinmatch"]]==[initial(c) for c in pin_match.cases()]
    for r,c in zip(g["pinmatch"][:66],pin_match.old(),strict=True):
        original=before[canonical(initial(c))]
        bin_report.exact(original,r,trace=True)
        m=r["metrics"]["count_trace"]
        a=np.asarray(m["codes"])
        assert len(a)==40
        replays.append(dict(id=r["id"],source=original["id"],um=m["um"],counts=" ".join(map(str,a)),
                     changes=int(np.count_nonzero(np.diff(a))),passed=not r["events"]))
    assert [a["changes"] for a in replays[:2]]==[0,0]
    assert [a["counts"].split()[0] for a in replays[:2]]==["19","18"]
    inputs=[before[canonical(initial(c))] for c in pin_match.subset()]+g["pinmatch"][66:]
    rows=[sample(r) for r in inputs]
    by={(r["group"],r["stage"],key(r)):r for r in rows}
    assert len(rows)==len(by)==1728
    for r in rows:
        a,b,c=(by[r["group"],i,key(r)] for i in range(3))
        other=by[NAMES[1],r["stage"],key(r)]
        r.update(a8=a["id"],a48=b["id"],b48=c["id"],adverse=other["id"],adverse_N=other["seat_N"],
            force_change_N=r["seat_N"]-other["seat_N"],clock_delta_N=b["seat_N"]-a["seat_N"],
            slot_delta_N=c["seat_N"]-b["seat_N"],clock_contact_ms=b["first_ms"]-a["first_ms"],
            clock_last_ms=b["last_ms"]-a["last_ms"],slot_contact_ms=c["first_ms"]-b["first_ms"],
            slot_last_ms=c["last_ms"]-b["last_ms"],clock_flip=a["passed"]!=b["passed"],slot_flip=b["passed"]!=c["passed"])
    return rows,replays


def plot(g):
    rows,_=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.,5.45))
    fig.subplots_adjust(left=.081,right=.974,top=.782,bottom=.25,wspace=.234)
    fig.text(.035,.92,"Pairing the gap with take-up helps at the two extremes",weight="bold",fontsize=15.8)
    fig.text(.035,.85,"Simulated moving jaw    /    fixed ±5% rates    /    low and high combinations    /    all requests, motor laws, scales and inverses",color="#455d6b",fontsize=9.7)
    for j,(ax,side) in enumerate(((a,"Low"),(b,"High"))):
        for h,stage in enumerate(STAGES):
            for i,name in enumerate(NAMES):
                x=i+(h-1)*.184
                z=[r for r in rows if r["group"]==name and r["stage"]==h and r["side"]==side]
                y=np.array([r["pct"]/r["limit_pct"] for r in z])
                assert len(y)==96
                ax.plot([x,x],[min(y),max(y)],color=COLORS[h],lw=1.25)
                ax.scatter([x,x],[min(y),max(y)],s=24,color=COLORS[h],marker="oD^"[h],label=stage if i==0 else None,zorder=3)
                ax.plot([x-.049,x+.049],[np.median(y)]*2,color=COLORS[h],lw=2.8)
        ax.set(xlim=(-.48,2.48),xticks=range(3),xticklabels=["Nominal pins","Adverse gap","Reversed gap"],ylim=(-1.37,1.43))
        ax.set_title(("A    Later contact, softer pair","B    Earlier contact, stiffer pair")[j],loc="left",fontsize=10.9)
        ax.axhspan(-1.,1.,color="#e7f2ef")
        ax.axhline(0.,lw=.6,color="#516672")
        for limit in (-1,1):
            ax.axhline(limit,ls="--",lw=.85,color="#b14d36")
    a.set_ylabel("Mean force error / tolerance")
    fig.legend(*a.get_legend_handles_labels(),loc="lower center",bbox_to_anchor=(.5,.079),ncol=3,frameon=False,fontsize=9.8)
    fig.text(.08,.038,"Each range covers 96 starts. Bars mark the median. Dashed lines are the permitted errors. The model assumes exact end gaps of 0 or 45 µm.",fontsize=9.,color="#455d6b")
    save(fig,"pinmatch")

def report(g):
    rows,replays=results(g)
    assert len(replays)==66 and sum(not r["passed"] for r in replays)==5
    assert [sum(r["group"]==n and not r["passed"] for r in rows) for n in NAMES]==[0,45,0]
    assert all(r["events"]==r["prior_checks"] and r["events"] in ("","regulation") for r in rows)
    assert sum(r["reused"] for r in rows)==384
    nominal,adverse,matched=([r for r in rows if r["group"]==name] for name in NAMES)
    assert sum(r["side"]=="High" and r["motor"]=="M1" for r in adverse if not r["passed"])==43
    assert sum(r["side"]=="Low" and r["motor"]=="M6" for r in adverse if not r["passed"])==2
    assert sum(r["N"]==20. and not r["passed"] for r in adverse)==38
    lines=["# F39q · compensate the signed assembly error","",
        "![Paired sign combinations](figures/pinmatch.svg)","",
        "Reversing the fitted clearance pairing removes 45 mean force",
        "failures on the two tested combinations. All 576 matched",
        "motions pass, as do the 576 nominal-pin controls. The smallest",
        f'margin on the four force requests after matching is {low(matched,"target_room_N"):.3f} N.',
        "Exact end gaps, correlated rate signs and unverified friction",
        "make this an assembly hypothesis. No parts have been sorted.","",
        "## What changed","",
        "Both coils are either 5% soft or 5% stiff. Low means soft, with",
        "smaller pin radii and later take-up on the geometric variants.",
        "High means stiff with larger radii and earlier take-up. The",
        "signed changes in radius and in first and second engagement",
        "are 50, 15 and 25 µm. Adverse clearance adds 45 µm to both",
        "low seats and zero to the high seats. Matched exchanges",
        "those two clearances. Nominal pins have the original geometry",
        "and the adverse clearance assignment. No new feedback.","",
        "Each group includes M1 and M6, the same four requests and",
        "two inverses as [F39o](pinbench.md), 100 and 25 µm slide",
        "scales, 0 and ±50 µm stop shifts, and the three timing cases.",
        "The mean force band is ±20% for 1.07 and 2.30 N, ±10% for",
        "20 and 31.5 N. All inputs are known-state commands.","",
        "| Pair | Scale (µm) | Inverse | Pass /144 | Room at 1.07 / 2.30 / 20 / 31.5 N (N) | Peak stop / spring (N) | Travel (mm) |",
        "|---|---:|---|---:|---:|---:|---:|"]
    for name in NAMES:
        for pitch in pin_bins.SCALE:
            for law in ("Early","Center"):
                z=[r for r in rows if r["group"]==name and r["slide_um"]==pitch and r["inverse"]==law]
                assert len(z)==144
                text=" / ".join(f'{min(r["target_room_N"] for r in z if r["N"]==n):.3f}' for n in pin_report.PULSES)
                lines.append(f'| {name} | {pitch} | {law} | {sum(r["passed"] for r in z)} | {text} | '
                    f'{high(z,"peak_N"):.3f} / {high(z,"peak_spring_N"):.3f} | {high(z,"travel_mm"):.3f} |')
    lines+=["","The adverse fit has 43 misses on the high side with M1",
        "and two on the low side with M6. Of these, 38 occur at",
        "20 N and seven at 31.5 N. Every motion",
        "made contact, opened clear and met all peak checks. Those",
        "checks cannot establish safe limits in real hardware.","",
        "## Timing sensitivity","",
        "Compare 8 and 48 kHz with slot A. Then compare A and B at",
        "48 kHz. Each row gives maxima of absolute differences in",
        "192 matched pairs and counts every decision change.","",
        "| Pair | Change | First / last contact (ms) | Mean reaction (N) | Decision flips |",
        "|---|---|---:|---:|---:|"]
    for name in NAMES:
        z=[r for r in rows if r["group"]==name and r["stage"]==0]
        for k,label in (("clock","Clock"),("slot","Slot")):
            def peak(suffix):
                return max(abs(r[k+"_"+suffix]) for r in z)
            lines.append(f'| {name} | {label} | {peak("contact_ms"):.3f} / {peak("last_ms"):.3f} | '
                         f'{peak("delta_N"):.3f} | {sum(r[k+"_flip"] for r in z)} |')
    lines+=["","Reuse 384 [earlier A runs](pinbins.md) exactly once. Add",
        "1,344 new starts and separately audit 66 repeated controls.",
        "The controls reproduce every original metric and flag with",
        "the new encoder trace removed. The two earlier borderline",
        "B cases each retain a single code in all 40 samples, 19 at",
        "8 kHz and 18 at 48 kHz. The full 1,410-run batch thus has",
        "a different denominator from this 1,728-case matched study.","",
        "Next vary the two coils and pin dimensions independently.",
        "Include nonzero errors around practical seat targets. Even",
        "an exact match in this native model must also survive the",
        "friction uncertainty revealed by transferring the pin law.",
        "Do not rely on an exact zero clearance for construction.","",
        "[Paired rows](pinmatch.csv) · [66 observer checks](pin_controls.csv) ·",
        "[Protocol](../paper/experiments.md). Build with `python -m scripts.match_report`.","",
        *sources({"pinmatch":g["pinmatch"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(18_000_000):
        g=groups(INPUTS)
        rows,replays=results(g)
        write_table(E/"pinmatch.csv",rows)
        write_table(E/"pin_controls.csv",replays)
        style()
        plot(g)
        (E/"pinmatch.md").write_text(report(g))
