"""F39p. Mechanical selection, sensor pitch and unseen stop offsets."""
import numpy as np
from robot.ledger import canonical
from robot.storage import Budget
from scripts import pin_bins,pin_report
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import high,low

INPUTS="pinbench pinbins"


def exact(before,after,*,trace=False):
    expected=dict(before["initial"],count_trace=True) if trace else before["initial"]
    assert after["initial"]==expected
    for key in ("assets_sha256","events","outcome","cause"):
        assert before[key]==after[key]
    m=after["metrics"].copy()
    if trace:
        m.pop("count_trace")
    assert before["metrics"]==m


def results(g):
    controls={canonical(r["initial"]):r for r in g["pinbench"]}
    rows=[]
    for i,(r,c) in enumerate(zip(g["pinbins"],pin_bins.cases(),strict=True)):
        assert r["initial"]==dict(pin_bins.COMMON,seed=0,mode="M",**c)
        ref=controls.get(canonical(r["initial"]))
        assert bool(ref)==(i<32)
        if ref:
            exact(ref,r)
        row=pin_report.observe(r)
        assert row["khz"]==8 and row["slot"]=="a"
        name,ends=next((name,pair) for name,pair in pin_bins.PAIRS.items() if row["fit"] in pair)
        j=ends.index(row["fit"])
        row.update(group=name,side=("Low","High")[j],original=ref and ref["id"])
        rows.append(row)
    for i,r in enumerate(rows):
        default=rows[i%320]
        chosen=rows[320+i%320]
        scale=rows[i+160 if r["slide_um"]==100 else i-160]
        for v in (default,chosen,scale):
            assert all(r[k]==v[k] for k in ("slot","khz","inverse","side","motor","shift_um","N"))
        assert default["group"]=="Original" and chosen["group"]=="Selected" and r["slide_um"]!=scale["slide_um"]
        r.update(unsorted=default["id"],nominal=chosen["id"],pitch_pair=scale["id"])
    return rows


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.2,8.))
    fig.subplots_adjust(left=.08,right=.979,top=.82,bottom=.135,hspace=.42,wspace=.195)
    fig.text(.035,.93,"Spring selection helps until the pin locations move",weight="bold",fontsize=16.)
    fig.text(.035,.873,"Native stop simulation    /    range of mean force errors at five positions, both motor models and both ends of each assembly range",fontsize=9.8,color="#455d6b")
    for j,(ax,n) in enumerate(zip(axes.flat,pin_report.PULSES)):
        lim=20 if n<10. else 10
        ax.axhspan(-lim,lim,color="#e7f2ef")
        for y in (-lim,lim):
            ax.axhline(y,ls="--",lw=.8,color="#a8492b")
        ax.axhline(0,lw=.65,color="#61727f")
        for i,group in enumerate(pin_bins.PAIRS):
            for h,inv in enumerate(("Early","Center")):
                for m,pitch in enumerate((100,25)):
                    x=i+(h-.5)*.42+(m-.5)*.154
                    z=[r for r in rows if r["N"]==n and r["group"]==group and r["inverse"]==inv and r["slide_um"]==pitch]
                    assert len(z)==20
                    lo,hi=low(z,"pct"),high(z,"pct")
                    ax.plot([x,x],[lo,hi],lw=1.3,color=COLORS[h],alpha=.9)
                    ax.scatter([x,x],[lo,hi],c=COLORS[h],s=24,marker="oD"[m],zorder=4,
                        label=f"{inv}, {pitch} µm" if i==0 else None)
        ax.set(xticks=range(3),xticklabels=("±10% rate","±5% rate","±5% + geometry"),
               xlim=(-.57,2.57),ylim=(-lim*1.455,lim*1.455))
        if j%2==0:
            ax.set_ylabel("Mean error (%)")
        ax.set_title(f'{chr(65+j)}    {n:g} N per jaw',loc="left",fontsize=10.8)
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc="lower center",bbox_to_anchor=(.5,.014),ncol=4,fontsize=10.,frameon=False)
    save(fig,"pinbins")


def report(g):
    rows=results(g)
    assert [sum(r["passed"] for r in rows if r["group"]==k) for k in pin_bins.PAIRS]==[271,320,295]
    assert all(r["events"] in ("","regulation") and r["events"]==r["prior_checks"] for r in rows)
    lines=["# F39p · the limits of sorting springs","",
        "![Signed force ranges](figures/pinbins.svg)","",
        "At nominal pin geometry, selecting coil pairs within ±5% of",
        "the design rates reduced force misses from 49 to zero across",
        "320 paired starts. Adding the earlier [pin and shoulder](seats.md)",
        "errors produced 25 misses. None of the four combinations of",
        "slide scale and command law covered the latter group.","",
        "## What moved","",
        "Both soft coils take up a 45 µm residual seat gap, both hard",
        "coils zero. Use 0.10 sliding friction, the first read slot and",
        "8 kHz integration. Shift the 3 mm stop ±25 and ±50 µm about",
        "center without telling the controller. Keep the 1.07, 2.3, 20",
        "and 31.5 N pulses on M1 and M6. Original uses ±10% rates,",
        "Selected uses ±5%. Geometry adds 50 µm radius changes and",
        "15 and 25 µm primary and secondary take-up changes, earlier",
        "on larger radii. These are two signed combinations, so they do",
        "not bound independent tolerances. Each row has 80 trials.","",
        "| Pair | Scale (µm) | Inverse | Pass | M1 / M6 misses | Worst room (N) | Peak stop / spring (N) | Max stroke (mm) |",
        "|---|---:|---|---:|---:|---:|---:|---:|"]
    for key in pin_bins.PAIRS:
        for pitch in pin_bins.SCALE:
            for law in ("Early","Center"):
                z=[r for r in rows if r["group"]==key and r["slide_um"]==pitch and r["inverse"]==law]
                assert len(z)==80
                errors=[sum(r["motor"]==motor and not r["passed"] for r in z) for motor in ("M1","M6")]
                lines.append(f'| {key} | {pitch} | {law} | {80-sum(errors)} | {errors[0]} / {errors[1]} | '
                    f'{low(z,"target_room_N"):.4f} | {high(z,"peak_N"):.3f} / {high(z,"peak_spring_N"):.3f} | {high(z,"travel_mm"):.3f} |')
    lines+=["","Worst room subtracts absolute mean error from the allowed",
        "force error in N. A negative value is a miss. Every trial",
        "satisfied contact, reopening, stroke, speed, effort and peak",
        f'load checks. The least room below 36 N was {36.-high(rows,"peak_spring_N"):.3f} N.',
        "The 32 original centered cases with 100 µm readings reproduce",
        "all matched [F39o](pinbench.md) metrics and assets exactly.","",
        "Finer readings reduced the number of failures but left ten",
        "in the geometry group. All ten were 20 N requests. The target",
        "tolerances and controller were unchanged. The 100 µm diagnostic",
        "columns in [the data](pinbins.csv) use the original coarse ruler",
        "for both settings. The controller uses the stated slide scale.",
        "All five shifts are integer steps on the finer ruler. They do",
        "not sample fractional scale phase on that encoder.","",
        "Keep the existing actuator and test fitted gap as a passive",
        "correction for first contact. Reverse the pairing on the two",
        "adverse geometries. Include the other read slot and shorter",
        "time step before any selection. Coil sorting cost and yield",
        "are unknown. Rebuild with `python -m scripts.bin_report`.","",
        *sources({"pinbins":g["pinbins"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        write_table(E/"pinbins.csv",results(g))
        style()
        plot(g)
        (E/"pinbins.md").write_text(report(g))
