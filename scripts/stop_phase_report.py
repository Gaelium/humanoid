"""F39u. Paired shift and observer sweep at signed fit extrema."""
import numpy as np
from robot.storage import Budget
from scripts import bin_report,pin_phase,pin_report,match_report
from scripts.cloth_report import groups,E,style,save,write_table,sources,plt,COLORS

INPUTS="pinwindow pinphase"
PULSES=pin_report.PULSES
LABELS=match_report.STAGES


def results(g):
    return paired(g["pinphase"],pin_phase.cases(g["pinwindow"]))


def paired(runs,ref):
    rows=[]
    for i,(r,(origin,c)) in enumerate(zip(runs,ref,strict=True)):
        assert r["initial"]==match_report.initial(c)
        a=pin_report.observe(r)
        phase=i//144
        assert (a["khz"],a["slot"])==pin_phase.pin_match.PHASES[phase]
        repeat=phase==0 and a["shift_um"]==0.
        if repeat:
            bin_report.exact(origin,r,trace=True)
        codes=r["metrics"]["count_trace"]
        assert len(codes["codes"])==40 and codes["um"]==100
        assert a["codes_100um"]==" ".join(map(str,sorted(set(codes["codes"]))))
        rows.append(dict(id=a["id"],case=r["case"],source=origin["id"],repeat=repeat,stage=phase,
                         bound=("low","high")[i%2],codes=" ".join(map(str,codes["codes"])),
                         last=codes["codes"][-1])|{k:a[k] for k in ("fit","motor","N","shift_um","slot",
                         "khz","passed","events","prior_checks","target_room_N","pct","limit_pct","seat_N",
                         "seat_sd_N","peak_N","peak_spring_N","travel_mm","first_ms","last_ms",
                         "passive_error_nN","codes_100um","changes_100um")})
    assert len(rows)==432 and sum(r["repeat"] for r in rows)==16
    for i in range(144):
        z=rows[i::144]
        assert len({(r["source"],r["shift_um"]) for r in z})==1
        for r in z:
            r.update(a8=z[0]["id"],a48=z[1]["id"],b48=z[2]["id"])
            for tag,(a,b) in zip(("clock","slot"),zip(z,z[1:])):
                r.update({tag+"_code":a["codes"]!=b["codes"],tag+"_last":a["last"]!=b["last"],
                          tag+"_flip":a["passed"]!=b["passed"],tag+"_delta_N":b["seat_N"]-a["seat_N"]})
    return rows


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.7,7.6))
    fig.subplots_adjust(left=.076,right=.98,top=.81,bottom=.185,wspace=.18,hspace=.34)
    fig.text(.036,.924,"A shifted stop exposes a force limit",weight="bold",fontsize=16)
    fig.text(.036,.864,"Simulated jaw    /    two measured extremes per motor and request    /    same drive, 100 µm slide scale    /    red circles mark misses",fontsize=9.7,color="#455d6b")
    for j,(ax,t) in enumerate(zip(axes.flat,PULSES)):
        ax.axhspan(-1.,1.,color="#edf5f3")
        for v in (-1.,1.):
            ax.axhline(v,color="#af4839",linewidth=.8,ls="--")
        ax.axhline(0.,color="#778793",lw=.7)
        for k,label in enumerate(LABELS):
            for m in ("M1","M6"):
                for bound in ("low","high"):
                    z=[r for r in rows if (r["N"],r["stage"],r["motor"],r["bound"])==(t,k,m,bound)]
                    x=[r["shift_um"] for r in z]
                    assert tuple(x)==pin_phase.SHIFTS
                    y=[r["pct"]/r["limit_pct"] for r in z]
                    ax.plot(x,y,ls="-" if m=="M1" else ":",lw=1.2 if m=="M1" else 1.6,
                            marker="oD^"[k],ms=3.4,color=COLORS[k],alpha=.84,
                            label=label if m=="M1" and bound=="low" else None)
                    for p,q,r in zip(x,y,z):
                        if not r["passed"]:
                            ax.scatter(p,q,marker="o",s=130,facecolors="none",edgecolors="#c1382a",zorder=5,lw=1.8)
        ax.set(xlim=(-54,54),xticks=[-50,-25,0,25,50],ylim=(-1.25,1.25))
        ax.set_title(f'{chr(65+j)}    {t:g} N',loc="left",fontsize=11)
        if not j%2:
            ax.set_ylabel("Mean error / tolerance")
        if j>1:
            ax.set_xlabel("Stop shift (µm)")
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc="lower left",bbox_to_anchor=(.062,.015),
               ncol=3,frameon=False,fontsize=9.4)
    fig.text(.596,.041,"M1 solid     /     M6 dotted     /     lines connect tested points only",fontsize=9.2,color="#455d6b")
    save(fig,"pinphase")


def report(g):
    rows=results(g)
    assert [r["case"] for r in rows if not r["passed"]]==[393]
    assert rows[393]["events"]=="regulation"
    assert rows[393]["fit"]=="w_11110000"
    assert all(r["last"]==23 and r["changes_100um"]==0 for r in rows[105::144])
    lines=["# F39u · force at an encoder boundary","",
        "![Every assembly at each shift](figures/pinphase.svg)","",
        "The two +5% coils with large radii, earlier shoulders and",
        "35 µm gaps fail one 20 N request. With the stop moved",
        "25 µm and slot B reading 250 µs later, mean force exceeds",
        "the 22 N boundary by 0.106 N. Stop and spring peaks stay",
        "inside the mechanical limit. Keep the failure even though",
        "the same assembly passed the centered screen.","",
        "## A controlled change","",
        "For each motor and load choose the lowest and highest mean",
        "force from the [256 centered fits](pinwindow.md). Move the",
        "stop one 100 µm pitch in eight intervals. Keep the 16",
        "extreme recipes assigned to their selecting requests.",
        "The 16 same-clock repeats preserve every earlier asset,",
        "metric and decision after dropping the extra trace.","",
        "| Load (N) | Pass /108 | Worst room (N) | Peak stop / spring (N) | Changed trace at new clock / slot | Changed decision at new clock / slot |",
        "|---:|---:|---:|---:|---:|---:|"]
    for t in PULSES:
        z=[r for r in rows if r["N"]==t]
        assert len(z)==108
        def pair(k):
            return " / ".join(str(sum(r[f"{a}_{k}"] for r in z[:36])) for a in ("clock","slot"))
        lines.append(f'| {t:g} | {sum(r["passed"] for r in z)} | {min(r["target_room_N"] for r in z):.4f} | '
            f'{max(r["peak_N"] for r in z):.3f} / {max(r["peak_spring_N"] for r in z):.3f} | {pair("code")} | {pair("flip")} |')
    lines+=["","For each of 144 physical conditions compare slot A at",
        "8 and 48 kHz, then slots A and B at 48 kHz. Each trace",
        "uses 40 simulated slide positions 5 ms apart over the",
        "last 200 ms under load, rounded to the 100 µm scale.",
        "This observes the slide independently of the delayed",
        "read slot. It cannot reproduce the entire bus trace. The",
        "maximum absolute force changes are "
        f'{max(abs(r["clock_delta_N"]) for r in rows):.3f} N across clocks',
        f'and {max(abs(r["slot_delta_N"]) for r in rows):.3f} N across slots. '
        f'{sum(bool(r["changes_100um"]) for r in rows)} of 432 traces change',
        "within that interval. These traces cannot recover all",
        "earlier changes in contact, sensing or controller state.","",
        "## Same final code at the failed position","",
        "| Trial | Timing | Code | First touch (ms) | Mean (N) | Room (N) | Decision |",
        "|---:|---|---:|---:|---:|---:|---|"]
    for r in rows[105::144]:
        lines.append(f'| {r["case"]} | {LABELS[r["stage"]]} | {r["last"]} | {r["first_ms"]:.3f} | '
                     f'{r["seat_N"]:.6f} | {r["target_room_N"]:.6f} | {"pass" if r["passed"] else r["events"]} |')
    lines+=["","Only one selected request and geometry misses. That is",
        "enough to reject a universal claim about the earlier fit.",
        "These development counts cannot estimate a field failure",
        "rate. Check opposite rate pairings without modifying the",
        "scale, force targets or gaps. Still require a real stop,",
        "a physical slide and independent force measurement.","",
        "[All 432 motions](pinphase.csv) · [Protocol](../paper/experiments.md) ·",
        "[Generator](../scripts/pin_phase.py). Rebuild with",
        "`python -m scripts.stop_phase_report`.","",*sources({"pinphase":g["pinphase"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        write_table(E/"pinphase.csv",results(g))
        style()
        plot(g)
        (E/"pinphase.md").write_text(report(g))
