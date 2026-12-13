"""F39v. Signed spring pairs at both extremes of the measured centered reactions."""
import numpy as np

from robot.storage import Budget
from robot.ledger import canonical
from scripts import pin_pair,stop_phase_report as phase,bin_report
from scripts.cloth_report import E,style,save,groups,write_table,sources,plt,COLORS
from scripts.drive_sample import high,low

INPUTS="pinwindow pinphase pinpair"
LABELS=("Both signs free","−5% / +5%","+5% / −5%")


def results(g):
    old={canonical(r["initial"]):r for r in g["pinphase"]}
    ref=list(pin_pair.cases(g["pinwindow"]))
    rows=[]
    for i,code in enumerate(("01","10")):
        z=g["pinpair"][i::2]
        for row,r in zip(phase.paired(z,ref[i::2]),z,strict=True):
            assert row["fit"][2:4]==code
            repeat=old.get(canonical(r["initial"]))
            if repeat:
                bin_report.exact(repeat,r)
            row.update(group=i+1,prior=repeat and repeat["id"])
            rows.append(row)
    assert sum(bool(r["prior"]) for r in rows)==108
    return sorted(rows,key=lambda r:r["case"])


def pools(g):
    rows=results(g)
    return phase.results(g),rows[::2],rows[1::2]


def plot(g):
    rows=pools(g)
    fig,axes=plt.subplots(2,2,figsize=(11.6,7.2))
    fig.subplots_adjust(left=.082,right=.98,top=.817,bottom=.15,hspace=.44,wspace=.22)
    fig.text(.032,.925,"Opposing rate errors restore the force margin",fontsize=15.6,weight="bold")
    fig.text(.032,.863,"Simulated jaw    /    low and high centered fits selected again in each group    /    108 motions per load and group",fontsize=9.7,color="#455d6b")
    for i,(ax,t) in enumerate(zip(axes.flat,phase.PULSES)):
        ax.axhspan(-1.,1.,color="#eaf4ef")
        ax.axhline(0.,lw=.65,color="#8698a4")
        for v in (-1.,1.):
            ax.axhline(v,ls="--",lw=.9,color="#ad5241")
        for k,z in enumerate(rows):
            a=[r for r in z if r["N"]==t]
            assert len(a)==108
            for h,m in enumerate(("M1","M6")):
                b=[r for r in a if r["motor"]==m]
                x=k+.44*(h-.5)+np.tile(np.repeat(np.linspace(-.16,.16,9),2),3)
                y=np.array([r["pct"]/r["limit_pct"] for r in b])
                ax.scatter(x,y,s=10,color=COLORS[h],marker="oD"[h],alpha=.62,label=m if not k else None)
                bad=abs(y)>1
                ax.scatter(x[bad],y[bad],facecolors="none",edgecolors="#b83427",s=112,zorder=4)
        ax.set(xticks=range(3),xticklabels=LABELS,xlim=(-.54,2.54),ylim=(-1.26,1.26))
        ax.set_title(f"{chr(65+i)}    {t:g} N",loc="left",fontsize=11)
        if not i%2:
            ax.set_ylabel("Mean error / tolerance")
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc="upper right",bbox_to_anchor=(.984,.995),
               ncol=2,frameon=False,fontsize=9.8)
    fig.text(.077,.042,"Signs give primary / secondary spring rate error. Within each motor, shift increases from −50 to +50 µm. All three timing settings are overlaid.",fontsize=8.95,color="#465e6c")
    save(fig,"pinpair")


def report(g):
    cases=pools(g)
    assert all(r["passed"] for z in cases[1:] for r in z)
    assert all(sum(r["repeat"] for r in z)==16 for z in cases)
    lines=["# F39v · pair the two spring rates","",
        "![Paired and unrestricted extremes](figures/pinpair.svg)","",
        "All 864 motions using opposite rate signs meet the gates.",
        "The stiffer primary with the softer secondary gives",
        "0.734 N minimum room at 20 N on this subset. Both pairs",
        "still require intermediate rates, additional geometries",
        "and a measured assembly. Retain both for testing.","",
        "## What the counts mean","",
        "Select two centered fits per request and motor, as in",
        "[the shifted stop test](pinphase.md). The first row uses",
        "all 256 signed fits. Each later row uses its corresponding",
        "64 fits among the original 256. The controller does not",
        "know the fitted signs. Keep the original mechanical and",
        "regulation checks, shifted stop, inverse, 0.10 friction",
        "and 100 µm scale. Each group has 16 selected conditions,",
        "nine offsets and three timings. Only the selected subset",
        "moves off center. Differences can reflect a change in",
        "the selected geometry as well as the spring rates.","",
        "| Primary / secondary | Pass /432 | Minimum room at 1.07 / 2.3 / 20 / 31.5 N (N) | Max spring (N) | Stroke (mm) | Clock / slot change (N) |",
        "|---|---:|---|---:|---:|---|"]
    for label,z in zip(LABELS,cases):
        room=" / ".join(f'{min(r["target_room_N"] for r in z if r["N"]==t):.4f}' for t in phase.PULSES)
        delta=" / ".join(f'{max(abs(r[k+"_delta_N"]) for r in z):.4f}' for k in ("clock","slot"))
        lines.append(f'| {label} | {sum(r["passed"] for r in z)} | {room} | {high(z,"peak_spring_N"):.3f} | '
                     f'{high(z,"travel_mm"):.3f} | {delta} |')
    lines+=["","The clock contrast is A at 8 versus 48 kHz. The slot",
        "contrast is A versus B at 48 kHz. All 32 centered repeats",
        "reproduce the prior records after dropping only the extra",
        "observer. Another overlap is with the unrestricted subset.",
        "108 of the 864 inputs also occur there. Asset, readings",
        "and events are identical across those repeats.","",
        "## Return to the missed point","",
        "Keep the physical pin and gap signs from failure #393",
        "and compare request 20 N, M1, slot B at 48 kHz, +25 µm.",
        "Only use records with identical remaining fit digits.","",
        "| Primary / secondary | Record | Fit | Mean (N) | Margin (N) |",
        "|---|---|---|---:|---:|"]
    origin=cases[0][393]
    for label,z in zip(LABELS,cases):
        matched=[r for r in z if all(r[k]==origin[k] for k in ("N","motor","stage","shift_um"))
                 and r["fit"][4:]==origin["fit"][4:]]
        if matched:
            r,=matched
            lines.append(f'| {label} | `{r["id"]}` | `{r["fit"]}` | {r["seat_N"]:.5f} | {r["target_room_N"]:+.5f} |')
        else:
            lines.append(f'| {label} | No matched record | — | — | — |')
    lines+=["","A ±5% endpoint model does not establish a sorting",
        "yield, a permissible manufacturing interval or a minimum",
        "clearance after wear. The passive rule is a hypothesis",
        "for assembled force testing. The dry friction model and",
        "the physical jaw mass remain separate uncertainties.","",
        "[Motions](pinpair.csv) · [Protocol](../paper/experiments.md) ·",
        "[Generator](../scripts/pin_pair.py). Rebuild with",
        "`python -m scripts.pair_report`.","",*sources({"pinpair":g["pinpair"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        write_table(E/"pinpair.csv",results(g))
        style()
        plot(g)
        (E/"pinpair.md").write_text(report(g))
