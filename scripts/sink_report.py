"""F9. Full sink motions and separate retention controls."""
from collections import Counter

from scripts.appliance_report import trials,subset
from scripts.floor_report import E,plt,style
from scripts.drive_report import score
from robot.storage import Budget


def summary(label,g):
    m=[r["metrics"] for r in g]
    flags=Counter(evt for r in g for evt in r["events"])
    counts=", ".join(f"{name} ×{n}" for name,n in flags.items()) or "—"
    quality=sum(min(min(r["metrics"]["wash"]),r["metrics"]["rinse"])>=.90 and r["outcome"]=="pass" for r in g)
    return (f"| [{label}](runs/{g[0]['batch']}.0000.jsonl) | {score(g)} | {quality}/{len(g)} | "
            f"{min(min(x['wash']) for x in m):.1%} | {min(x['rinse'] for x in m):.1%} | "
            f"{max(max(x['brush_peak_N']) for x in m):.2f} | {max(x['slip_mm'] for x in m):.2f} | {counts} |")


def main():
    style()
    grid=trials("sinkgrid",16)
    short=trials("brushpass",14)
    hold=trials("gravity",12)
    high=trials("deepbrush",16)
    low=trials("drytray",16)
    valve=trials("rinsevalve",4)
    final=trials("valvecheck",8)
    lines=["# F9 · wash, rinse and drain","",
           "Simulated wet discs between two sprung rails. Both sides require",
           "modeled contact. Bristle reach and rinse are geometric estimates.",
           "Each pass includes transfer, release and retreat. The extra 90% column",
           "requires a pass plus at least 90% on both faces and rinse. Brush",
           "and rinse show the worst coverage, force and slip the highest value.",
           "Flags overlap. All screens start with one upright disc.",""]
    header=["| Change | Pass | ≥90% | Brush | Rinse | Rail N | Drift mm | Failure flags |",
            "|---|---:|---:|---:|---:|---:|---:|---|"]
    lines+=["## Pinch and duration","",*header]
    for lip in [.019,.024]:
        for k in [700,450]:
            g=subset(grid,lip=lip,spring=k)
            lines.append(summary(f"+{lip*1000:.0f} mm · {k} N/m",g))
    for lip in [.024,.028,.032]:
        for n in [1,2]:
            g=[r for r in subset(short,lip=lip,cycles=n) if "impratio" not in r["initial"]]
            lines.append(summary(f"+{lip*1000:.0f} mm · {n} down/up",g))
    lines.append(summary("+24 mm · two passes, ratio 40",subset(short,impratio=40)))
    lines+=["","The two-pass +24 mm comparison repeats the low-friction 700 N/m",
            "cells from the first grid. Count the repeated cells only once.",
            "Increasing the grip height reduces the supported rim overlap. The",
            "32 mm command leaves a nominal 20 mm before any slip.","",
            "## Lowering the clean tray","",
            "Distances are the nominal rim height above the brush axis at the",
            "bottom of the pass. All motions in this section limit the commanded",
            "loaded descent to 110 mm/s. The early trials start with rinse on.",
            "The last three rows require contact with a spring-return button.","",*header]
    for label,g in [("Original tray",high),("Lower tray",low)]:
        for gap in [.070,.050,.043,.038]:
            lines.append(summary(f"{label} · {gap*1000:.0f} mm",subset(g,top_gap=gap)))
    lines.append(summary("Button, direct approach",valve))
    for dt in [.001,.0005]:
        lines.append(summary(f"Button, side approach · {dt*1000:g} ms",subset(final,dt=dt)))
    lines+=["","## Rinse control by the second hand","",
            "The direct route achieved flow but struck the basin. Valve motion is",
            "passive. The last column is the residual travel one second or more",
            "after the end of rinse. Sensor fidelity and leakage remain untested.","",
            "| Final ID | g | μ | Grip drift mm | Peak button N | Flow fraction | Residual mm |",
            "|---|---:|---:|---:|---:|---:|---:|"]
    for r in final:
        c,m=r["initial"],r["metrics"]
        lines.append(f"| {r['id']} | {c['mass']*1000:.0f} | {c['mu']} | {m['slip_mm']:.2f} | "
                     f"{m['button_N']:.2f} | {m['flow']:.1%} | {m['late_press_mm']:.4f} |")
    lines+=["","## Static diagnostic, no brushing","",
            "Same pickup and free disc, then 40 s stationary. The friction ratio",
            "control changes the numerical impedance. Actual material friction",
            "is the separate μ column. The last 30 s change is omitted for a",
            "dropped item. The reported normal is the median weaker pad force.","",
            "| [Case](runs/gravity.0000.jsonl) | Step ms | Impedance | g | μ | Pad N | Max drift mm | Last 30 s mm | Result |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    for r in hold:
        c,m=r["initial"],r["metrics"]
        change=f"{m['late_mm']:.2f}" if m["held"] else "—"
        lines.append(f"| {r['case']} | {c['dt']*1000:g} | {c['impratio']} | {1000*c['mass']:.0f} | {c['mu']} | "
                     f"{m['weaker_median_N']:.2f} | {m['slip_mm']:.2f} | {change} | {r['outcome']} |")
    lines+=["","All four overloaded controls lost the plate. At μ = 0.15 the lighter",
            "plate failed both 1 ms holds and passed both 0.5 ms holds. A",
            "modeled slip flag alone cannot determine real wet friction or creep.",
            "Compare a marked wet plastic rim in fixed pads at measured load.","",
            "[Figure](figures/sink.svg) · [Fixture and limitations](../design/sink.md) · [Analysis](../scripts/sink_report.py)",""]
    (E/"sink.md").write_text("\n".join(lines))
    fig,(a,b)=plt.subplots(1,2,figsize=(11.2,4.15),layout="constrained")
    for step,color in [(.001,"#c15b31"),(.0005,"#007a78")]:
        g=subset(hold,dt=step,mu=.15)
        a.plot(range(4),[r["metrics"]["slip_mm"] for r in g],"o-",lw=2,color=color,label=f"{1000*step:g} ms")
    a.set_xticks(range(4),["250 / 8","600 / 8","250 / 40","600 / 40"])
    a.axhline(10,ls="--",color="#84929e")
    a.set(xlabel="Disc mass (g) / solver impedance ratio",ylabel="Peak grip drift (mm)",ylim=(0,14))
    a.set_title("A    Static wet hold · μ = 0.15",loc="left")
    a.legend(frameon=False,ncol=2)
    for g,label,color,marker in [(high,"Original","#c15b31","o"),(low,"Lower by 32 mm","#007a78","s")]:
        gaps=[.038,.043,.05,.07]
        y=[min(min(r["metrics"]["wash"]) for r in subset(g,top_gap=x))*100 for x in gaps]
        b.plot([x*1000 for x in gaps],y,marker=marker,lw=2,color=color,label=label)
        for x,p in zip(gaps,y):
            if not all(r["outcome"]=="pass" for r in subset(g,top_gap=x)):
                b.plot([x*1000],[p],marker="x",ms=12,color=color,mew=2.)
    b.axhline(90,ls="--",color="#84929e")
    b.set(xlabel="Rim clearance above brush axis (mm)",ylabel="Worst brush proxy (%)",ylim=(70,98))
    b.set_title("B    Deeper passes · × marks collision",loc="left")
    b.legend(frameon=False,loc="lower left")
    svg=E/"figures"/"sink.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(15000000):
        main()
