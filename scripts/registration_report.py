"""F12. Calibration, motion, negative controls, and local pressure-release comparison."""
from collections import Counter

from robot import register,depth,stand
from robot.ledger import digest
from robot.run import exact_case
from robot.storage import Budget
from scripts.floor_report import E,data,np,plt,style
from scripts.drive_report import score,wilson


def by(g,k,v):
    return [r for r in g if r["initial"].get(k)==v]


def vals(g,k):
    return np.array([r["metrics"][k] for r in g if k in r["metrics"]])


def numbers(g,k):
    return " / ".join(f"{x:.2f}" for x in np.percentile(vals(g,k),[50,100]))


def motion(lines,name,label,g):
    n=len(g)
    assert n
    events=Counter(e for r in g for e in r["events"])
    common=", ".join(f"{k} ×{v}" for k,v in events.most_common(3))
    stats=" | ".join(score(t) if (t:=by(g,"mode",mode)) else "—" for mode in "MEA")
    lines.append(f"| [{label}](runs/{name}.0000.jsonl) | {stats} | {sum(r['retries'] for r in g)} | {common} |")


def report():
    rows=data("staticview")
    lines=["# F12 · acquiring, verifying and releasing","",
           "## Static images","",
           "100 fresh placements per tool, one synthetic depth image each. The",
           "principal axis is compared with a rectangular outline on exactly",
           "the same returns. Error pairs show median / maximum among estimates",
           "with sufficient support. Rejections count against the gate. A short",
           "fixed calibration test cannot establish motion reliability.","",
           "| Tool | ≤5 mm and ≤1° | 95% Wilson | Rejected | Base mm | PCA heading ° | Outline heading ° |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    for tag in ("stick","swiffer"):
        g=by(rows,"tool",tag)
        good=sum(r["outcome"]=="pass" for r in g)
        assert len(g)==100
        rejected=len(g)-len(vals(g,"position_mm"))
        lines.append(f"| {tag} | {score(g)} | {wilson(good,len(g))} | {rejected} | "
                     f"{numbers(g,'position_mm')} | {numbers(g,'pca_deg')} | {numbers(g,'angle_deg')} |")
    lines+=["","[Static inputs](configs/staticview.json). Each row contains the image digest.",
            "The six rejected vacuum frames failed the agreement check between",
            "the shaft and the center of the visible head. For subsequent runs",
            "use opposite outline quantiles to estimate the center.","",
            "On the [floor profile check](configs/floorview.json), four surfaces",
            "share the same 50 mop starts. The surveyed edge is visible next to",
            "the head. All heights are measured relative to nearby bare floor.","",
            "| True profile | Expected | Correct | Median observed rise mm |",
            "|---|---|---:|---:|"]
    for profile in ("level","bevel","square","unknown"):
        g=by(data("floorview"),"truth_profile",profile)
        assert len(g)==50
        z=vals(g,"step_mm")
        dz=f"{np.median(z):.2f}" if len(z) else "Rejected"
        lines.append(f"| {profile} | {'go' if g[0]['initial']['expect_go'] else 'stop'} | {score(g)} | {dz} |")
    lines+=["","The unknown profile is an 8 mm vertical step. None of these tests",
            "is a moving mop success. Color, object identity, depth on glossy or",
            "transparent materials and a cluttered view are outside this test.","",
            "## Complete motion pilots","",
            "Development only. One retry is a new image without a second pickup.",
            "Safety stops and failed verification remain in the denominator.",
            "Flags can overlap. A dash indicates that the mode was absent.","",
            "| Group | M | E | A | Retries | Frequent flags |",
            "|---|---:|---:|---:|---:|---|"]
    motion(lines,"stationdev","Initial trajectories",data("stationdev"))
    for n in ("centerhead","presspark"):
        g=data(n)
        for a in sorted(set(r["initial"]["counter_yaw"] for r in g)):
            motion(lines,n,f"{n} at {a} rad",by(g,"counter_yaw",a))
    motion(lines,"stationfault","Blind / distant / dropout / switch",data("stationfault"))
    motion(lines,"feelswitch","Compression diagnostic",data("feelswitch"))
    original=data("routepilot")
    fixed=data("localjaw")
    assert len(original)==len(fixed)==54
    for a,b in zip(original,fixed):
        assert a["assets_sha256"]==b["assets_sha256"] and a["seed"]==b["seed"]
        if a["mode"]=="M":
            assert a["metrics"]==b["metrics"]
    for n,label in [("routepilot","Delayed aperture feedback"),("localjaw","Local aperture feedback"),
                    ("nohandle","Displaced, delayed"),("tripjaw","Displaced, local")]:
        motion(lines,n,label,data(n))
    for tag in ("stick","swiffer"):
        motion(lines,"scan","Protocol deviation, "+tag,by(data("scan"),"tool",tag))
    lines+=["","The scan batch was launched with the full standing module by mistake.",
            "The mop received the stick stroke and square edge. These extra trials",
            "are exploratory. They are separate from both the calibration and the",
            "moving holdouts. [Second scan shard](runs/scan.0001.jsonl).","",
            "## Measuring compliance before departure","",
            "The pressure ramp closes the lower hand first. Compare aperture",
            "between light and full squeeze. The command gate admits 0.9–4.0 mm.",
            "Diagnostic trials leave the gate inactive. A 2 mm switch press during",
            "preload or after the release window also fails a separate score.","",
            "| Light squeeze per finger | Switch location | Travel range mm | Admitted | Complete pass |",
            "|---|---|---:|---:|---:|"]
    for f in [1.1,1.6,2.2]:
        for offset in (0.,.095):
            g=by(by(data("feelswitch"),"probe_force",f),"button_offset",offset)
            x=vals(g,"compress_mm")
            lines.append(f"| {f:.1f} N | {1000*offset:.0f} mm | {min(x):.2f}–{max(x):.2f} | "
                         f"{sum((x>=.9)&(x<=4.0))}/{len(x)} | {score(g)} |")
    lines+=["","All six later displaced controls with each controller stopped before",
            "departure. Their contact signal can establish compliance at the",
            "modeled location. Another soft object could fool this test. Confirm",
            "motor operation independently on the real tool.","",
            "## Late activation","",
            "In the delayed pilot, all five failures were excess trigger travel",
            "after release. Compare the same seeds with the same physical plant.",
            "There is no departure abort here. The initial light test succeeded.","",
            "| Mode and seed | Delay ms | Original late peak mm | Local late peak mm | Outcome |",
            "|---|---:|---:|---:|---|"]
    for a,b in zip(original,fixed):
        if a["events"]:
            assert a["events"]==["switch_order"]
            lines.append(f"| {a['mode']} {a['seed']} | {a['metrics']['delay_ms']:g} | "
                         f"{a['metrics']['late_mm']:.4f} | {b['metrics']['late_mm']:.4f} | {b['outcome']} |")
    lines+=["","The 200 Hz scoring trace captures some presses that 20 fps video",
            "misses. All 18 M rows had identical outcomes and metrics. This",
            "isolates the proposed timing change in the simulation. An MCU loop",
            "still needs to reproduce the local aperture response.","",
            "[Figure](figures/registration.svg) · [Analysis](../scripts/registration_report.py) · "
            "[Method and limits](../design/observations.md) · [Protocol](../paper/experiments.md)",""]
    (E/"registration.md").write_text("\n".join(lines))


def figure():
    style()
    fig,axes=plt.subplots(2,2,figsize=(11.,7.2),layout="constrained")
    a,b,c,d=axes.ravel()
    g=data("staticview")
    r=g[0]
    _,m,v,_,_=stand.build(exact_case(r))
    z=depth.Synthetic(register.FLOOR,r["seed"]).read(m,v)
    assert digest(z.tobytes())==r["metrics"]["frame_sha256"]
    a.imshow(np.ma.masked_equal(z,0),cmap="viridis_r",vmin=800,vmax=2550,interpolation="nearest")
    a.set(xticks=[],yticks=[],xlabel="512 × 384   /   dark is farther   /   missing in white")
    a.set_title("A   Observed depth · stick, seed 4900",loc="left")
    for k,col in [("stick","#ba4d28"),("swiffer","#007471")]:
        rows=by(g,"tool",k)
        b.scatter(vals(rows,"pca_deg"),vals(rows,"angle_deg"),s=11,c=col,label=f"{k}  ({len(vals(rows,'pca_deg'))} fits)",alpha=.7)
    b.axhline(1,color="#63727b",ls=":",lw=1.)
    b.set(xlabel="Principal axis absolute error (degrees)",ylabel="Outline error (degrees)",ylim=(-.03,1.1))
    b.legend(frameon=False,loc="upper left")
    b.set_title("B   Heading on the same images",loc="left")
    c.axhspan(.9,4.,color="#e1eee8")
    for off,lab,col in [(0.,"Centered","#007471"),(.095,"95 mm offset","#ba4d28")]:
        rows=by(data("feelswitch"),"button_offset",off)
        c.scatter([r["initial"]["probe_force"]+(.018 if off else -.018) for r in rows],
                  vals(rows,"compress_mm"),color=col,s=28,label=lab)
    c.set(xlabel="Probe force per jaw (N)",ylabel="Aperture difference (mm)",xticks=[1.1,1.6,2.2],xlim=(.96,2.36))
    c.set_title("C   Detecting the button · band = admit",loc="left")
    c.legend(frameon=False,loc="upper right")
    for name,col,label in [("routepilot","#ba4d28","Delayed"),("localjaw","#007471","Local")]:
        rows=by(data(name),"tool","stick")
        d.scatter(np.arange(len(rows)),vals(rows,"late_mm"),s=35,label=label,color=col,alpha=.88,edgecolors="white",lw=.4)
    d.axhline(2,color="#63727b",ls=":",lw=1.)
    d.set(xlabel="Six paired starts per mode",ylabel="Late peak (mm)",xticks=[2.5,8.5,14.5],xticklabels=["M","E","A"],ylim=(-.18,3.25))
    d.set_title("D   Trigger presses after release",loc="left")
    d.legend(frameon=False,loc="upper left")
    svg=E/"figures/registration.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(18_000_000):
        report()
        figure()
