"""F7c–f. Combine gate evidence with separate plant-level fault tests."""
from scripts.floor_report import E,data,plt,style
from scripts.drive_report import score,wilson
from scripts.link_report import collect
from robot.storage import Budget


def maximum(g,key):
    return max(r["metrics"][key] for r in g)


def subset(name,**kwargs):
    return [r for r in data(name) if all(r["initial"].get(k)==v for k,v in kwargs.items())]


def line(label,g,reactions):
    assert g
    vals = [maximum(g,k) for k in ("travel_mm","drop_mm","heading_deg","excursion_deg","wheel_slip_mm")]
    vals += [min(reactions[r["id"]]["metrics"]["tip_mm"] for r in g)]
    return f"| [{label}](runs/{g[0]['batch']}.0000.jsonl) | {score(g)} | "+" | ".join(f"{x:.1f}" for x in vals)+" |"


def main():
    style()
    named = [("Wheel torque cut","coast",32),("Lift loss","fall",24),("Joint holding","clamp",16),
             ("Applied proof loads","retention",24),("Wheel settings","wheelhold",24),
             ("First shutdown","braked",16),("Ordered shutdown","sequence",24)]
    corrected=data("reaction")
    reactions={r["initial"]["source_id"]:r for r in corrected}
    assert len(corrected)==len(reactions)==160
    changed=[]
    for _,name,n in named:
        for r in data(name):
            q=reactions[r["id"]]
            assert dict(r["initial"],source_id=r["id"])==q["initial"]
            for key in ("assets_sha256","outcome"):
                assert r[key]==q[key]
            assert all(q["metrics"][k]==v for k,v in r["metrics"].items() if k!="tip_mm")
            if r["metrics"]["tip_mm"]!=q["metrics"]["tip_mm"]:
                changed.append((r,q))
    lines = ["# F7c–f · motion after a fault", "",
             "All simulations start on level ground with two active chains. Values are",
             "worst per group over the two seconds after a fault. Swing covers all",
             "rotary axes. Slip integrates each sample’s larger longitudinal mismatch",
             "from the start. The last column shows minimum support reserve after",
             "settling. These are design screens. The models omit a falling wet payload,",
             "real impacts, tolerances in brake response and electronic transients.", ""]
    header = ["| Group | Pass | Travel mm | Drop mm | Yaw ° | Swing ° | Slip mm | Tip mm |",
              "|---|---:|---:|---:|---:|---:|---:|---:|"]
    lines.extend(header)
    for label,name,n in named:
        g=data(name)
        assert len(g)==n
        lines.append(line(label,g,reactions))
    lines += ["","## Loaded cruise with 30 ms brake engagement","",
              "Both wrists receive a downward force equivalent to 600 g, with no payload inertia.",
              "The 2.2 N m pitch holding scenario applies after loss of power. Each row",
              "compares two tire frictions, 0.30 and 0.68. The strong brake represents",
              "a possible static holding torque. Its dynamic behavior is unknown.", "",*header]
    for speed in (.08,.18,.30):
        for index,mode in enumerate(["Coast","2.2 N m","9.52 N m","One brake"]):
            g=[r for r in subset("wheelhold",speed=speed) if r["case"]%4==index]
            lines.append(line(f"{speed:.2f} m/s · {mode}",g,reactions))
    lines+=["","## Contact force correction","",
            "The support column above uses [paired wheel forces](configs/reaction.json).",
            f"The original method included non-ground forces on the frame in {len(changed)}",
            "lift crash cases. All 160 pairs matched on asset digest, outcome",
            "and every other measurement. The original event records remain",
            "available. These corrections do not count as independent trials.","",
            "| Original | Paired ID | Earlier mm | Corrected mm |","|---|---|---:|---:|"]
    for r,q in changed:
        lines.append(f"| {r['id']} | {q['id']} | {r['metrics']['tip_mm']:.2f} | {q['metrics']['tip_mm']:.2f} |")
    lines+=["","## Applied gravity force on each wrist","",
            "Cruise 0.30 m/s and lowering 0.12 m/s before hard loss. Maximum swing in",
            "degrees for 30 ms engagement. Parentheses identify failures.", "",
            "| Equivalent kg | 0.8 N m | 1.5 N m | 2.2 N m | 3.0 N m |","|---|---:|---:|---:|---:|"]
    for load in (0,.60,.90):
        items=[]
        for r in subset("retention",load=load,brake_ms=30):
            x=f"{r['metrics']['excursion_deg']:.1f}"
            items.append(x if not r["events"] else f"({x})")
        lines.append(f"| {load:.2f} | "+" | ".join(items)+" |")
    lines+=["","## Local deceleration and passive holding","",
            "At 0.18 m/s with 600 g equivalent per wrist. Worst lift drop in millimeters",
            "across the two wheel brakes. Hard loss removes torque at once. Ordered",
            "link loss requests braking and starts reducing speed at 60 ms. Supply",
            "is cut 80 ms later. Parentheses identify a drop above 15 mm.", "",
            "| Descent m/s | Fault | 30 ms | 45 ms | 70 ms | Pass |","|---|---|---:|---:|---:|---:|"]
    fig,(a,b) = plt.subplots(1,2,figsize=(11.2,4.4))
    fig.subplots_adjust(left=.078,right=.97,top=.80,bottom=.16,wspace=.30)
    fig.text(.05,.936,"After power loss     /     drive and lift travel",fontsize=15,weight="bold")
    speeds=[.08,.18,.30]
    for j,(mode,color) in enumerate([("Coast","#b44b29"),("2.2 N m","#00776b"),
                                      ("9.52 N m","#4564a4"),("One brake","#9464a6")]):
        a.plot(speeds,[maximum([r for r in subset("wheelhold",speed=x) if r["case"]%4==j],"travel_mm") for x in speeds],
               marker="o",color=color,label=mode)
    a.axhline(100,ls="--",color="#8795a2")
    a.set_title("A    Hard supply loss on level ground",loc="left")
    a.set_xlabel("Entry speed (m/s)")
    a.set_ylabel("Maximum travel (mm)")
    a.legend(frameon=False,fontsize=8,loc="upper left")
    for speed,ls in [(.06,":"),(.12,"-")]:
        for task,color in [("hardstop","#b44b29"),("linkstop","#00776b")]:
            label="Hard" if task=="hardstop" else "Link"
            g=subset("sequence",task=task,descent=speed)
            vals=[maximum([r for r in g if r["initial"]["brake_ms"]==delay],"drop_mm") for delay in (30,45,70)]
            lines.append(f"| {speed:.2f} | {label} | "+" | ".join(f"({v:.1f})" if v>15 else f"{v:.1f}" for v in vals)+f" | {score(g)} |")
            b.plot([30,45,70],vals,marker="o",lw=2,color=color,ls=ls,label=f"{label} at {speed:.2f} m/s")
    b.axhline(15,ls="--",color="#8795a2")
    b.set_title("B    Brake lag and downward motion",loc="left")
    b.set_xlabel("Time to engage (ms)")
    b.set_ylabel("Lift drop (mm)")
    b.legend(frameon=False,ncol=1,fontsize=8,loc="upper left")
    svg=E/"figures"/"stop.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)
    lines += ["","## Fresh command-gate regressions","",
              "The [ordered fault streams](configs/orderedgate.json) and [40 s streams](configs/orderedlong.json)",
              "assert the brake release signal on every simulated tick. A correct",
              "stop is still an interrupted stream. Each availability cell uses new",
              "synthetic loss timings. This does not benchmark a physical radio.", "",
              "| Set | Gate pass | Unintended restart ticks |","|---|---:|---:|"]
    for k,n in [("orderedgate",1300),("orderedlong",400)]:
        g=data(k)
        assert len(g)==n
        lines.append(f"| {k} | {score(g)} | {sum(r['metrics']['stale_restarts'] for r in g)} |")
    lines += ["","| Loss | Delay | Uninterrupted 40 s | Wilson 95% |","|---|---|---:|---:|"]
    for loss,delay in [(.02,10),(.10,10),(.40,10),(.02,45)]:
        g=collect("orderedlong",loss,delay,5)
        count=sum(r["metrics"]["complete"] for r in g)
        lines.append(f"| {loss:.0%} | {delay} ms | {count}/100 | {wilson(count,100)} |")
    lines+=["","[Analysis](../scripts/stop_report.py) and [command comparison](link.md).",""]
    (E/"stop.md").write_text("\n".join(lines))


if __name__=="__main__":
    with Budget().reserve(15000000):
        main()
