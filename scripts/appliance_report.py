"""F8. Whole-cycle outcomes, paired tray variants and component diagnostics."""
import math
import numpy as np
from scripts.floor_report import E,data,plt,style
from scripts.drive_report import score
from robot.ledger import records
from robot.storage import Budget


def subset(g,**items):
    return [r for r in g if all(r["initial"].get(k)==v for k,v in items.items())]


def high(g,key):
    return max(r["metrics"][key] for r in g)


def value(g,key):
    return max((r["metrics"][key] for r in g if key in r["metrics"]),default=None)


def trials(name,n):
    g=data(name)
    assert len(g)==n and {r["case"] for r in g}==set(range(n))
    return sorted(g,key=lambda r:r["case"])


def main():
    style()
    door=trials("door",12)
    ret=trials("returnforce",24)
    rack=trials("rack",6)
    trim=trials("racktrim",8)
    original=trials("dishwasher",2)
    clear=trials("clearbar",2)
    flat=trials("rackcycle",24)
    audit=trials("rollcheck",24)
    narrow=trials("rollstop",24)
    saddle=trials("saddle",24)
    highlip=trials("rimheight",48)
    for r,q in zip(flat,audit):
        assert dict(r["initial"],stop=.014)==q["initial"]
        assert all(q["metrics"][k]==v for k,v in r["metrics"].items())
        assert q["events"]==r["events"] and q["assets_sha256"]==r["assets_sha256"]
    lines=["# F8 · dishwasher mechanism and continuous cycles","",
           "All results are synthetic reference trials at a prepared station.",
           "Load and unload start from separate resets, with the door shut",
           "in both directions. Only one plate is present. The door sleeve",
           "is manually installed for every whole-cycle test.","",
           "## Isolated motions","",
           "Maximum terminal errors use degrees for doors and millimeters",
           "for slides. The bare closing start was in collision and has no",
           "dynamic measurements. Unavailable measurements are marked —.","",
           "| Contact | Task | Pass | End error | Worst wrist N m | Grip drift mm |",
           "|---|---|---:|---:|---:|---:|"]
    for label,group in [("Bare",subset(door,extension=False)),("Sleeve",subset(door,extension=True)),
                        *[(f"{k} N m/rad",subset(ret,spring=k)) for k in [8,10,12,14]],
                        ("No overtravel",rack),("3 mm extra pull",trim)]:
        for task in sorted(set(r["initial"]["task"] for r in group)):
            g=subset(group,task=task)
            values=[value(g,k) for k in ("error","wrist_Nm","drift_mm")]
            if values[0] is not None:
                values[0]*=180/math.pi if task.startswith("door") else 1000
            cols=" | ".join("—" if v is None else f"{v:.3f}" for v in values)
            lines.append(f"| [{label}](runs/{g[0]['batch']}.0000.jsonl) | {task} | {score(g)} | {cols} |")
    lines+=["","## All stages, no reset","",
            "The first bar strike occurred in transit, after load or before",
            "unload. One vertical motion added 1.65 s. The first two rows",
            "per direction use the same 250 g plate, 8 N basket drag and μ = 0.30.",
            "Subsequent comparisons use both masses, 4/8/16 N and μ = 0.15/0.30.",
            "Every maximum below includes failures. End x is relative to the actual",
            "moving rack or fixed drain tray after the final door motion.","",
            "| Design | Task | Pass | Slip mm | Landing m/s | End x mm | Tip mm min | Duty ratio |",
            "|---|---|---:|---:|---:|---:|---:|---:|"]
    mainsets=[("Flat",audit),("Narrow",narrow),("V",saddle),
              ("Flat +5",subset(highlip,saddle=0)),("V +5",subset(highlip,saddle=.18))]
    for label,g in [("Original",original),("Clear bar",clear),*mainsets]:
        for task in ("load","unload"):
            f=subset(g,task=task)
            lines.append(f"| [{label}](runs/{f[0]['batch']}.0000.jsonl) | {task} | {score(f)} | "
                         f"{high(f,'slip_mm'):.2f} | {high(f,'impact_mps'):.3f} | "
                         f"{max(r['metrics']['final_mm'][0] for r in f):.2f} | "
                         f"{min(r['metrics']['tip_mm'] for r in f):.1f} | {high(f,'duty_ratio'):.2f} |")
    lines+=["","The flat tray uses 14 mm stop offset. Narrow shifts both end",
            "stops inward by 3 mm. V uses two passive slopes. +5 places the",
            "grip center 24 mm above the rim instead of 19 mm. The contact",
            "audit [rollcheck](configs/rollcheck.json) matched all 24 original",
            "[rackcycle](runs/rackcycle.0000.jsonl) events, geometry digests",
            "and measurements. Added signals count missing support samples and",
            "maximum offsets during the last 250 ms of the transfer stage.",
            "Each original and its audit are one result.","",
            "## Where the failures occurred","",
            "| Variant | ID | Task | g | μ | Drag N | First event | Time s | Pair at first incidental contact |",
            "|---|---|---|---:|---:|---:|---|---:|---|"]
    for label,g in [("Original",original),("Clear bar",clear),*mainsets]:
        for r in g:
            if not r["events"]:
                continue
            c=r["initial"]
            event=min(r["event_s"],key=r["event_s"].get)
            collision=" / ".join(r["metrics"]["interference"] or ["—"])
            lines.append(f"| {label} | {r['id']} | {c['task']} | {1000*c['mass']:g} | {c['mu']:.2f} | "
                         f"{c['drag']} | {event} | {r['event_s'][event]:.3f} | {collision} |")
    lines+=["","An incidental contact can be shorter than the collision threshold.",
            "The pair can therefore differ from the first disqualifying event.","",
            "## End state and wet-grip sensitivity","",
            "Counts below require every gate. Each cell has six paired cases,",
            "including three basket loads and two directions. The last columns",
            "count the state at closure separately from the earlier gates.","",
            "| Tray | 250 g · 0.30 | 250 g · 0.15 | 600 g · 0.30 | 600 g · 0.15 | Seated | Latched |",
            "|---|---:|---:|---:|---:|---:|---:|"]
    for name,g in mainsets:
        scores=[score(subset(g,mass=mass,mu=mu)) for mass in (.25,.6) for mu in (.30,.15)]
        counts=[f"{sum(r['metrics'][key] for r in g)}/{len(g)}" for key in ("seated","latched")]
        lines.append(f"| {name} | "+" | ".join(scores+counts)+" |")
    interruptions={name:sum(r["outcome"]=="interrupted" for r in records(batch=name))
                   for name in ["rollcheck","rollstop","saddle","rimheight"]}
    lines+=["",f"Interrupted workers outside the scored denominators — "+
            ", ".join(f"{k} {v}" for k,v in interruptions.items())+".",
            "Every case has a terminal record. Repeated captures and audit pairs",
            "are excluded from independent counts. These are parameter grids.",
            "They do not estimate the probability of completing a household load.","",
            "[Plot](figures/appliance.svg) · [Analysis](../scripts/appliance_report.py) · [Model](../design/appliance.md)",""]
    (E/"appliance.md").write_text("\n".join(lines))
    fig,(a,b)=plt.subplots(1,2,figsize=(11.4,4.25),layout="constrained")
    for g,label,color in [(rack,"Original pull","#bc512a"),(trim,"3 mm farther","#007b78")]:
        group=subset(g,task="rackout")
        a.plot([r["initial"]["drag"] for r in group],[r["metrics"]["error"]*1000 for r in group],
               marker="o",lw=2,color=color,label=label)
    a.axhline(8,ls="--",color="#7991a1")
    a.set(xlabel="Basket resistance (N)",ylabel="Distance from extension stop (mm)",xticks=[4,8,16,22])
    a.legend(frameon=False,loc="upper left")
    a.set_title("A    Basket pull",loc="left")
    for j,(name,g) in enumerate(mainsets):
        for i,r in enumerate(subset(g,task="unload")):
            good=r["outcome"]=="pass"
            b.plot(j+(i-5.5)/27,r["metrics"]["placement_max_mm"][0],marker="o" if good else "x",
                   ms=5 if good else 8,mew=1.6,color="#007b78" if good else "#bc512a")
    b.axhline(15,ls="--",color="#7991a1")
    b.set(xticks=range(len(mainsets)),xticklabels=[name for name,g in mainsets],
          ylabel="Peak horizontal tray offset (mm)",xlabel="Unload into tray · × indicates any failure")
    b.set_title("B    Last 250 ms after placement",loc="left")
    svg=E/"figures"/"appliance.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(15000000):
        main()
