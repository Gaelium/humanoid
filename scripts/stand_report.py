"""F10. Floor handling from free hands to free hands, including paired duty checks."""
from scripts.appliance_report import trials,subset,high
from scripts.drive_report import score
from scripts.floor_report import E,plt,style
from robot.storage import Budget


def main():
    style()
    g=trials("stand",6)
    bad=trials("moppark",16)
    corrected=trials("trimpark",16)
    slow=trials("yawpark",12)
    vac=trials("stepstand",14)
    geometry=trials("stickspan",20)
    switch=trials("trigger",12)
    mop=trials("moplevel",40)
    active=trials("activeduty",54)
    for a,b in zip(vac+mop,active):
        assert dict(a["initial"],source_id=a["id"],continuous=True)==b["initial"]
        assert a["assets_sha256"]==b["assets_sha256"]
        assert all(b["metrics"][k]==v for k,v in a["metrics"].items())
        assert a["events"]==[k for k in b["events"] if k!="stroke_duty"]
    lines=["# F10 · stand, operate, park and let go","",
           "All runs begin and end at the tool station. The user’s actual",
           "tools have not been measured. The upper hand squeezes a physical",
           "spring trigger on the synthetic stick. The mop has no switch.",
           "No suction, water, dirt or cord is simulated. Development grids",
           "include hardware, contact and reference failures.","",
           "## Parking and ground support","",
           "Success is for the entire motion. Upright stands rest at an",
           "assumed +0.13 rad pitch stop. The rail is a separate fixture.",
           "Heading and first-command slew are in the saved records.","",
           "| Motion | Self-standing | Rail | Worst parked yaw ° | Least ground contact | Peak command speed ratio |",
           "|---|---:|---:|---:|---:|---:|"]
    for title,group in [("Initial vacuum",subset(g,tool="stick")),("Initial mop",subset(g,tool="swiffer")),
                        ("Pressure reference error",bad),("Corrected reference",corrected),
                        ("3 s alignment",subset(slow,align_time=3.)),("4.4 s alignment",subset(slow,align_time=4.4))]:
        lines.append(f"| [{title}](runs/{group[0]['batch']}.0000.jsonl) | {score(subset(group,rail=False))} | "
                     f"{score(subset(group,rail=True))} | {max(abs(r['metrics']['park_deg']) for r in group):.1f} | "
                     f"{min(r['metrics']['contact'] for r in group):.1%} | {high(group,'reference_speed_ratio'):.3f} |")
    lines+=["","## Stick on a 4 mm square step","",
            "Matched [original cycles](runs/stepstand.0000.jsonl) and [duty audit](configs/activeduty.json).",
            "The first count uses full-cycle RMS. The second also limits working",
            "stroke RMS on every axis. One cell per stand geometry. Worst measured",
            "values shown. Sampled skid normal includes short seam impacts.","",
            "| Drag setting N | Cycle | Active | Drift mm | Head error mm | Wrist N m | Tip mm min | Cycle RMS ratio | Active RMS ratio | Skid peak N |",
            "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    stick=active[:14]
    loads=sorted({r["initial"]["resistance"] for r in stick})
    for n in loads:
        q=subset(stick,resistance=n)
        lines.append(f"| {n} | {score(subset(vac,resistance=n))} | {score(q)} | "
                     f"{high(q,'slip_mm'):.2f} | {high(q,'path_mm'):.1f} | {high(q,'wrist_Nm'):.2f} | "
                     f"{min(r['metrics']['tip_mm'] for r in q):.1f} | {high(q,'duty_ratio'):.3f} | "
                     f"{high(q,'active_duty'):.3f} | {high(q,'skid_peak_N'):.1f} |")
    lines+=["","## Diameter and switch geometry","",
            "The movement grid uses a 420 mm separation. The [shaft set](runs/stickspan.0000.jsonl)",
            "tests 5 and 15 N and friction 0.38 and 0.78. The [switch set](runs/trigger.0000.jsonl)",
            "uses a 32 mm grip and 5 N at three return rates. Center offsets are",
            "along the pole. Trigger on requires at least 2 mm depression.","",
            "| Diameter mm | Pass | Max drift mm | Least trigger time on |",
            "|---:|---:|---:|---:|"]
    for d in [.018,.024,.032,.040,.046]:
        q=subset(geometry,diameter=d)
        lines.append(f"| {1000*d:g} | {score(q)} | {high(q,'slip_mm'):.2f} | "
                     f"{min(r['metrics']['trigger_fraction'] for r in q):.1%} |")
    lines+=["","| Switch offset mm | Pass | Least on | Max travel mm | Max residual mm |",
            "|---:|---:|---:|---:|---:|"]
    for dz in [0,.035,.065,.095]:
        q=subset(switch,button_offset=dz)
        lines.append(f"| {1000*dz:g} | {score(q)} | {min(r['metrics']['trigger_fraction'] for r in q):.1%} | "
                     f"{high(q,'trigger_max_mm'):.3f} | {high(q,'trigger_end_mm'):.3f} |")
    lines+=["","## Mop loading and edge shape","",
            "The [mop grid](runs/moplevel.0000.jsonl) uses 2, 5, 10 and 15 N.",
            "Every 4 mm abrupt edge jammed. The bevel changes the floor for",
            "40 mm before the edge. The spring condition only changes swivel",
            "stiffness to 2.6 N m/rad. No attachment mechanism was evaluated.",
            "The last row removes steering lead, advance and opposite parking yaw.",
            "Columns at each drag include both stands and use the active gate.","",
            "| Surface | No rail | Rail | 2 N | 5 N | 10 N | 15 N |",
            "|---|---:|---:|---:|---:|---:|---:|"]
    edges=["Level","Square lip","Bevel","Bevel + spring","Bevel + spring, no lead"]
    results=[]
    for i,label in enumerate(edges):
        q=active[14+i::5]
        results.append([sum(r["outcome"]=="pass" for r in subset(q,resistance=n)) for n in (2,5,10,15)])
        lines.append(f"| {label} | {score(subset(q,rail=False))} | {score(subset(q,rail=True))} | "+
                     " | ".join(score(subset(q,resistance=n)) for n in (2,5,10,15))+" |")
    lines+=["","## Interpretation","",
            "All 54 paired inputs match in model digest, shared metrics and flags",
            "other than the new active duty gate. The paired integrations describe",
            "the same physical trials. The next provisional limits are 15 N on",
            "the stick, 10 N for a level mop and 5 N on a beveled step across",
            "both storage conditions. These are running-resistance settings on",
            "this motion. Skid friction, transient impact and yaw torque add load.",
            "The user’s tools and long-duty thermal capacity remain untested.","",
            "[Plot](figures/stand.svg) · [Analysis](../scripts/stand_report.py) · [Assumptions](../design/stand.md)",""]
    (E/"stand.md").write_text("\n".join(lines))
    fig,(a,b)=plt.subplots(1,2,figsize=(11.8,4.),layout="constrained",gridspec_kw=dict(width_ratios=[1.3,1]))
    for key,label,color in [("duty_ratio","Full cycle","#3972b0"),("active_duty","Working stroke","#c25529")]:
        a.plot(loads,[high(subset(stick,resistance=n),key) for n in loads],"o-",lw=2,label=label,color=color)
    a.axhline(1,ls="--",color="#8a9cab")
    a.set_xlabel("Running-resistance setting (N)")
    a.set_ylabel("Highest axis RMS / assumed continuous")
    a.set_title("A    Vacuum · what limits repetition?",loc="left")
    a.legend(frameon=False)
    from matplotlib.colors import ListedColormap
    b.imshow(results,cmap=ListedColormap(["#eed8c9","#ffd57c","#137a74"]),vmin=0,vmax=2,aspect="auto")
    b.set_xticks(range(4),["2 N","5 N","10 N","15 N"])
    b.set_yticks(range(5),edges)
    b.set_title("B    Mop · whole-cycle passes",loc="left")
    for i,a in enumerate(results):
        for j,v in enumerate(a):
            b.text(j,i,f"{v}/2",ha="center",va="center",weight="bold",color="white" if v==2 else "#122e3a")
    b.set_xlabel("One case per storage position")
    svg=E/"figures"/"stand.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(15000000):
        main()
