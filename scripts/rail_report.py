"""Fixed-rail comparison and the ground-contact correction, F13f–h and F13j."""
import numpy as np

from robot.run import exact_case
from robot.storage import Budget
from scripts.assessment import Group,summary,failure_list,link_records
from scripts.drive_report import score
from scripts.floor_report import E,data,plt,style


def select(rows,**criteria):
    return [r for r in rows if all(r["initial"].get(k)==v for k,v in criteria.items())]


def worst(g,key,fn=max):
    return fn(r["metrics"][key] for r in g)


def report(groups):
    lines=["# F13f–h, j · why a pole rail is insufficient","",
           "The mop started with a 0–3 mm gap to a fixed rail and a free",
           "forward hinge limit of 0.65 rad. Both routes use open hands, a",
           "0.13 rad parked angle and the F13b world-angle and dwell gates.",
           "One stroke with a turn is the entire assigned route. The two",
           "loads differ (2–10 N level, 2–5 N over a 40 mm bevel).","",
           *summary(groups),"","## What stopped completion","",*failure_list(groups),"",
           "The last image had to match the surveyed shaft model. It rejects",
           "a radial residual over 4 mm or a tangent-slope mismatch over 0.025.",
           "Each affected case had two shape rejections. All stayed within",
           "the short-window physical limits. Longer storage is a separate test.","",
           "| Surface | Mode | Max lean ° | Worst endpoint shift mm | Max slip mm | Min tip mm | Max active duty |",
           "|---|---|---:|---:|---:|---:|---:|"]
    for g in groups:
        for r in g.failures():
            assert r["events"]==["unverified"] and r["metrics"]["end_faults"]==["shape","shape"]
        for mode,rows in g.modes.items():
            lines.append(f"| {g.label} | {mode} | {worst(rows,'pole_lean_deg'):.2f} | "
                         f"{worst(rows,'park_mm'):.2f} | {worst(rows,'slip_mm'):.2f} | "
                         f"{worst(rows,'tip_mm',min):.1f} | {worst(rows,'active_duty'):.3f} |")
    pilot=data("railpilot")
    lines+=["","## Heavier stick in the open rail","",
           f"On eight paired development starts the stick passed {score(pilot)}",
           f"([all attempts](runs/railpilot.0000.jsonl)). By mode the scores were "+
           ", ".join(k+" "+score(select(pilot,mode=k)) for k in 'MEA')+".",
           "The simple drag law has zero force at zero speed. The following",
           "15 s [stationary tests](runs/creep.0000.jsonl) vary the speed",
           "parameter in the denominator. Neither setting models stiction.","",
           "| Speed scale mm/s | Rail | With 10 mm heel gap | Peak shift without / with mm |",
           "|---:|---:|---:|---:|"]
    for reg in (.017,.004):
        grp=select(data("creep"),regularization=reg)
        no,yes=[select(grp,heel_gap=x) for x in (None,.010)]
        assert len(no)==len(yes)==8
        lines.append(f"| {1000*reg:g} | {score(no)} | {score(yes)} | "
                     f"{worst(no,'max_shift_mm'):.2f} / {worst(yes,'max_shift_mm'):.2f} |")
    lines+=["","## Stop geometry and moving clearance","",
            "[Initial gaps](runs/heel.0000.jsonl) use M. [Departure shifts](runs/stepout.0000.jsonl)",
            "use M and A on the same eight starts. Snags during the stroke count",
            "even when the final pose passes. The peak force includes parking.","",
            "| Heel gap mm | Offset mm | Mode | Complete | Snags | Max load N | Max park shift mm | Min running separation mm |",
            "|---:|---:|---|---:|---:|---:|---:|---:|"]
    for gap,offset in [(.005,None),(.010,None),(.015,None),(.002,.017),(.002,.027)]:
        g=select(data("stepout" if offset else "heel"),heel_gap=gap,departure=offset)
        assert len(g)==(16 if offset else 8)
        d=select(data("project"),heel_gap=gap) if not offset else g
        sep=f"{worst(d,'axis_gap_mm',min):.3f}" if d else "—"
        lines.append(f"| {gap*1000:g} | {(offset or 0)*1000:g} | {'M, A' if offset else 'M'} | "
                     f"{score(g)} | {sum('snag' in r['events'] for r in g)} | "
                     f"{worst(g,'heel_N'):.2f} | {worst(g,'park_mm'):.2f} | {sep} |")
    a,b=data("project")[0],data("project")[9]
    lines+=["","The first raw box distance reading on trial 0 in the [distance audit](runs/project.0000.jsonl)",
            f"gave {a['metrics']['running_clearance_mm']:.2f} mm where the largest separating",
            f"projection was {a['metrics']['axis_gap_mm']:.4f} mm. On trial 9 it gave zero",
            f"at a positive projection of {b['metrics']['axis_gap_mm']:.2f} mm. Use this projection",
            "as a lower bound on positive separation. Keep independent load",
            "and contact gates. The 10 mm trial has no audited gap.","",
            "## Matched mop correction","",
            "Eight failed starts plus four stress controls. [All 36 reruns](runs/mopseat.0000.jsonl)",
            "add both the 2 mm stop and a 17 mm departure. They cannot isolate",
            "these two effects or serve as an independent estimate. A results follow.","",
            "| Seed | Prior result | Prior shift mm | New result | New shift mm | Estimated mm |",
            "|---:|---|---:|---|---:|---:|"]
    corrected=data("mopseat")
    paired=[]
    for r in corrected:
        g=next(g for g in groups if r["seed"] in g.pairs)
        prev=g.pairs[r["seed"]][r["mode"]]
        assert dict(exact_case(prev),heel_gap=.002,departure=.017,project=True)==exact_case(r)
        paired.append(prev)
        if r["mode"]=="A":
            m=r["metrics"]
            lines.append(f"| {r['seed']} | {prev['outcome']} | {prev['metrics']['park_mm']:.2f} | "
                        f"{r['outcome']} | {m['park_mm']:.2f} | {m['verified_mm']:.2f} |")
    assert {r["id"] for r in paired if r["events"]}=={r["id"] for g in groups for r in g.failures()}
    lines+=["",f"Across the three modes the selected starts went from {score(paired)} to {score(corrected)}.",
            f"Smallest moving gap {worst(corrected,'axis_gap_mm',min):.2f} mm. Maximum",
            f"load {worst(corrected,'heel_N'):.2f} N. {sum(r['retries'] for r in corrected)} extra images.","",
            "## Extended storage without the robot","",
            "The two lowest-resistance or highest-shaft-mass selections from",
            "each route were tested [for 120 s](runs/twomin.0000.jsonl).",
            "For each, compare no disturbance and a +x impulse of 0.05 N s",
            "at 3 s. The stick cases crossed the angle limit before the impulse.",
            "First time above 12° is shown for the undisturbed rail-only case.","",
            "| Tool and seed | Rail | Rail + heel | First angle flag s | Worst head shift mm, rail / both |",
            "|---|---:|---:|---:|---:|"]
    full=data("twomin")
    for seed in sorted({r["seed"] for r in full}):
        no,yes=[select(full,seed=seed,heel_gap=x) for x in (None,.002)]
        assert len(no)==len(yes)==2
        idle=select(no,impulse=[0.,0.,0.])[0]
        lines.append(f"| {idle['initial']['tool']} {seed} | {score(no)} | {score(yes)} | "
                     f"{idle['event_s']['fall']:.2f} | {worst(no,'max_shift_mm'):.1f} / "
                     f"{worst(yes,'max_shift_mm'):.2f} |")
    lines+=["","The rail dissipates no energy at the head. With the assumed",
            "smooth resistance, the head can slide as gravity loads the rail.",
            "A real brush or wheel can stick. Measure breakaway force, drift",
            "and stop compliance before trusting this storage geometry.",
            "Two minutes with one impulse direction does not validate retention.","",
            *link_records(groups),"","[Figure](figures/rail.svg) · [Source](../scripts/rail_report.py) · "
            "[Geometry](../design/stand.md) · [Protocol](../paper/experiments.md)",""]
    (E/"rail.md").write_text("\n".join(lines))


def figure(groups):
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(11.5,4.5),layout="constrained")
    for g,color in zip(groups,("#1b746e","#334f86")):
        rows=g.modes["A"]
        a.scatter([r["initial"]["resistance"] for r in rows],[r["metrics"]["park_mm"] for r in rows],
                  s=14,c=color,label=g.label,alpha=.72)
    rejected=[r for g in groups for r in g.failures()]
    a.scatter([r["initial"]["resistance"] for r in rejected],[r["metrics"]["park_mm"] for r in rejected],
              s=81,edgecolor="#b13b21",facecolor="none",label="Image rejected twice",linewidths=1.2)
    a.set(xlabel="Nominal drag (N)",ylabel="Head displacement (mm)",ylim=(0,25))
    a.set_title("A   Rail alone · 200 observed starts",loc="left")
    a.legend(frameon=False,fontsize=9)
    for seed,c in [(14057,"#bf592b"),(18058,"#334f86")]:
        for gap in (None,.002):
            r=select(data("twomin"),seed=seed,heel_gap=gap,impulse=[0.,0.,0.])[0]
            t,p,_=np.array(r["metrics"]["pose"]).T
            b.plot(t,p,c=c,ls="--" if gap else "-",lw=2,
                   label=f"{'Mop' if seed==14057 else 'Stick'} {seed} · {'both' if gap else 'rail'}")
    b.axhline(12,color="#7a858c",ls=":",lw=1.3)
    b.set(xlabel="Time without robot (s)",ylabel="Shaft inclination (degrees)",xlim=(0,42),ylim=(0,100))
    b.set_title("B   Storage from rest · no bump",loc="left")
    b.legend(frameon=False,fontsize=8.6,loc="center right")
    fig.supxlabel("Panel B zooms to 42 of 120 s. Dashed curves with the heel overlap near 7.5°. The dotted limit is 12°.",fontsize=9)
    p=E/"figures/rail.svg"
    fig.savefig(p,metadata={"Date":None})
    p.write_text("\n".join(line.rstrip() for line in p.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(20_000_000):
        g=[Group("levelrail","Level mop"),Group("bevelrail","Beveled mop")]
        report(g)
        figure(g)
