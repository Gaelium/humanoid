"""F13. Score matched stationary starts and diagnose release after the cleaning stroke."""
from collections import Counter

import numpy as np

from robot.storage import Budget
from scripts.assessment import Group,summary,failure_list,link_records
from scripts.drive_report import score
from scripts.floor_report import E,data,plt,style


def rows():
    return [Group("stickeval","Stick, 4 mm step"),
            Group("leveleval","Mop, level"),Group("beveleval","Mop, bevel")]


def report(groups):
    lines=["# F13a · full station sequences on previously unseen starts","",
           "Each route has 100 physical draws, with and without calibrated",
           "observations on the same robot. The tools are free-standing on a",
           "modeled hinge stop. The 40 mm bevel is a home modification.",
           "Vacuum drag spans 2–15 N. Level mop drag spans 2–10 N. Beveled mop",
           "drag spans only 2–5 N. Do not infer that a bevel improves level",
           "cleaning or that these are room or actual-tool success rates.","",
           *summary(groups),"","## Boundaries reached","",
           "Worst values over the complete scored set for each row. Columns",
           "measure grip change, maximum head error on the stroke, minimum",
           "smoothed tip reserve, minimum fraction touching the floor, maximum",
           "working-interval RMS divided by the assumed rating, and maximum",
           "wrist cut moment. Full-cycle and moving-duty gates both apply.","",
           "| Route | Mode | Slip mm | Path mm | Tip mm | Ground | Duty | Wrist N m |",
           "|---|---|---:|---:|---:|---:|---:|---:|"]
    for group in groups:
        for k,g in group.modes.items():
            def extreme(key,f=max):
                return f(r["metrics"][key] for r in g)
            assert extreme("duration_s")+.134<=45.
            lines.append(f"| {group.label} | {k} | {extreme('slip_mm'):.2f} | {extreme('path_mm'):.1f} | "
                f"{extreme('tip_mm',min):.1f} | {extreme('contact',min):.2%} | {extreme('active_duty'):.3f} | {extreme('wrist_Nm'):.2f} |")
    lines+=["","## Sensor and communication burden","",
            "| Route | Worst pose mm / degrees | Mean frame loss | Max consecutive gap ms | False accepted park |",
            "|---|---:|---:|---:|---:|"]
    for group in groups:
        g=[r["metrics"] for r in group.modes["A"]]
        bad=sum(bool(r['metrics'].get('accepted')) and "park" in r["events"] for r in group.modes["A"])
        lines.append(f"| {group.label} | {max(m['position_mm'] for m in g):.2f} / {max(m['angle_deg'] for m in g):.2f} | "
                     f"{sum(m['frames_lost'] for m in g)/sum(m['frames_sent'] for m in g):.2%} | "
                     f"{max(m['longest_gap_ms'] for m in g):.0f} | {bad} |")
    lines+=["","## Failure investigation","",*failure_list(groups),"",
            "Times here indicate the first registered flag. The original park",
            "test ran only in the last half second. In the extended trial on",
            "12074 the shaft exceeded its posture limit by 35.89 s, while the",
            "head center remained near the mark. An angle near −174° in the",
            "original heading sensor was a consequence of a fall. The lever",
            "and head need separate checks.","",
            "Five A failures occurred after release. In four, the M and E",
            "counterfactuals passed. A small difference in initial registration",
            "can change the release equilibrium. The camera consistently",
            "rejected these final images. Treat the issue as inadequate physical",
            "margin with sensitivity to the reference. No post-fall pickup was",
            "attempted. All five extra end views remained failures.","",
            "The A rates reach the initial 95% point target on these narrow",
            "tasks. The lower interval on level mopping is below it. The zero",
            "mechanical failure target was missed and no interval establishes",
            "99% field reliability. See [regressions](parking.md).","",
            *link_records(groups),"","[Figure](figures/flooreval.svg) · [Analysis](../scripts/floor_eval.py) · "
            "[Protocol](../paper/experiments.md) · [Precision audit](precision.md)",""]
    (E/"flooreval.md").write_text("\n".join(lines))


def parking():
    g=data("parkingangle")
    rest=data("rest")
    lines=["# F13b–e · avoiding a fall after release","",
           "The three selected pilot starts are 12005, 12033 and 12074. The",
           "rail is fixed in the station frame. The added post-release gates",
           "require shaft inclination ≤12° and head inclination ≤5° in world",
           "coordinates. An angle violation flags a risk even if the tool stays",
           "on the rail. The parked head must also stay near its starting point.","",
           "| Rail | Start rad | Complete M | Idle | +x 0.02 | −x 0.02 | +y 0.02 | +x 0.05 | −x 0.05 |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    def subset(g,rail,a):
        return [r for r in g if r["initial"]["rail"]==rail and r["initial"]["park_angle"]==a]
    for rail in (False,True):
        for a in (.02,.13):
            stat=subset(rest,rail,a)
            motion=subset(g,rail,a)
            assert len(stat)==18 and len(motion)==3
            values=[score(stat[k:k+3]) for k in range(0,18,3)]
            lines.append(f"| {'Yes' if rail else 'No'} | {a} | {score(motion)} | "+" | ".join(values)+" |")
    lines+=["","[Moving grid](runs/parkingangle.0000.jsonl), [15 s without the robot](runs/rest.0000.jsonl).",
            "Horizontal disturbances are half-sine impulses in N s at 900 mm",
            "along the pole. Some low-angle starts fall before the applied load.",
            "The most stable tested choice used the rail and 0.13 rad together.",
            "[Initial comparison](runs/lean.0000.jsonl) changed both variables.","",
            "## Selected failures with the same nominal stop","",
            "No independent rate estimate from this table. The five previously",
            "failed A seeds were rerun at 0.13 rad with an extended dwell. Only",
            "the physical rail was changed within each pair.","",
            "| Mode | Bare | Rail | Bare worst lean | Rail worst lean |","|---|---:|---:|---:|---:|"]
    for mode in "MEA":
        raw=[r for r in data("fallpair") if r["mode"]==mode]
        a,b=([r for r in raw if r["initial"]["rail"]==flag] for flag in (False,True))
        assert len(a)==len(b)==5
        lines.append(f"| {mode} | {score(a)} | {score(b)} | "
                     f"{max(r['metrics']['pole_lean_deg'] for r in a):.1f}° | {max(r['metrics']['pole_lean_deg'] for r in b):.1f}° |")
    lines+=["","[All 30 attempts](runs/fallpair.0000.jsonl). Seed 12074 reproduced",
            "the failure with all three controllers and passed with the rail.",
            "With free forward travel to 0.65 rad and the rail gap varied from",
            f"0 to 3 mm, [rest](runs/freerest.0000.jsonl) passed {score(data('freerest'))} and",
            f"[M/A motion](runs/freepark.0000.jsonl) passed {score(data('freepark'))}.",
            "These tests do not establish secure storage against unknown impacts",
            "or the behavior of a heavier vacuum. No physical measurements.",""]
    (E/"parking.md").write_text("\n".join(lines))


def figure(groups):
    style()
    fig,(ax,b)=plt.subplots(1,2,figsize=(11,4.25),layout="constrained")
    for mode,col,symbol in zip("MEA",["#354c69","#bd5225","#008172"],"os^"):
        g=groups[1].modes[mode]
        ax.scatter([r["initial"]["resistance"] for r in g],
                   [r["metrics"]["slip_mm"] for r in g],s=16,c=col,alpha=.72,marker=symbol,label=mode)
        bad=[r for r in g if r["events"]]
        ax.scatter([r["initial"]["resistance"] for r in bad],[r["metrics"]["slip_mm"] for r in bad],
                   s=70,facecolor="none",edgecolor="#b01e28",lw=1.25)
    ax.axhline(10,color="#8797a6",lw=1,ls=":")
    ax.set(xlabel="Nominal drag (N)",ylabel="Peak grip drift (mm)",ylim=(0,10.6))
    ax.legend(frameon=False,ncol=3,loc="lower right")
    ax.set_title("A   Level mop · 100 paired starts",loc="left")
    for r in data("fallpair"):
        if r["seed"]!=12074 or r["mode"]!="M":
            continue
        rail=r["initial"]["rail"]
        t,shaft,head,_=np.array(r["metrics"]["posture"]).T
        b.plot(t,shaft,c="#008172" if rail else "#bd5225",lw=2.5,label="Fixed rail" if rail else "Free-standing")
    b.axhline(12,color="#8797a6",lw=1,ls=":")
    b.set(xlabel="Time after start (s)",ylabel="Shaft inclination from vertical (degrees)",ylim=(0,100))
    b.set_title("B   Same release · seed 12074, M",loc="left")
    b.legend(frameon=False,loc="center right")
    fig.supxlabel("The red rings mark failed parks. All stayed below 10 mm grip drift. The second panel uses the extended dwell.",fontsize=9)
    path=E/"figures/flooreval.svg"
    fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(20_000_000):
        g=rows()
        report(g)
        parking()
        figure(g)
