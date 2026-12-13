"""F35c and d. Separate surface intrusion, material drift and solver stops."""
import numpy as np
from robot.storage import Budget
from robot.fingers import tips
from scripts import fillet_trials
from scripts.face_bounds import bounds,spread
from scripts.cloth_report import groups,save,style,plt,COLORS,E,write_table,sources,perf,device_report

INPUTS="faceaudit filletload"
NAMES=("R8 wide","R8 narrow","R8 extended","Lock 5","Lock 5 ext.","Lock 1","Lock 1 ext.")
GRID=("10 mm · Q2","10 mm · Q4","5 mm · Q2")


def prediction(r):
    m=r["metrics"]
    p=m["prediction"]
    assert p["nonfinite_step"] is None
    dt=r["initial"]["dt"]
    bad=p.get("velocity_rejected",False)
    assert bad==("solver" in r["events"])==(p["speed_m_s"]>=p["limit_m_s"])
    force=sum(np.array(p[k]) for k in ("internal_N","table_gravity_N","self_N","hand_N"))
    np.testing.assert_allclose(np.array(p["prior_m_s"])+dt*force*1.e6/p["mass_mg"],
                               p["proposed_m_s"],atol=1.e-5,rtol=0.)
    assert abs(np.linalg.norm(p["proposed_m_s"])-p["speed_m_s"])<3.e-6
    if bad:
        assert p["step"]==p["speed_step"] and abs(dt*p["step"]-p["t_s"])<=1.e-6
        assert p["hand_N"]==[0.,0.,0.]
    return dict(velocity_stop=bad,proposal_m_s=p["speed_m_s"],vertex=p["vertex"],mass_mg=p["mass_mg"],
        proposal_s=p["t_s"],prior_m_s=np.linalg.norm(p["prior_m_s"]),
        **{k:np.linalg.norm(p[k]) for k in ("internal_N","table_gravity_N","self_N","hand_N")})


def results(g):
    original=list(fillet_trials.controls())
    assert [r["initial"] for r in g["faceaudit"]]==original
    rows=[]
    checks=[]
    for i,(r,c) in enumerate(zip(g["filletload"],fillet_trials.instrumented(),strict=True)):
        ref=g["faceaudit"][c["face_case"]]
        assert c==r["initial"]
        a,b=r["metrics"],ref["metrics"]
        assert a["reference"]==b["reference"] and a["reference"]["feasible"]
        v=spread(r)
        u=spread(ref)
        if v["complete"]:
            assert a["drop"]==b["drop"]
            assert v["faces"]==0 and v["pressure_ms"] is None
        t=tips(c)[0]
        width=2000.*t.half[1]
        flat=width-2000.*t.half[0]
        assert c["gripper"] in ("fillet","capsule")
        assert not any(x["faces"] for x in bounds(r))
        checks.extend(bounds(r))
        v.update(geometry=NAMES[i%7],grid=GRID[i//7],width_mm=width,straight_mm=flat,
                 all_s=a.get("first_all_s"),last_touch_s=a.get("last_touch_s"),
                 **prediction(r),**perf(r))
        for key in ("id","events","complete","input_flags","first_ms","faces","drift_mm","pressure_kPa",
                    "held","retention","coverage","force_N","retreat_mm"):
            v["prior_"+key]=u[key]
        rows.append(v)
    assert len(checks)==72
    return rows,checks


def plot(g):
    rows,_=results(g)
    fig,axes=plt.subplots(2,2,figsize=(13.,8.2))
    fig.subplots_adjust(left=.074,right=.979,top=.827,bottom=.137,wspace=.188,hspace=.46)
    fig.text(.032,.93,"Rounded ends clear the cloth surface but still lose the grip",fontsize=16.,weight="bold")
    fig.text(.032,.873,"Unassisted spread   /   four starts   /   left to right within a group, three grids   /   each revised point is paired with its original end cap",fontsize=9.7,color="#455d6b")
    for ax,(key,title,limit) in zip(axes.flat,(("drift_mm","A    Grip drift (mm)",12.),("pressure_kPa","B    Peak pressure (kPa)",None),
             ("coverage","C    Final projected fraction",None),("faces","D    Triangle and tip pairs past the limit",None))):
        ax.set_title(title,loc="left",fontsize=10.7)
        if limit:
            ax.axhline(limit,color="#aa5437",lw=.85,ls="--")
        for i,r in enumerate(rows):
            x=i%7+(i//7-1)*.204
            color=COLORS[i//7]
            v=r[key]
            u=r["prior_"+key]
            if u is not None:
                ax.scatter(x-.025,u,facecolors="white",edgecolors="#819099",lw=1.,s=28,zorder=2)
                if v is not None:
                    ax.plot([x-.025,x+.025],[u,v],c="#8999a1",lw=.9,zorder=1)
            if v is not None:
                ax.scatter(x+.025,v,c=color,s=21,marker="o^D"[i//7],zorder=3)
            else:
                ax.text(x,.90,"×",ha="center",va="center",transform=ax.get_xaxis_transform(),color=color,weight="bold")
        if key=="faces":
            ax.set_yticks(range(5))
            ax.set_ylim(-.24,4.87)
        if key=="drift_mm":
            ax.set_yscale("log")
            ax.set_yticks([8,12,20,40,80],["8","12","20","40","80"])
            ax.minorticks_off()
        ax.set(xticks=range(7),xticklabels=["104 / 88","44 / 28","60 / 44","44 / 26","62 / 44","44 / 26","62 / 44"],xlim=(-.52,6.52))
        ax.tick_params(axis="x",labelsize=8.6)
        for v in (2.5,4.5):
            ax.axvline(v,c="#bdc5ca",lw=.6)
        ax.set_xlabel("R8 · drop 1                     Lock · drop 5       Lock · drop 1",fontsize=9.)
    fig.text(.075,.023,"Width / straight length in mm. Open circle = control. Filled circle = 10 mm Q2. Triangle = 10 mm Q4. Diamond = 5 mm Q2. × = stopped.",fontsize=9.,color="#455d6b")
    save(fig,"filletload")


def metric(value,n=2):
    return "–" if value is None else f"{value:.{n}f}"


def report(g):
    rows,hits=results(g)
    done=[r for r in rows if r["complete"]]
    passed=[r["case"] for r in rows if r["passed"]]
    assert passed==[4,12,17,18]
    assert [r["case"] for r in rows if r["input_flags"]]==[15,19,20]
    assert all(r["force_N"]==0. for r in done)
    lines=["# F35c · round off the transverse edges","",
        "![Contacts on the three grids](figures/filletload.svg)","",
        "Four of 21 unassisted spreading starts met all gates. None of",
        "the seven rounded profiles on their assigned drops passes both",
        "denser settings. No roller meets the two-drop criterion.","",
        "## Geometry and execution","",
        "A sphere swept over a rectangular core rounds the R8 pad. A",
        "sphere swept along an axis makes the R9 locked drum. The full",
        "width stays fixed in the first comparison. The next variant",
        "restores the straight length of the narrow controls. This tests",
        "a stationary drum on each side. There is no driven winding motion.",
        "Do not pool R8 and R9 stiffnesses for a ranking.","",
        "All seven starts on each grid use their original feasible commands",
        "and unbroken table. Each completed motion exactly reproduces its",
        "control's initial drop metrics. Pressure and geometry checks use",
        "the same two-step search interval. The grids are 10 mm at 48 kHz",
        "with pressure orders 2 and 4, then 5 mm at 96 kHz with order 2.",
        "Q denotes pressure sampling order. Each row is one attempt.","",
        "| Case | Shape and drop | Width / straight (mm) | Grid | Drift original → new (mm) | Peak (kPa) | Min carry | Final area | Retreat (mm) | Flags |",
        "|---:|---|---:|---|---:|---:|---:|---:|---:|---|"]
    for r in rows:
        lines.append(f'| {r["case"]} | {r["geometry"]} | {r["width_mm"]:.0f} / {r["straight_mm"]:.0f} | {r["grid"]} | '
            f'{metric(r["prior_drift_mm"])} → {metric(r["drift_mm"])} | {metric(r["pressure_kPa"],1)} | '
            f'{metric(r["retention"])} | {metric(r["coverage"],4)} | {metric(r["retreat_mm"])} | {r["events"] or "pass"} |')
    lines+=["","No crossing was detected in the 72 tip records from 18 completed",
        "motions. This checks mid-surface intrusion beyond 0.5 mm at the",
        "search steps. It cannot exclude contact errors between samples.",
        "The [original trials](intrusion.md) include nine triangle and tip",
        "pairs over the same 12 distinct grid and start combinations.",
        "The arrested motions have no final clearance certificate.","",
        "Every completed motion ends at zero hand reaction, even the two",
        "that lose a fold at the higher pressure order. On drop 1 the",
        "44 mm locked tip drifts 12.04, 9.85 and 10.03 mm. The finest",
        "run fails the input gate. On drop 5 the same 44 mm tip passes",
        "only at the finest setting. Enlarging to 62 mm gives a coarse",
        "and fine pass, but drift reaches 24.17 mm at order four.",
        "Changing pressure sampling can reverse a design choice.","",
        "## Where the solver stopped","",
        "| Case | Step time (s) | Vertex | Before → proposed (m/s) | Internal (N) | Self (N) | Hand (N) |",
        "|---:|---:|---:|---:|---:|---:|---:|"]
    for r in rows:
        if r["velocity_stop"]:
            lines.append(f'| {r["case"]} | {r["proposal_s"]:.6f} | {r["vertex"]} | '
                f'{r["prior_m_s"]:.3f} → {r["proposal_m_s"]:.3f} | {r["internal_N"]:.5f} | '
                f'{r["self_N"]:.5f} | {r["hand_N"]:.5f} |')
    lines+=["","All three rejected updates were finite. Reconstructed force",
        "increments reproduce the vector proposal within 0.00001 m/s.",
        "No direct hand load acted on the rejected vertex at that instant.",
        "Case 14 also had self contact. The last force sample cannot",
        "locate the origin of a propagating disturbance. Retain the speed",
        "guard. Test longer free settling on the matching control drops",
        "and improve material integration before promoting a profile.","",
        "[Paired data](filletload.csv) · [Tip records](fillet_tips.csv) ·",
        "[Independent geometry checks](../tests/test_fillet.py) ·",
        "[Protocol](../paper/experiments.md). Regenerate with",
        "`python -m scripts.fillet_report`.","",*device_report(g["filletload"]),
        *sources({"filletload":g["filletload"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        rows,hits=results(g)
        write_table(E/"filletload.csv",rows)
        write_table(E/"fillet_tips.csv",hits)
        style()
        plot(g)
        (E/"filletload.md").write_text(report(g))
