"""F35e. Another second of passive settling on the same uninterrupted table."""
import numpy as np
from robot.storage import Budget
from robot import spread as motion
from scripts import settle_trials,drum_transfer
from scripts.face_bounds import spread,bounds
from scripts.fillet_report import prediction
from scripts.cloth_report import E,style,save,groups,write_table,sources,perf,device_report,plt,COLORS

INPUTS="faceaudit spreadwait"
LABELS=("R8 · 104","R8 · 44","Lock · 5","Lock · 1")


def results(g):
    rows=[]
    faces=[]
    old=g["faceaudit"][8:]
    z=g["spreadwait"]
    assert drum_transfer.tests(z)==[3]
    assert [r["initial"] for r in z]==list(settle_trials.cases())
    for i,(r,a) in enumerate(zip(z,old,strict=True)):
        c,m=r["initial"],r["metrics"]
        base=a["initial"]
        assert c==dict(base,drop_wait=1.,observe_rejection=True,face_case=i+8)
        assert a["assets_sha256"]==r["assets_sha256"]
        assert a["metrics"]["reference"]==m["reference"] and m["reference"]["feasible"]
        t=np.arange(round(motion.duration(base)*200)+1)/200.
        np.testing.assert_allclose(motion.request(base,t),motion.request(c,t+1.),atol=2.e-12,rtol=0.)
        before,now=spread(a),spread(r)
        assert now["complete"] and now["samples"]==1578 and m["duration_s"]==15.78
        assert before["complete"]==(i!=4)
        if before["complete"]:
            assert a["metrics"]["drop"]==m["original_drop"]
        assert len(m["checkpoints_m_s"])==101
        x=m["checkpoints_m_s"]
        assert x[0]==m["original_drop"]["end_speed95_m_s"] and x[-1]==now["start_speed"]
        assert m["persistent_rest"] and max(x[-11:])==m["last_100ms_m_s"]<=.05
        assert not m["start_flags"] and m["drop_contact_N"]==0.
        assert now["passed"]==(i in (3,5,7))
        faces.extend(bounds(r))
        for k in ("id","input_flags","events","held","retention","drift_mm","pressure_kPa","coverage",
                  "start_speed","strain","faces","retreat_mm","force_N","complete","stop_s"):
            now["old_"+k]=before[k]
        now.update(label=LABELS[i%4],speed2=x[0],speed3=x[-1],recent=m["last_100ms_m_s"],
                   speed_pass=m["persistent_rest"],start_coverage=m["drop"]["coverage"],gain_pp=m["gain_pp"],
                   start_height_mm=m["drop"]["height_mm"],end_height_mm=m["height_mm"],
                   clearance_mm=m["reference"]["hand_clearance_mm"],reach_mm=m["reference"]["reach_mm"],
                   first_pair_s=m["first_all_s"],last_s=m["last_touch_s"],**prediction(r),**perf(r))
        rows.append(now)
    assert len(rows)==8 and len(faces)==32
    return rows,faces


def plot(g):
    rows,_=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.5,8.25))
    fig.subplots_adjust(left=.079,right=.978,top=.831,bottom=.14,hspace=.45,wspace=.22)
    fig.text(.034,.932,"One more second at rest helps one locked grip on both grids",fontsize=15.7,weight="bold")
    fig.text(.034,.88,"Guided hands on an unbroken table    /    240 × 320 mm dry proxy    /    each cluster preserves its original drop",fontsize=10,color="#455d6b")
    ax=axes[0,0]
    for j,i in enumerate((3,7,2,6)):
        r=rows[i]
        x=g["spreadwait"][i]["metrics"]["checkpoints_m_s"]
        ax.plot(np.arange(101)*.01+2.,x,lw=1.15,c=COLORS[int(i>=4)],ls="-" if j<2 else "--")
    ax.axhline(.05,ls=":",color="#9f4138",lw=1.)
    ax.axvspan(2.9,3.,color="#dfeae8",zorder=-1)
    ax.set_xlim(2.,3.)
    ax.set_title("A    Free motion before approach",loc="left",fontsize=11)
    ax.set(xlabel="Time from drop (s)",ylabel="Speed, 95th percentile (m/s)")
    ax.text(.027,.93,"Drop 1 solid   /   drop 5 dashed",fontsize=8.6,transform=ax.transAxes,va="top",
            bbox=dict(facecolor="white",edgecolor="none",alpha=.85))
    plots=[("drift_mm","B    Material drift","Tracked displacement (mm)",12.,1),
           ("pressure_kPa","C    Local pressure","Pressure (kPa)",None,1),
           ("coverage","D    Final spread","Area coverage (%)",90.,100)]
    for ax,(field,title,ylabel,limit,scale) in zip(axes.flat[1:],plots):
        ax.set_title(title,loc="left",fontsize=11)
        if limit:
            ax.axhline(limit,ls=":",lw=1.,color="#a14239")
        for i,r in enumerate(rows):
            k=i//4
            x=i%4+(k-.5)*.4
            y=scale*r[field]
            old=r["old_"+field]
            if old is not None:
                ax.plot([x-.065,x+.065],[old*scale,y],color=COLORS[k],lw=1.2,zorder=1)
                ax.scatter(x-.065,old*scale,s=28,facecolors="white",edgecolors=COLORS[k],lw=1.2,zorder=2)
            ax.scatter(x+.065,y,s=35,marker="o" if r["passed"] else "X",c=COLORS[k],zorder=3)
        ax.set(xticks=range(4),xticklabels=LABELS,xlim=(-.48,3.48),ylabel=ylabel)
        if field=="drift_mm":
            ax.set_yscale("log")
            ax.set(ylim=(4,124),yticks=[5,10,20,40,80],yticklabels=["5","10","20","40","80"])
        elif field=="coverage":
            ax.set_ylim(84,102)
    for i,name in enumerate(("10 mm Q4 · 48 kHz","5 mm Q2 · 96 kHz")):
        fig.text(.078+.171*i,.064,name,color=COLORS[i],fontsize=9.8,weight="bold")
    fig.text(.446,.064,"Open  2 s     /     filled  3 s pass     /     cross  3 s fail     /     missing circle  solver stop",fontsize=9.2,color="#455d6b")
    fig.text(.078,.023,"R8 labels give width in mm on drop 1. Lock labels give the drop number for the same 44 mm wide cylinder. Dotted lines mark original limits.",fontsize=9.,color="#455d6b")
    save(fig,"spreadwait")


def report(g):
    rows,faces=results(g)
    z=g["spreadwait"]
    lines=["# F35e · wait before approaching loose fabric","",
      "![Speed, drift, pressure and spread](figures/spreadwait.svg)","",
      "Three of eight guided trials pass after 3 s, up from",
      "zero of eight at 2 s. The 44 mm locked cylinders on",
      "drop 1 are the only combination that passes both grids.",
      "The same fingers still slide too far on drop 5. Large",
      "pressure changes preclude a converged contact claim.","",
      "## Where the extra second goes","",
      "Let a 240 × 320 mm proxy fall freely onto the same bare",
      "table. The reference then descends for 1.8 s, gathers",
      "the unmarked cloth, lifts, spreads, lowers, opens and",
      "retreats. The trial lasts 15.78 s. Both wrists follow",
      "known-state commands with direct sliding fingers. There",
      "is no actuation of the cylinders or simulated rack drive",
      "in this comparison. R8 gives the pad radius. Its labels",
      "give width. Lock 1 and Lock 5 refer to the starting drop",
      "with 18 mm diameter fixed cylinders, 950 N/m suspension",
      "and assumed friction 1.10. Both R8 tests use drop 1.",
      "Geometry, suspension and friction differ between families.","",
      "All eight original asset hashes and reference checks match.",
      "The shifted requests agree over the full 200 Hz motion.",
      "All seven completed original drops reproduce their recorded",
      "2 s state. The original wide R8 fine trial stopped at the",
      "velocity guard, leaving no completed drop record to compare.",
      "The early contact monitor covers the first 2 s and reads",
      "zero. The reference stays aloft for the extra second,",
      "but these runs lack a continuous force log over that second.",
      "Add it on the powered trials. The 101 sampled speeds cover",
      "the delay at 10 ms intervals. All last 11 samples pass",
      "0.050 m/s, with little slack on the fine grid.","",
      "| Grid and drop | Speed at 2 s | At 3 s | Last 100 ms max (m/s) | Start cover |",
      "|---|---:|---:|---:|---:|"]
    for i in (3,2,7,6):
        r=rows[i]
        lines.append(f'| {r["mesh_mm"]:g} mm Q{r["order"]}, {r["drop"]} | {r["speed2"]:.6f} | {r["speed3"]:.6f} | '
              f'{r["recent"]:.6f} | {100*r["start_coverage"]:.2f}% |')
    lines+=["","## Outcomes on every reference","",
      "10 mm uses order four pressure at 48 kHz. 5 mm uses",
      "order two at 96 kHz. This changes three numerical settings.",
      "Maximum patch drift must stay within 12 mm. Both hands",
      "must keep hold. Pressure is the modeled local maximum.",
      "Flags below retain numerical and task failures together.","",
      "| Tip | Pitch | Old → new drift (mm) | Peak pressure (kPa) | Max strain | Final cover | Result at 3 s |",
      "|---|---:|---:|---:|---:|---:|---|"]
    for r in rows:
        old="stop" if r["old_drift_mm"] is None else f'{r["old_drift_mm"]:.2f}'
        lines.append(f'| {r["label"]} | {r["mesh_mm"]:g} | {old} → {r["drift_mm"]:.2f} | {r["pressure_kPa"]:.2f} | '
             f'{100*r["strain"]:.2f}% | {100*r["coverage"]:.2f}% | {r["events"] or "pass"} |')
    pair=[rows[i] for i in (3,7)]
    assert all(r["held"]==r["retention"]==1. and r["retreat_mm"]>121 and r["force_N"]==0. for r in pair)
    assert all(r["faces"]==0 and not r["velocity_stop"] for r in pair)
    lines+=["","The wide R8 at 5 mm now finishes but reaches 42.26 mm",
      "drift and reports intrusion. Final cover alone would have",
      "missed both failures. No new velocity guard fired. The",
      "signed per-vertex velocity prediction is checked against",
      "the recorded internal, gravity and table, self-contact",
      "and hand forces in all eight new attempts.","",
      "The successful locked pair retains both contacts through",
      "the lift and carry checks with no detected face intrusions,",
      "zero final grip and over 121 mm retreat. Drift differs by",
      f'{abs(pair[0]["drift_mm"]-pair[1]["drift_mm"]):.3f} mm. Peak pressure changes by '
      f'{abs(pair[0]["pressure_kPa"]-pair[1]["pressure_kPa"]):.2f} kPa.',
      "Test these same starts with both slide laws, finite drive",
      "authority and actual feedback delays. No garment, separation",
      "or general tool-hand qualification follows from this spread.","",
      "[All attempts](spreadwait.csv) · [Four fingertips](waitfaces.csv) ·",
      "[Original grids](faces.md) · [Protocol](../paper/experiments.md).",
      "Rebuild with `python -m scripts.settle_report`.","",*device_report(z),
      *sources({"spreadwait":z}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        rows,faces=results(g)
        write_table(E/"spreadwait.csv",rows)
        write_table(E/"waitfaces.csv",faces)
        style()
        plot(g)
        (E/"spreadwait.md").write_text(report(g))
