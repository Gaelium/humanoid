"""F35h. Compare both matched drops and their independent film takes."""
import json
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import E,groups,write_table,device_report,style,save,plt,COLORS,sources,perf
from scripts.face_bounds import spread
from scripts import drum_transfer, drop_cut

INPUTS=drop_cut.INPUTS


def results(g):
    guided,powered=g["spreadwait"],g["drumload"]
    assert drum_transfer.tests(guided)==[3]
    assert list(drum_transfer.inputs())==[r["initial"] for r in powered]
    films=[drop_cut.details(r,guided[i]) for r,i in zip(g["waitfilm"],(2,3,7),strict=True)]
    assert all(row["metrics_equal"] for row in films)
    rows=[]
    for r in powered:
        c,m=r["initial"],r["metrics"]
        j=c["wait_case"]
        b=guided[j]
        n=b["metrics"]
        assert b["initial"]["gripper"]==c["gripper"]=="fixed"
        for key in ("seed","drop_case","mesh","size","refit","radius","dt","order","feed",
                    "release_gap","friction","modulus","skin","travel","bend","drop_wait"):
            assert c[key]==b["initial"][key]
        assert c["mass"]==.11633333333333333 and m["slide_mass_g"]==116.333333
        assert m["reference"]["feasible"] and not (r["interventions"] or r["retries"])
        assert m["wait_samples"]==round(1./c["dt"])
        assert m["drop"]==n["drop"] and m["original_drop"]==n["original_drop"]
        assert m["checkpoints_m_s"]==n["checkpoints_m_s"] and len(m["checkpoints_m_s"])==101
        assert m["persistent_rest"] and m["last_100ms_m_s"]<=.05
        a,d=spread(r),spread(b)
        assert a["faces"]==0 and a["held"]==a["retention"]==1.
        assert a["force_N"]==m["precontact_N"]==m["wait_contact_N"]==m["drop_contact_N"]==0.
        assert a["passed"]==bool(a["drift_mm"]<=12.)
        assert r["events"]==([] if a["passed"] else ["slide"])
        rows.append(dict(**a,loss=c["friction_model"],source=b["id"],source_shift_mm=d["drift_mm"],
                         source_pass=d["passed"],extra_N=m["wait_contact_N"],before_N=m["drop_contact_N"],
                         extra_samples=m["wait_samples"],rest_m_s=m["last_100ms_m_s"],
                         before_coverage=m["drop"]["coverage"],gain_pp=m["gain_pp"],
                         a_mm=m["tracking_mm"][0],b_mm=m["tracking_mm"][1],
                         a_sites=m["patch_size"][0],b_sites=m["patch_size"][1],
                         slider_mm_s=max(x["slider_mm_s"] for x in m["jaw_drive"]),
                         drive_mm_s=max(x["speed_mm_s"] for x in m["jaw_drive"]),
                         motor_Nm=max(x["peak_Nm"] for x in m["jaw_drive"]),
                         motor_work_J=sum(x["work_J"] for x in m["jaw_drive"]),
                         **perf(r)))
    return rows


def plot(g):
    a=results(g)
    style()
    fig,axes=plt.subplots(1,2,figsize=(11.8,4.85),gridspec_kw={"width_ratios":[1.14,1]})
    fig.subplots_adjust(left=.067,right=.965,bottom=.23,top=.73,wspace=.28)
    fig.suptitle("The same flat finish hides different grip motion",x=.067,ha="left",
                 y=.972,fontsize=16,fontweight="bold")
    fig.text(.067,.846,"Locked cylinders  /  240 × 320 mm free drops  /  Unbroken surface  /  Simulated")
    ax=axes[0]
    ax.axhspan(12.,17.,color="#f8e8dc")
    ax.axhline(12.,color=COLORS[1],lw=1.,ls="--")
    ax.text(-.43,12.35,"12 mm limit",color=COLORS[1],fontsize=9)
    for i,(how,values) in enumerate((("Guided",[q["source_shift_mm"] for q in a[::2]]),
                                   ("Motor · hard",[q["drift_mm"] for q in a[::2]]),
                                   ("Motor · slide",[q["drift_mm"] for q in a[1::2]]))):
        ax.bar(np.arange(4)+.235*(i-1),values,width=.209,color=(COLORS[4],COLORS[0],COLORS[2])[i],label=how)
    ax.set_xticks(range(4),["1  /  10 mm","5  /  10 mm","1  /  5 mm","5  /  5 mm"])
    ax.set_xlabel("Drop start  /  Mesh pitch")
    ax.set_ylim(0.,17.)
    ax.set_title("Peak shift during lift (mm)",loc="left",pad=13)
    ax.legend(frameon=False,loc="upper center",bbox_to_anchor=(.52,-.23),ncol=3,fontsize=9)
    ax=axes[1]
    for i,label in ((6,"Motor · hard"),(7,"Motor · slide")):
        y=np.array(g["drumload"][i]["metrics"]["spread_history"])
        ax.plot(y[:,0],100*y[:,1],color=COLORS[0 if i==6 else 2],lw=2,
                label=label,ls="-" if i==6 else "--")
    ax.axvspan(6.88,8.15,color="#dfe8ef",zorder=-4)
    ax.axhline(90.,color="#6c8191",ls=":",lw=1.)
    ax.text(.25,91.8,"Final target",fontsize=9)
    ax.text(7.51,18,"Lift",ha="center",fontsize=9)
    ax.set_title("Start 5 at 5 mm · Projected area (%)",loc="left",pad=13)
    ax.set_xticks([0,3,6,9,12,15])
    ax.set_xlabel("Time from drop (s)")
    ax.set_ylim(0.,105.)
    ax.set_xlim(0.,16.)
    ax.text(.5,-.335,"Both finish above 99.98%. Only one clears 12 mm.",
            fontsize=9,ha="center",transform=ax.transAxes)
    save(fig,"drumload")


def report(g,m):
    a=results(g)
    drop_cut.check(m,g)
    complete=[start for start in (1,5) if all(q["passed"] for q in a if q["drop"]==start)]
    assert complete==[1] and sum(q["passed"] for q in a)==7
    assert [q["case"] for q in a if not q["passed"]]==[7]
    assert len(g["waitfilm"])==3
    lines=["# F35h · lifting and spreading a freely dropped sheet","",
        "One of two starts passes both resolutions and both slide",
        "friction settings. The other misses by 0.100016 mm in",
        "one condition. All eight spreads finish above 99.98%",
        "projected coverage. A visible flat finish alone misses",
        "that failure. These are paired development trials with",
        "known wrist motion and a specialist contact surface.","",
        "![Shift under both hands and projection over time](figures/drumload.svg)","",
        "## What changed","",
        "The 240 × 320 mm sheet drops onto an uninterrupted table.",
        "Both hands remain above it for 3 s and descend over 1.8 s.",
        "The two drop shapes have the same seed and different initial",
        "shapes. In each pair the saved drop geometry metrics and all",
        "101 speed observations from 2 to 3 s agree exactly with the",
        "guided control. Both force windows record 0 N. All eight",
        "meet the final 100 ms of the rest test with a worst 95th",
        "percentile speed of 49.326 mm/s against 50. None is a pile.","",
        "Compare the locked cylinders of F35e with the same radius",
        "(9 mm), span (44 mm), μ = 1.10, support (950 N/m),",
        "damping (88 N·s/m) and commands on M1. The latter uses",
        "116.33 g slides, Early springs, centered pins and two local",
        "jaw command slots. Hard and slide bracket uncertain slide",
        "friction, with the rotor treatment held fixed. The full",
        "hand mass and packaging of these cylinders are unverified.",
        "The 10 mm mesh uses fourth-order pressure sampling at",
        "48 kHz, the 5 mm mesh second order at 96 kHz. These are",
        "joint sensitivity changes. They cannot isolate mesh error.","",
        "| Motor case | Start | Pitch (mm) | Friction | Guided shift | Motor A | Motor B | Peak pressure (kPa) | Slide peak (mm/s) | Gain (pp) | Result |",
        "|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---|"]
    for q in a:
        lines.append(f'| {q["case"]} | {q["drop"]} | {q["mesh_mm"]:.0f} | {q["loss"]} | '
                     f'{q["source_shift_mm"]:.2f} | {q["a_mm"]:.2f} | {q["b_mm"]:.2f} | '
                     f'{q["pressure_kPa"]:.2f} | {q["slider_mm_s"]:.2f} | {q["gain_pp"]:.2f} | '
                     f'{q["events"] or "Pass"} |')
    lines+=["","## Why the last attempt fails","",
        "Shifts are in mm. At 2.08 s after descent, keep the original",
        "material points within the contact radius plus 2 mm of either",
        "finger in each pair. Measure their displacement relative to",
        "the pair midpoint through 3.35 s. Take the 90th percentile at",
        "each sample, then the maximum. Patch membership ranges from",
        "4 to 49 vertices, which makes coarse comparisons sensitive to",
        "sampling. Guided shift is the larger of the two hands. The",
        "12 mm rule applies to lift. Later shape change is recorded",
        "separately as carry motion in the [table](drumload.csv).","",
        "On start 5 at 5 mm, the two motor hypotheses give 11.824",
        "and 12.100 mm. Both hands retain the minimum opposing force",
        "throughout the scored hold and carry windows on every run.",
        "Minimum high point on either side during hold is 74.50 mm.",
        "No recorded triangle intrusion, residual force or retreat",
        "failure. The smallest final separation exceeds 121 mm. The",
        "shift flag includes elastic deformation and rolling of the",
        "sheet around a stationary contact. F35i measures tangential",
        "motion relative to each original finger on both this package",
        "and the shared 64 mm tip. No physical friction, durability,",
        "dish or tool qualification for these cylinders.","",
        "## A 67.4 s record of the guided controls","",
        "The [cut list](waitfilm.json) identifies independent",
        "recordings, each including the entire drop through retreat.",
        "Every state digest, event list and complete measurement map",
        "matches its original control despite a different source",
        "revision. The recorded passes are repeats, excluded from",
        "the eight powered attempts. The area trace holds the last",
        "quarter-second sample or an extra phase checkpoint. The",
        "12 mm lift verdict first appears at 8.15 s.","",
        "| Cut (s) | Recorded attempt | Original attempt | Pitch (mm) | Shift (mm) | Decision |",
        "|---|---|---|---:|---:|---|"]
    for item in m["clips"]:
        start,end=item["cut_s"]
        lines.append(f'| {start:.1f}–{end:.1f} | {item["id"]} | {item["source"]} | '
                     f'{item["mesh_mm"]} | {item["lift_shift_mm"]:.3f} | {item["outcome"]} |')
    lines+=["","The local file is `.local/free-drop.mp4`. All three",
        "takes use guided fingers. The powered results are tabulated",
        "above. The last card is a comparison, without footage of a",
        "powered pickup. No cloth constraints or edited-out failures.","",
        "## Reproduction","",
        "Use the [isolated setup](../accelerated/README.md). The",
        "published configs pin the historical simulation sources. For",
        "independent repeats use the replay commands in the records.",
        "For example, the failure can be run with","",
        "```bash",g["drumload"][-1]["replay"],"```","",
        "With the exact local captures and their traces, run",
        "`python -m scripts.drop_cut` to regenerate the cut. With",
        "the manifest and compact records, run `python -m",
        "scripts.drum_report` to regenerate the plot, table and text.",
        "Do not overwrite an earlier take on a digest mismatch.","",
        *device_report(g["drumload"]),*sources(g)]
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        data=groups(INPUTS)
        reel=json.loads(drop_cut.END.read_text())
        write_table(E/"drumload.csv",results(data))
        plot(data)
        (E/"drumload.md").write_text(report(data,reel))
