"""F36x. Isolate load retention from the shape and placement left on the table."""
import numpy as np
from matplotlib.patches import Rectangle

from robot.storage import Budget
from scripts import hands_report,wide_cloth,bite_grid
from scripts.cloth_report import E,groups,style,save,write_table,NUMERICAL,COLORS,plt,device_report,sources

INPUTS="twohands midfold widepair"
TABLES=("widepair","widecontacts")
LABELS=("Edge fold","Spread 1","Spread 5","Stack center","Stack edge","Center line","Center arc")
GATES=("hold","shift","carry","retreat","geometry","speed","finish")
NAMES=("Hold","Shift","Carry","Clear","Faces","Drive","Finish")


def read(r,label,old):
    c,m=r["initial"],r["metrics"]
    d,faces=hands_report.observe(r)
    events=set(r["events"])
    assert not (r["interventions"] or r["retries"]) and r["mode"]=="M"
    assert c["series"]["plant"]=="m1" and c["series"]["cartridge"]=="center"
    assert c["strip_span"]==.064 and c["cutback"]==.014
    assert c["series"]["spring"]=="early" and c["jaw_tags"]=="ab" and c["jaw_wire"]=="three"
    assert c["inspect_faces"] and c["self_collision"] and c["trace_digest"]
    assert (d["face_hits"]>0)==("face_into_hand" in events)
    assert ("slide" in events)==(d["patch_min"]==0 or d["slide_mm"]>12.)
    assert ("dwell" in events)==(d["hold"]<.90)
    assert bool(events & {"lost_fold","lost_grasp"})==(
        d["carry"]<.90 or max(m["longest_gap_ms"])>=60.)
    assert m["reference"]["feasible"]
    h=not events.intersection({"dwell","lift"})
    gates=dict(hold=h,shift="slide" not in events,carry=not events.intersection({"lost_fold","lost_grasp"}),
               retreat=not events.intersection({"retained","release"}) and m["end_force_N"]<=.001
                       and m["retreat_mm"]>=80.,
               geometry=not events.intersection({"face_into_hand","finger_penetration","self_penetration",
                                                 "support_penetration","rigid_overlap","face_penetration"}),
               speed=not events.intersection({"jaw_speed","slider_speed","shaft_speed"}),
               finish=d["passed"])
    flags=m.get("inverted_flags")
    drives=m["jaw_drive"]
    peak=max(max(q[k] for q in drives) for k in ("speed_mm_s","slider_mm_s"))
    return dict(id=r["id"],case=r["case"],motion=label,model=c["model"],pitch_mm=1000*c["size"][0]/(c["mesh"][0]-1),
                loss=c["friction_model"],prior=old["id"],prior_pass=old["outcome"]=="pass",
                prior_flags=" ".join(old["events"]),prior_shift_mm=max(old["metrics"]["tracking_mm"]),
                hold_fraction=d["hold"],lift_mm=d["lift_mm"],patch_min=d["patch_min"],
                shift_mm=d["slide_mm"],carry_fraction=d["carry"],gap_ms=max(m["longest_gap_ms"]),
                end_force_N=m["end_force_N"],retreat_mm=m["retreat_mm"],faces=d["face_hits"],
                first_ms=d["first_face_ms"],start_flags=" ".join(m.get("start_flags",[])),
                projection=m.get("projection"),overlap=m.get("overlap"),lower_N=m.get("lower_force_N"),
                lower_motion_mm=m.get("lower_drift_mm"),center_mm=m.get("center_mm"),height_mm=m.get("height_mm"),
                fold_mm=m.get("fold_mm"),p90_mm=m.get("p90_mm"),base_mm=m.get("stationary_mm"),
                reflected_mm=m.get("reflected_mm"),alternate_flags=" ".join(flags) if flags is not None else None,
                motor_mm_s=max(h["speed_mm_s"] for h in drives),slide_mm_s=d["slide_peak_mm_s"],
                peak_mm_s=peak,reserve=peak<=36.,down_N=m["peak_down_N"],jaw_N=m["peak_jaw_N"],
                pressure_kPa=m["pressure_kPa"],events=d["flags"],numerical=bool(events&NUMERICAL),
                **gates),faces


def results(g,refined=False):
    rows=[]
    face=[]
    if refined:
        targets=g["widefine"]
        inputs=list(bite_grid.refine())
    else:
        targets=g["widepair"]
        inputs=list(wide_cloth.driven())
    assert len(targets)==14 and [r["initial"] for r in targets]==inputs
    prior=list(wide_cloth.two())
    for i,r in enumerate(targets):
        name,j,c=prior[i//2]
        other=g[name][j]
        assert other["initial"]==c
        if refined:
            other=g["widepair"][i]
        a,b=read(r,LABELS[i//2],other)
        rows.append(a)
        face.extend(b)
    for lo,hi in zip(inputs[::2],inputs[1::2],strict=True):
        assert lo["friction_model"]=="hard" and hi==dict(lo,friction_model="slide")
    return rows,face


def compare(coarse,fine):
    out=[]
    for a,b in zip(coarse,fine,strict=True):
        assert a["id"]==b["prior"] and a["motion"]==b["motion"] and a["loss"]==b["loss"]
        flags=[]
        if a["numerical"] or b["numerical"]:
            flags.append("numerical")
        if set(a["events"].split())!=set(b["events"].split()):
            flags.append("gates")
        row=dict(first=a["id"],second=b["id"],motion=b["motion"],loss=b["loss"])
        for key,tol in (("motor_mm_s",2.),("slide_mm_s",2.),("lift_mm",2.),("shift_mm",2.),
                        ("jaw_N",None),("down_N",None),("hold_fraction",.05),("carry_fraction",.05),
                        ("projection",.02),("overlap",.02),("fold_mm",2.),("center_mm",2.)):
            x,y=a[key],b[key]
            assert (x is None)==(y is None)
            row["change_"+key]=y-x if y is not None else None
            if y is not None and abs(y-x)>(tol if tol is not None else max(.5,.2*abs(x)))+1.e-8:
                flags.append(key)
        both=a["finish"] and b["finish"]
        out.append(dict(**row,agreement=not flags,passed=both,qualifies=bool(both and not flags),issues=" ".join(flags)))
    return out


def plot(g):
    rows,_=results(g)
    style()
    fig,axes=plt.subplots(1,2,figsize=(11.9,6.4),gridspec_kw={"width_ratios":[1.38,1.]})
    fig.subplots_adjust(left=.18,right=.968,bottom=.18,top=.76,wspace=.11)
    fig.suptitle("Which part of each two-hand motion passed?",x=.03,ha="left",y=.969,
                 fontsize=16,weight="bold")
    fig.text(.03,.874,"64 mm stepped tips   /   Free sheets on an uninterrupted surface   /   10 mm mesh at 48 kHz   /   Simulation",fontsize=10)
    left,right=axes
    for a in axes:
        a.set_ylim(13.52,-.52)
        for y in np.arange(1.5,13.,2):
            a.axhline(y,lw=.8,color="#d2dde4",zorder=-3)
        a.tick_params(axis="both",length=0)
        a.tick_params(axis="x",bottom=False,top=True,labelbottom=False,labeltop=True,pad=9)
        for spine in a.spines.values():
            spine.set_visible(False)
    left.set_xlim(-.51,len(GATES)-.49)
    left.set_yticks(np.arange(14),[f'{d["motion"]}   /   {d["loss"]}' for d in rows],fontsize=9)
    left.set_xticks(np.arange(len(GATES)),NAMES,fontsize=9)
    right.set_xlim(-1.,92.)
    right.set_yticks([])
    right.set_xticks([0.,12.,40.,60.,80.])
    right.axvline(12.,ls="--",lw=1.,color=COLORS[1])
    right.set_xlabel("Peak lift shift (mm)    /    Limit 12 mm",labelpad=11)
    for i,d in enumerate(rows):
        for j,key in enumerate(GATES):
            ok=d[key]
            color=COLORS[0] if ok else COLORS[1]
            left.add_patch(Rectangle((j-.45,i-.387),.9,.774,fc=color if j==6 else
                                      ("#d9efe9" if ok else "#f9e0cf"),ec="none"))
            left.text(j,i,"Pass" if ok else "Miss",color="white" if j==6 else color,
                      ha="center",va="center",fontsize=8,weight="bold")
        s=d["shift_mm"]
        right.hlines(i,0.,s,lw=2,color="#b9cdd7")
        right.scatter(s,i,s=33,color=COLORS[0] if d["shift"] else COLORS[1],zorder=3)
    fig.text(.03,.067,"Clear checks release and retreat. Faces includes contact geometry failures. Finish uses all original gates.",fontsize=9)
    fig.text(.03,.032,"Each row shows a complete attempt. A clear retreat after a lost grip still leaves a failed task.",fontsize=9)
    save(fig,"widepair")


def report(g):
    rows,faces=results(g)
    passed=[r["case"] for r in rows if r["finish"]]
    assert passed==[6,7,8,9]
    assert all(q["retreat"] for q in rows)
    assert [r["case"] for r in rows if not r["geometry"]]==[2,3,4,5]
    assert all(not r["hold"] for r in rows[:2])
    assert all(r["hold"] and r["shift"] and r["carry"] for r in rows[6:12])
    assert all(r["alternate_flags"] for r in rows[10:])
    lines=["# F36x · one contact package on seven motions","",
        "Four of fourteen completed trials pass. All four stack",
        "flat sheets. No complete fold or loose spread clears",
        "the original gates. Every hand ends clear, including",
        "after failed pickups. These are two slide friction",
        "hypotheses per motion at one resolution. Do not read",
        "the fraction as a probability in a home.","",
        "![Where each motion failed](figures/widepair.svg)","",
        "## Hardware and setup","",
        "Each hand uses the 64 mm stepped contact strip projecting",
        "14 mm from the 104 mm heel. Both M1 drives have Early",
        "springs, nominal center pins, a 36 mm opening and a shared",
        "bus with two command slots. Both cloth and jaws respond",
        "to forces. Targets use known wrist motion and a 200 Hz",
        "feasibility check. The common profile passed the earlier",
        "[single-hand acquisition study](widecloth.md). Here the",
        "model uses two hands, an uninterrupted work surface and",
        "unconstrained sheet dynamics including self-contact at",
        "10 mm pitch, order-two pressure and 48 kHz. No slots,",
        "latches, folding panels, prepared tabs or pickup points.","",
        "Only the hard and slide endpoints isolate one change.",
        "Earlier [hand pairs](twohands.md) and center lifts used",
        "narrower ends and different transmission settings. The",
        "[motion table](widepair.csv) identifies their source IDs",
        "and outcomes. All earlier events stay in their own rows.",
        "No retries, interventions, visual policy or physical",
        "plate-and-cloth transfer. The full wrist cover mass is",
        "still under separate [load tests](plateguard.md).","",
        "## Contact results","",
        "| Case | Motion | Loss | Lift (mm) | Shift (mm) | Hold (%) | Carry (%) | Drive (mm/s) | Face events | Result |",
        "|---:|---|---|---:|---:|---:|---:|---:|---:|---|"]
    for q in rows:
        lines.append(f'| {q["case"]} | {q["motion"]} | {q["loss"]} | {q["lift_mm"]:.1f} | {q["shift_mm"]:.2f} | '
                     f'{q["hold_fraction"]*100:.1f} | {q["carry_fraction"]*100:.1f} | {q["peak_mm_s"]:.2f} | '
                     f'{q["faces"]} | {q["events"] or "Pass"} |')
    lines+=["","Lift displays the lower of the two maximum side heights",
        "through hold for the larger sheet. On a stack it is the",
        "minimum clearance of the entire lifted piece. Shift follows",
        "the original nearby material relative to each pair, taking",
        "the worse 90th percentile during lift. Hold and carry show",
        "the lower paired-force fraction. Carry also checks the",
        "longest missed interval. Drive is the larger of motor and",
        "slide speeds. The chart keeps release and withdrawal",
        "independent of any earlier loss. Faces checks geometry",
        "including triangle incursions. Finish includes every gate.","",
        "## Failure diagnosis","",
        "1. At 1 mm inset from the flat 240 × 320 mm hem, the",
        "   two sides make brief contact around 1.61 s. Neither",
        "   keeps opposing contact into the hold. Shift exceeds",
        "   85 mm with both wrists lifting away. F44a changes",
        "   support, width, friction and normal command before",
        "   another approach adjustment.",
        "2. Neither loose drop passes. Each has a rejected face",
        "   crossing and a lift-shift miss. In case 3 both grips",
        "   span the hold, but the weaker carry fraction falls",
        "   to about 53%. One case exceeds 40 mm/s. Keep",
        "   [contact limits and first crossings](widecontacts.csv)",
        "   even where final coverage looks good. The other",
        "   [powered cylinders](drumload.md) used a longer wait",
        "   and different contact sampling. F35i matches those.",
        "3. On the separated flat 160 × 280 mm pieces, the center",
        "   route ends 0.05–0.13 mm from target. Its lift shift",
        "   reaches 11.63 mm against a 12 mm limit. The leading",
        "   route reduces shift to about 3.16 mm at the cost of",
        "   13.48–13.49 mm final center error against 15 mm.",
        "   Overlap reaches 91.56% or more, sampled order is",
        "   100% and hand force on the receiving piece is zero.",
        "   These flat starts exclude separation and regrasp",
        "   of an existing fold. Check both margins at 5 mm.",
        "4. A center fold moves both halves by design, conflicting",
        "   with the original 45 mm stationary-half rule. Keep",
        "   that verdict. In the extra orientation-specific score,",
        "   the straight route still has 16.44 and 17.02 mm median",
        "   error against 15 and about 22 mm height against 20.",
        "   It holds the cloth. Test release drag and laydown.",
        "   The arc has additional shape errors.","",
        "## Reproduction","",
        "Use the [isolated GPU environment](../accelerated/README.md)",
        "and the exact replay line in each attempt. For example,","",
        "```bash",g["widepair"][0]["replay"],g["widepair"][6]["replay"],"```","",
        "With the original logs use `python -m scripts.paired_end`.",
        "The [registered finer inputs](../scenes/widefine.json)",
        "change spacing and integration rate together. Preserve",
        "all 14, including losses and shape failures.","",
        *device_report(g["widepair"]),*sources(g)]
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    with Budget().reserve(9_000_000):
        data=groups(INPUTS)
        for key,table in zip(TABLES,results(data),strict=True):
            write_table(E/(key+".csv"),table)
        plot(data)
        (E/"widepair.md").write_text(report(data))
