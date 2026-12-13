"""F36i. No aggregation across tasks, preparation, hands, or motors."""
import numpy as np
from robot import fold_path,spread,stack
from robot.fingers import tips
from robot.rack import RATED,TRAVEL,TARGET
from robot.storage import Budget
from scripts import two_drives
from scripts.face_bounds import bounds
from scripts.cloth_report import E,groups,style,plt,COLORS,save,perf,device_report,sources,write_table
from scripts.drive_sample import high,low

INPUTS="twohands"
TASKS=("Half fold","Loose A","Loose B","Stack center","Stack edge")
DRIVES=("Guide","M1","M6")
LIMITS=dict(speed_mm_s=1000*TARGET,slider_mm_s=1000*TARGET,rms_Nm=RATED,curve=1.,
            max_mm=1000*TRAVEL,deflection_mm=3.,peak_N=36.,outside=0.,float_mm=3.)


def reference(c):
    if c["task"]=="half":
        return fold_path.check(c)
    if c["task"]=="spread":
        return spread.check(c)
    assert c["task"]=="stack"
    return fold_path.check_path(c,stack.trajectory(c,.005),.005)


def observe(r):
    c,m=r["initial"],r["metrics"]
    ref=m["reference"]
    assert ref["feasible"] and min(ref["joint_margin"])>0. and max(ref["speed_ratios"])<=1.
    assert m["trace_samples"]>1 and len(m["state_sha256"])==64
    assert len(m["peak_pair_mm_s"])==2
    drives=m.get("jaw_drive",[])
    assert len(drives)==(2 if "series" in c else 0)
    parts=bounds(r)
    assert len(parts)==4
    hits=[d for d in parts if d["faces"]]
    row=dict(id=r["id"],case=r["case"],task=c["task"],width=round(1000*c["opening"]),
             motor=c.get("series",{}).get("plant","guide").upper(),seed=c["seed"],
             spring=c.get("series",{}).get("spring"),mode=r["mode"],
             khz=round(.001/c["dt"]),order=c["order"],nx=c["mesh"][0],ny=c["mesh"][1],
             lift_mm=np.min(m["hold_min_mm"]),hold=min(m["hold_fraction"]),
             carry=min(m["carry_fraction"]),patch_min=min(m["patch_size"]),
             slide_mm=max(m["tracking_mm"]),slide_peak_mm_s=max(m["peak_pair_mm_s"]),
             flags=" ".join(r["events"]),passed=r["outcome"]=="pass",retries=r["retries"],
             interventions=r["interventions"],hand_mm=ref["hand_clearance_mm"],
             reach_mm=ref["reach_mm"],joint_fraction=max(ref["speed_ratios"]),
             closure_mm_s=ref["closure_m_s"]*1000,down_mm_s=ref["down_m_s"]*1000,
             initial_area=m.get("drop",{}).get("coverage"),face_hits=sum(h["faces"] for h in hits),
             first_face_ms=min((d["cross_ms"] for d in hits),default=None),
             first_pressure_ms=min((d["pressure_ms"] for d in parts if d["pressure_ms"] is not None),default=None),
             **perf(r))
    for k in ("first_all_s","last_touch_s","end_force_N","retreat_mm","duration_s","slide_mass_g",
              "peak_jaw_N","peak_down_N","peak_torque_Nm","pressure_kPa","peak_point_N","travel_mm",
              "trace_samples","state_sha256","strain","jaw_indent_mm","height_mm","hem_span_mm",
              "far_span_mm","projection","gain_pp","fold_mm","p90_mm","hem_mm","stationary_mm",
              "across","above","useful_alignment","center_mm","lower_area","upper_area",
              "ordered","overlap","iou","lower_rise_mm","lower_drift_mm","lower_force_N","raster"):
        row[k]=m.get(k)
    for j in range(2):
        label="hand"+str(j+1)+"_"
        for key in ("peak_pair_mm_s","jaw_peak_ms","excess_ms","tracking_mm","hold_fraction",
                    "carry_fraction","longest_gap_ms","carry_motion_mm","patch_size"):
            row[label+key]=m.get(key,[None,None])[j]
        for key in (*LIMITS,"peak_Nm","work_J","limited_ms","command_error_mm"):
            row[label+key]=drives[j][key] if drives else None
    row["gap1600_mm"]=None
    if m.get("sections"):
        section=m["sections"][0]
        assert section["t"]==1.6
        p=section["tips_mm"]
        row["gap1600_mm"]=round(p[1][0]-p[0][0]-1000*sum(a.support[0] for a in tips(c)),2)
    return row,parts


def results(g):
    rows=[]
    contacts=[]
    cache={}
    for r,c in zip(g["twohands"],two_drives.cases(),strict=True):
        assert r["initial"]==c
        m=r["metrics"]
        key=c["matched_case"],c["opening"]
        if key not in cache:
            cache[key]=reference(c)
        for name,val in cache[key].items():
            np.testing.assert_allclose(m["reference"][name],val,rtol=0.,atol=1.e-6)
        row,parts=observe(r)
        contacts.extend(parts)
        assert not r["interventions"] and not r["retries"] and r["mode"]=="M"
        assert row["face_hits"]==0 and row["first_pressure_ms"] is None
        assert ("dwell" in r["events"])==(row["hold"]<.9)
        miss=max(m["longest_gap_ms"])
        assert bool({"lost_fold","lost_grasp"}.intersection(r["events"]))==(row["carry"]<.9 or miss>=60.)
        assert ("slide" in r["events"])==(not row["patch_min"] or row["slide_mm"]>12.)
        assert ("jaw_speed" in r["events"])==(row["slide_peak_mm_s"]>40.)
        assert row["end_force_N"]<=.001 and row["retreat_mm"]>=80.
        for j,item in enumerate(m.get("jaw_drive",[])):
            assert abs(item["slider_mm_s"]-m["peak_pair_mm_s"][j])<5.e-6
            assert all(item[k]<=v for k,v in LIMITS.items())
        label=TASKS[two_drives.PICKS.index(c["matched_case"])]
        row.update(path=label)
        rows.append(row)
    assert len(rows)==30 and len(contacts)==120
    return rows,contacts


def plot(g):
    from matplotlib.patches import Rectangle
    rows,_=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.6,6.4),gridspec_kw=dict(width_ratios=[1.,1.07]))
    fig.subplots_adjust(left=.112,right=.982,bottom=.219,top=.755,wspace=.17)
    fig.text(.028,.926,"With powered fingers, a center grip stacks the cloth at both openings",
             fontsize=15.7,weight="bold")
    fig.text(.028,.854,"Ordinary surface    /    guided wrists    /    10 mm cloth mesh    /    36 or 22 mm open jaws    /    two carrier and drive designs",
             fontsize=10,color="#455d6b")
    colors={"Pass":"#16695d","Speed":"#825429","Lift":"#9d3d26","Dwell":"#924861","Carry":"#514390"}
    for j,r in enumerate(rows):
        x,y=j%6,j//6
        flags=r["flags"].split()
        label=("Pass" if r["passed"] else "Speed" if "jaw_speed" in flags else
               "Lift" if "lift" in flags else "Dwell" if "dwell" in flags else "Carry")
        a.add_patch(Rectangle((x-.476,y-.471),.952,.942,facecolor=colors[label]))
        a.text(x,y,label,color="white",ha="center",va="center",fontsize=8.7,weight="bold")
        b.add_patch(Rectangle((x-.477,y-.471),.954,.942,facecolor="#e6f1ee" if r["carry"]>=.90 else "#f7e9e5"))
        b.text(x,y-.16,f'{100*r["carry"]:.0f}%',color="#1a4f4b" if r["carry"]>=.90 else "#933326",
               ha="center",va="center",weight="bold",fontsize=9.2)
        b.text(x,y+.19,f'{r["slide_peak_mm_s"]:.1f}',ha="center",va="center",fontsize=8.8,
               color="#a54525" if "jaw_speed" in flags else "#335364")
    for ax in (a,b):
        ax.set(xticks=range(6),xticklabels=list(DRIVES)*2,xlim=(-.51,5.51),ylim=(4.52,-.51),
               yticks=range(5),yticklabels=TASKS if ax==a else [""]*5)
        ax.grid(False)
        ax.tick_params(length=0,pad=5,labelsize=9.)
        ax.axvline(2.5,color="#596a73",lw=1.)
        for j,w in enumerate((36,22)):
            ax.text(.25+.5*j,-.14,f"{w} mm opening",transform=ax.transAxes,ha="center",
                    fontsize=9.,color="#455d6b")
    a.set_title("A    Result and one limiting gate",loc="left",fontsize=11.)
    b.set_title("B    Weaker carry fraction and peak speed (mm/s)",loc="left",fontsize=11.)
    fig.text(.036,.042,"Carry requires both fingers of each hand at 0.05 N or more. Minimum fraction is 90%. The speed ceiling is 40 mm/s. All flags remain in the table.",
             fontsize=9.,color="#455d6b")
    save(fig,"twohands")


def report(g):
    z,_=results(g)
    driven=[r for r in z if r["motor"]!="GUIDE"]
    assert [r["case"] for r in z if r["passed"]]==[0,19,20,21,22,23,25,26]
    lines=["# F36i · two hands on bare cloth","",
        "![Fold, loose starts and stack paths](figures/twohands.svg)","",
        "Both motor models can stack the two flat pieces from center grips",
        "at either opening in this model. Neither completes the half fold",
        "or spreading on either loose drop. These are separate motions,",
        "not consecutive stages of a full laundry routine.","",
        "## Equal wrist commands, different closure","",
        "The reference uses two arms with 155 mm palms and the same stepped",
        "44 mm ends on an uninterrupted horizontal surface. No grasp joint,",
        "pinning, prepared edge or slot is used. Each slide has 116.33 g",
        "moving mass. The direct guide has 40 g reflected inertia. The",
        "powered cases add a 120 g floating carrier per hand, one sampled",
        "drive with the Staged spring per pair, and the common rack",
        "constraint. These changes are coupled. The comparison cannot",
        "attribute a difference to any one of them.","",
        "All 30 commands pass the repeated 200 Hz inverse kinematics check.",
        f'Minimum reach margin is {low(z,"reach_mm"):.2f} mm and reference clearance',
        f'between finger sets is at least {low(z,"hand_mm"):.1f} mm. Peak joint speed is',
        f'{100*high(z,"joint_fraction"):.1f}% of its limit. The wrists are guided. This omits',
        "wrist tracking error and a moving housing clearance test. Contact",
        "uses Warp at 48 kHz, second-order sampling, 10 mm mesh, friction",
        "0.78 at the fingers and 0.35 at the table. The cloth is a proxy.",
        "The [physical reference](startup.md) leaves material uncertainty.","",
        "| Motion | Guide | M1 | M6 | What mattered |",
        "|---|---:|---:|---:|---|",
        "| Flat half fold | 1/2 | 0/2 | 0/2 | Only 36 mm on the direct guide |",
        "| Loose A | 0/2 | 0/2 | 0/2 | One M1 carry loss after a two-hand lift |",
        "| Loose B | 0/2 | 0/2 | 0/2 | The other hand misses on the wider opening |",
        "| Two flat pieces, center | 1/2 | 2/2 | 2/2 | Guide exceeds the speed gate at 36 mm |",
        "| Two flat pieces, leading edge | 0/2 | 1/2 | 1/2 | Both powered grips need 36 mm here |","",
        "### Half fold on 240 × 320 mm","",
        "At 1.60 s in the 36 mm starts, the second hand still has",
        f'{z[1]["gap1600_mm"]:.2f} mm (M1) or {z[2]["gap1600_mm"]:.2f} mm (M6) between the faces.',
        f'The direct guide shows {z[0]["gap1600_mm"]:.2f} mm. These are rounded section',
        "samples. All four fingers first reach 0.05 N simultaneously at",
        f'{z[0]["first_all_s"]:.3f}, {z[1]["first_all_s"]:.3f} and {z[2]["first_all_s"]:.3f} s for guide, M1 and M6.',
        "By the 3.05–3.35 s hold the powered hands have no sustained",
        "bilateral contact. Their median folded registration errors are",
        f'{z[1]["fold_mm"]:.2f} and {z[2]["fold_mm"]:.2f} mm. The guide at 36 mm has',
        f'{z[0]["fold_mm"]:.2f} mm median, {z[0]["p90_mm"]:.2f} mm at the 90th percentile',
        f'and {z[0]["stationary_mm"]:.2f} mm median shift of the far half. Test closing',
        "dynamics before changing scene estimation. Also test lifting",
        "from the middle with an explicit change of fold orientation.","",
        "### Two loose drops","",
        "Case 7 lifts on both sides. At least 0.05 N on both fingers is",
        f'maintained for only {100*z[7]["carry"]:.1f}% of carry on the first hand.',
        f'Lift drift is {z[7]["slide_mm"]:.2f} mm against 12 mm. The tracked patch',
        f'moves {z[7]["hand1_carry_motion_mm"]:.1f} mm relative to this hand during carry.',
        f'Final projected coverage of {100*z[7]["projection"]:.2f}% would hide both failures.',
        "Reversing the drop changes which side loses the fold. No 22 mm",
        "start maintains its grip on either side in the hold.","",
        "### Two loose 160 × 280 mm rectangles","",
        "The stack starts with the pieces separated on the table. It tests",
        "lifting one and setting it on top of the other. There is no disentangling",
        "or selection from a pile. Each grip has to clear the original contact,",
        "slip, release, receiver displacement, alignment and coverage gates.","",
        "| Case | Path | Opening (mm) | Drive | Peak (mm/s) | Slide (mm) | Center (mm) | p90 (mm) | IoU | Ordered | Flags |",
        "|---|---|---:|---|---:|---:|---:|---:|---:|---:|---|"]
    for r in z[18:]:
        lines.append(f'| {r["case"]} | {r["path"]} | {r["width"]} | {r["motor"]} | '+
            " | ".join(f'{r[k]:.4f}' for k in ("slide_peak_mm_s","slide_mm","center_mm","p90_mm","iou","ordered"))+
            f' | {r["flags"] or "pass"} |')
    lines+=["","IoU is projected intersection over union. Ordered is the fraction",
        "of overlap where the underside of the carried piece is at least",
        "1.5 mm above the receiver. At the edge the two powered successes",
        "leave little room to the 15 mm center tolerance. Start mesh and",
        "clock refinement with the center pair at 36 mm, including actual",
        "serial timing and the alternative Early spring.","",
        "### What remains open","",
        "All four geometric observers are clear on all 30 runs. The final",
        f'half-second load is at most {high(z,"end_force_N"):.4f} N, with at least {low(z,"retreat_mm"):.1f} mm',
        "clearance. A release with no prior grip earns no pickup credit.",
        "All 40 powered hand records meet the drive limits. Maxima include",
        f'{max(high(driven,"hand1_speed_mm_s"),high(driven,"hand2_speed_mm_s")):.2f} mm/s shaft, '+
        f'{high(driven,"slide_peak_mm_s"):.2f} mm/s slide and '+
        f'{max(high(driven,"hand1_peak_N"),high(driven,"hand2_peak_N")):.2f} N spring.',
        "No retries or interventions. These results say little about seams,",
        "large towels, wrinkled edges, wet dishes or operation on carpet.","",
        "[All attempts](twohands.csv) and [120 contact checks](twohands_faces.csv)",
        "preserve flags, individual hand measurements and first geometry events.",
        "Regenerate with `python -m scripts.hands_report`.","",
        *device_report(g["twohands"]),*sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        rows,contacts=results(g)
        write_table(E/"twohands.csv",rows)
        write_table(E/"twohands_faces.csv",contacts)
        style()
        plot(g)
        (E/"twohands.md").write_text(report(g))
