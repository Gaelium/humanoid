"""G3b–d. Score actual grasp, numerical effects and separation on the mobile robot."""
import numpy as np

from robot.ledger import records
from robot.storage import Budget
from robot.run import exact_case
from scripts.cloth_report import E,NUMERICAL,write_table,style,plt,save,sources,device_report,perf
from scripts.floor_report import data
from scripts import coupled_views

SINGLE="socklink sockpair socklocal sockclock sockround towelink towelfine towelband towelmate"
MOVIES="joinfilm joinmesh tipmesh loosefilm"
PILE="pilelift pileband"
NATIVE="flexplane"
EXTRA="flexpickup flexresume"
INPUTS=" ".join((SINGLE,MOVIES,PILE,NATIVE))
FAULTS=NUMERICAL|{"iteration_cap","activation","coupling_step","work_residual","outside_model","penetration","self_overflow"}
ACTUAL=("time_s bite held carry peak_mm hold_mm raised slip_mm peak_contact_N lower_N lower_peak_N "
        "lower_lift_mm lower_drag_mm retreat_mm tail_N end_gap_mm settle_m_s peak_strain indent_mm "
        "airborne_min_mm min_z_mm wheel_mm wheel_slip_mm tip_mm reach_min_mm dock_mm duty_ratio "
        "wrist_N wrist_Nm initial_slide_mm peak_iterations reference_speed_ratio").split()
SHELL=("peak_finger_N peak_finger_Nm pressure_kPa jaw_indent_mm power_gap_uW mass_g step_mm step_rad "
       "plane_indent_mm vf_indent_mm ee_indent_mm max_normalized_indent vf_max ee_max").split()


def groups(names):
    return {k:sorted(data(k),key=lambda r:r["case"]) for k in names.split()}


def identity(r):
    c=exact_case(r)
    gpu=c["model"]=="hybrid_pick"
    assert c["mode"]==r["mode"]=="M" and r["retries"]==r["interventions"]==0
    if gpu:
        assert c["device"]=="cuda:0" and c["self_collision"] and c["inspect_faces"]
        assert c["order"]==2 and c["refit"]==10 and c["accumulation"]=="fixed"
        assert round(c["substeps"]/c["dt"])==240000
    return dict(task=c["task"],tip="R2" if c["short_end"] else "R8",solver="coupled" if gpu else "flex",
                pitch_mm=c.get("focus_mm",c["pitch"]*1000),exchange_hz=round(1./c.get("dt",.00025)))


def observed(r):
    m=r["metrics"]
    info=identity(r)
    hybrid=info["solver"]=="coupled"
    clock=info["exchange_hz"]
    assert m["executed"]
    faults=FAULTS.intersection(r["events"])
    s=m.get("shell",{})
    if hybrid:
        if not faults:
            assert m["airborne_min_mm"]>=5 and s["step_mm"]<=.5 and s["step_rad"]<=.01
            assert s["power_gap_uW"]<=.1 and m["peak_strain"]<=.25
            assert abs(m["steps"]/240000.-(m["time_s"]-m["activation_s"]))<1.e-6
            if info["task"]=="pile":
                assert [a["kind"] for a in m["layers"]]==["towel","cloth","sock"]
                assert abs(s["mass_g"]-86)<.001
                assert len(m["sheet_sha256"])==3 and s["max_normalized_indent"]<=.5
        assert r["performance"]["cuda_interval_ms"]>0.
    else:
        assert "shell" not in m and r["initial"]["model"]=="laundry_contact"
        assert ("iteration_cap" in r["events"])==(m["peak_iterations"]>=m["max_iterations"])
        p=r["performance"]
        assert abs(p["wall_s"]*p["sim_s_per_s"]-m["time_s"])<.01
        assert abs(p["steps_s"]/clock-p["sim_s_per_s"])<.00001
    if not r["events"]:
        assert m["hold_mm"]>=40 and m["raised"]>=.05 and m["slip_mm"]<=12
        assert min(m[k] for k in ("bite","held","carry"))>=.9
        assert m["lower_lift_mm"]<8 and m["lower_drag_mm"]<10 and m["lower_N"]<.05
        assert m["retreat_mm"]>=40 and m["tail_N"]<=.001 and m["end_gap_mm"]>=30
    restart=r["performance"].get("checkpoint",{})
    rewind=restart.get("replayed_rigid_steps",0) if hybrid else restart.get("steps",0)
    played=m.get("time_s",0)-rewind/clock
    if hybrid and not faults:
        # Solver steps per second and host exchange rates refer to different clocks.
        p=r["performance"]
        steps=m["steps"]-rewind*exact_case(r)["substeps"]
        assert abs(steps/p["wall_s"]-p["steps_s"])<.1
        assert abs(played/p["wall_s"]-p["sim_s_per_s"])<.00001
    return dict(run=r["id"],**info,pass_record=int(not r["events"]),numerical=int(bool(faults)),
                flags=" ".join(r["events"]),pair=" ".join(m.get("interference") or ()),
                vertices=sum(m.get("vertices",[])),article_vertices=" ".join(map(str,m.get("vertices",[]))),
                **{k:m.get(k) for k in ACTUAL},**{k:s.get(k) for k in SHELL},
                mesh=m.get("mesh_sha256"),room=m["room_sha256"],final=m.get("final_sha256"),
                rigid_steps=round(m["time_s"]*clock),solver_steps=m.get("steps"),restored_steps=rewind,
                restarted_from=restart.get("source"),
                prior_wall_s=restart.get("prior_s"),loaded_state=restart.get("sha256"),
                **perf(r),host_peak_mib=round(r["worker_peak_kib"]/1024.,2),replay=r["replay"])


def compare(a,b):
    assert a["task"]==b["task"] and a["tip"]==b["tip"] and a["room"]==b["room"]
    change="exchange" if a["pitch_mm"]==b["pitch_mm"] else "mesh"
    numerical=bool(a["numerical"] or b["numerical"])
    matched=a["pass_record"]==b["pass_record"]
    def delta(k,scale=1.):
        if a[k] is None or b[k] is None:
            return None
        return scale*(b[k]-a[k])
    def percent(k):
        return delta(k,100./a[k]) if a[k] else None
    dh,ds,df=delta("hold_mm"),delta("slip_mm"),delta("raised",100.)
    dn,dr=percent("peak_contact_N"),percent("peak_finger_N")
    same=not numerical and matched and abs(dh)<=5 and abs(ds)<=5 and abs(df)<=5
    return dict(task=a["task"],tip=a["tip"],compare=change,first=a["run"],second=b["run"],
                same_decision=int(matched),numerical=int(numerical),hold_delta_mm=dh,slip_delta_mm=ds,
                raised_delta_pp=df,within_pickup_bounds=int(same),
                sampled_delta_pct=dn,resultant_delta_pct=dr,
                both_forces_within_ten=int(not numerical and all(x is not None and abs(x)<=10 for x in (dn,dr))))


def results(g):
    rows=[observed(r) for k,z in g.items() if k not in MOVIES.split()+["pileview","flexpickup"] for r in z]
    keys={(r["task"],r["tip"],r["pitch_mm"],r["exchange_hz"]):r for r in rows if r["solver"]=="coupled"}
    assert len(keys)==sum(r["solver"]=="coupled" for r in rows)
    pairs=[]
    for task in ("sock","towel","pile"):
        for tip in ("R8","R2"):
            a,b=[keys[task,tip,h,4000] for h in (4,2)]
            pairs.append(compare(a,b))
            if task=="sock":
                pairs.append(compare(b,keys[task,tip,2,8000]))
    for task in ("sock","towel","pile"):
        assert len({r["room"] for r in rows if r["task"]==task})==1
    return sorted(rows,key=lambda r:(r["task"],r["tip"],-r["pitch_mm"],r["exchange_hz"])),pairs


def panel(rows):
    style()
    fig=plt.figure(figsize=(12.6,8.4))
    fig.text(.056,.925,"Which grasps survive a change in the cloth model?",weight="bold",size=18)
    fig.text(.057,.873,"Free edges   /   Mobile arm dynamics   /   Known initial pose   /   No garment fixtures",size=11.7)
    cases=[(k,h) for k in ("sock","towel","pile") for h in ("R8","R2")]
    colors=("#8799a8","#1b648a","#068573","#a54721")
    cats=("25 mm native flex","4 mm shell","2 mm local shell","2 mm local, 8 kHz exchange")
    for i,(key,title,gate,scale,upper) in enumerate((("hold_mm","Sustained lift (mm)",40,1,85),
                                       ("raised","Raised area (%)",5,100,39),
                                       ("slip_mm","Patch drift (mm)",12,1,76))):
        ax=fig.add_axes((.15+i*.286,.24,.236,.49))
        ax.set_title(title,size=12,pad=15)
        ax.set(yticks=np.arange(len(cases)),ylim=(5.55,-.55),xlim=(-.033*upper,upper))
        ax.set_yticklabels([{"sock":"Floor sock","towel":"Towel","pile":"Mixed pile"}[k]+"   "+v
                            for k,v in cases] if i==0 else [])
        ax.tick_params(axis="y",length=0,pad=9)
        ax.spines["left"].set_visible(False)
        ax.grid(axis="x",lw=.7,c="#dce3e7")
        ax.set_axisbelow(True)
        ax.axvline(gate,ls="--",color="#892c40",lw=1.3)
        for y in (1.5,3.5):
            ax.axhline(y,color="#acb9c0",lw=.9)
        for r in rows:
            j=0 if r["solver"]=="flex" else 1 if r["pitch_mm"]==4 else 2 if r["exchange_hz"]==4000 else 3
            y=cases.index((r["task"],r["tip"]))+(j-1.5)*.19
            if r[key] is not None:
                ax.plot(scale*r[key],y,marker="s" if r["numerical"] else "o" if r["pass_record"] else "X",
                        color=colors[j],ms=7.6,ls="none")
    for x,c,t in zip((.058,.277,.467,.697),colors,cats):
        fig.text(x,.145,"●  "+t,weight="bold",color=c,size=10.7)
    fig.text(.058,.089,"Circles pass the complete pickup test. Crosses fail. Dashed lines mark the lift, area and drift limits. Unrun variants have no mark.",size=10.5)
    fig.text(.058,.044,"A floor sock here is a single tapered sheet. A failed grip can leave the fabric on the support while the hand moves through the full lift.",size=10.1)
    save(fig,"coupled")


def report(g,rows,pairs,clips):
    def display(v,n=2):
        return "—" if v is None else f"{v:.{n}f}"
    def get(k,h,p,e=4000):
        return next(r for r in rows if r["task"]==k and r["tip"]==h and r["pitch_mm"]==p and r["exchange_hz"]==e)
    single=[r for r in rows if r["solver"]=="coupled" and r["task"]!="pile"]
    stack=[r for r in rows if r["solver"]=="coupled" and r["task"]=="pile"]
    native=[r for r in rows if r["solver"]=="flex"]
    assert len(single)==10 and len(stack)==4
    native_pile=[r for r in native if r["task"]=="pile"]
    assert sum(r["pass_record"] for r in single)==9
    r2=get("towel","R2",4)
    refined=get("towel","R2",2)
    assert not r2["pass_record"] and refined["pass_record"]
    sent=["# Ordinary-surface pickup with simulated two-way contact","",
          f"**{sum(r['pass_record'] for r in single)}/10 single-sheet and "
          f"{sum(r['pass_record'] for r in stack)}/4 three-layer pickups on the coupled model.** "
          f"The corrected native model passed {sum(r['pass_record'] for r in native)}/{len(native)}. "
          "These are model, end and integration variants on three nominal starts. "
          "They are unsuitable for estimating household reliability.","",
          "The simulated arms can lift a free edge from a single flat article.",
          "The decision depends on the model. The narrow end on the towel",
          "changes from failure to pass when the contact region is refined.",
          "Do not select a jaw or size its motor from these runs.","",
          "G3b–d use a complete outboard robot with wheel, arm, wrist and",
          "hand dynamics, finite actuator force and an unmodified floor or table.",
          "Each M request starts with empty hands and a known target. The G8",
          "camera is absent. R8 is the rounded end. R2 has a smaller working",
          "radius. Both hands work on the towel. One works on a solid flat",
          "tapered approximation to a collapsed sock. The laws below are",
          "uncalibrated. Neither model represents a hollow sock, seams or pile yarn.",
          "No trajectory attaches the cloth to a finger.","",
          "![Movement, retention and release](figures/coupled.svg)","",
          "## Scored simulation attempts by model","",
          "Lift is the minimum over 350 ms of the highest point of the article.",
          "The area column gives the minimum mass-weighted fraction at least",
          "25 mm up. Require 40 mm lift, 5% area, 90% bilateral loading in",
          "each interval, ≤12 mm tracked patch drift, release, settling and",
          "40 mm withdrawal. In a failed pickup the drift metric can be nearly",
          "the whole hand stroke. In that case drift measures a missed grasp.",
          "Raised edges do not establish transport or a useful fold.","",
          "| Attempt | Item | End | Pitch, mm | Rigid kHz | Vertices | Peak / hold, mm | Area, % | Drift, mm | Contact, N | Result |",
          "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    for r in rows:
        label="pass" if r["pass_record"] else r["flags"].replace(" ",", ")
        sent.append(f"| `{r['run']}` | {r['task']} | {r['tip']} | {r['pitch_mm']:g} | "
                    f"{r['exchange_hz']//1000} | {r['vertices']:,} | {display(r['peak_mm'])} / {display(r['hold_mm'])} | "
                    f"{display(None if r['raised'] is None else 100*r['raised'],1)} | {display(r['slip_mm'])} | "
                    f"{display(r['peak_contact_N'],3)} | {label} |")
    sent.extend(["","## Which conclusions survive the numerical checks?","",
         "Mesh rows change nominal contact spacing from 4 to 2 mm at the",
         "same 4 kHz exchange rate. Exchange rows hold 2 mm local spacing",
         "and halve the rigid step from 250 to 125 µs. The full pattern retains",
         "a 4 mm background. Values are second minus first. Require the same",
         "decision and changes ≤5 mm in height and drift and ≤5 percentage",
         "points in area. Matching losses do not qualify a working pickup.","",
         "| Item | End | Change | Δ hold, mm | Δ drift, mm | Δ area, pp | Same decision | Within bounds | Δ normal, % | Δ resultant, % |",
         "|---|---|---|---:|---:|---:|---|---|---:|---:|"])
    for z in pairs:
        sent.append(f"| {z['task']} | {z['tip']} | {z['compare']} | {display(z['hold_delta_mm'],3)} | "
                    f"{display(z['slip_delta_mm'],3)} | {display(z['raised_delta_pp'],3)} | "
                    f"{'yes' if z['same_decision'] else 'no'} | {'yes' if z['within_pickup_bounds'] else 'no'} | "
                    f"{display(z['sampled_delta_pct'],1)} | {display(z['resultant_delta_pct'],1)} |")
    sent.extend(["","The normal column is a single-finger normal sum at the 200 Hz",
         "observation. The resultant uses the norm of averaged force vectors",
         "over every exchange. Opposing normals can cancel in the vector sum.",
         "Use neither as a true high-frequency peak. Reject load sizing from",
         "comparisons changing either peak by more than 10%. The R2 towel",
         f"drift changes from {r2['slip_mm']:.3f} to {refined['slip_mm']:.3f} mm.",
         "The two sock time-step controls agree in pickup decision and drift,",
         "but the contact resolution still matters. The two checks probe",
         "different errors. No mesh-independent grip is established.","",
         f"Across the {len(pairs)} pairs, {sum(q['within_pickup_bounds'] for q in pairs)} "
         "meet the pickup agreement rule and "
         f"{sum(q['both_forces_within_ten'] for q in pairs)} keep both load changes within 10%. "
         "The two pile comparisons agree on failing to acquire. They cannot establish "
         "agreement on force during a successful lift.","",
         "## Three independently moving articles","",
         "The stack places a flat 25.8 g sock over a skewed 21.5 g cloth",
         "and a 38.7 g towel. Record jaw loads on each side of the top versus",
         "the two other articles. A lower article moving up by 8 mm or its",
         "center moving 10 mm on the table invalidates singulation. A force",
         "of 0.05 N on the other layers during hold also disqualifies it.","",
         "| End | Local mm | Top peak, N | Lower peak, N | Lower rise, mm | Lower drag, mm | Raised area, % |",
         "|---|---:|---:|---:|---:|---:|---:|"])
    for r in stack:
        sent.append(f"| {r['tip']} | {r['pitch_mm']:g} | {display(r['peak_contact_N'],4)} | "
                    f"{display(r['lower_peak_N'],4)} | {display(r['lower_lift_mm'],4)} | "
                    f"{display(r['lower_drag_mm'],5)} | {display(100*r['raised'] if r['raised'] is not None else None,2)} |")
    sent+=["",f"The coupled robot passed {sum(v['pass_record'] for v in stack)}/4 stack requests. "
            f"There were {sum(v['numerical'] for v in stack)} numerical flags.",
            "At both resolutions neither profile acquired the sock. The opposing pads met.",
            "Measured top loads at the observation times were below 0.05 N.",
            "Leaving the other layers alone is insufficient. The nominal 0.85 mm",
            "descent below the initial pattern surface is comparable to the",
            "0.60 mm sum of the initial layer separations before settling.",
            "Test whether closed-loop surface finding would change first contact",
            "before selecting another end. Verify on a passive fixture since",
            "contact height and material thickness have not been measured.","",
            "## Numerical scope and runtime","",
            "The 25 mm control uses native MuJoCo 3.3.7 flex and two tangential",
            "directions. The finer model uses a MuJoCo 4.1.0 rigid system with",
            "240,000 Warp shell updates per simulated second after activation,",
            "second-order area quadrature, self-contact and reaction force",
            "and moment fed back to the wrist at every rigid step. Only the plane",
            "and active fingers exchange forces with the sheet. The arms start",
            "at reset. The shell activates 160 ms before the final descent.",
            "Compare the two systems as different models. Cell pitch, constitutive",
            "law, physics stack and integration all change together.",""]
    if native_pile:
        sent+=["The corrected 25 mm native controls also missed both pile pickups.",
               "The two native pile integrators completed 71,720 rigid steps each.",
               "The first disallowed pair was pad against pad in both trials. Neither",
               "raised any top area 25 mm. Agreement on these failures does not",
               "validate either solver. The table below includes the resumed cases",
               "in outcome counts and omits them from speed ranges.",""]
    if "flexpickup" in g:
        sent+=["The original four single-item `flexpickup` records retained mixed",
               "torsional contact dimensions, with unresolved replication differences.",
               "Their records are preserved below but excluded from the geometry",
               "comparison. The three-layer `flexresume` successor keeps their",
               "indices and runs just the remaining two starts.",""]
    sent+=["| Solver | Cases scored | Successful | Wall seconds, min–max | Sim s per wall s, min–max |",
           "|---|---:|---:|---:|---:|"]
    for title,items in (("Native flex",native),("Coupled single",single),("Coupled pile",stack)):
        q=[v for v in items if not v["restored_steps"]]
        def span(k,p):
            return "—" if not q else display(min(r[k] for r in q),p)+"–"+display(max(r[k] for r in q),p)
        sent.append(f"| {title} | {len(items)} | {sum(r['pass_record'] for r in items)} | "
                    f"{span('wall_s',1)} | {span('sim_s_per_s',4)} |")
    sent+=["","Wall-time ranges exclude resumed runs. A resumed shell process",
         "includes restoring the rigid path and omits earlier computation.",
         "The native wall total includes saved time from prior segments.",
         "See the [full table](coupled.csv) for replay IDs, solver clocks, resume",
         "points, minimum wheel and support margins, jaw indentation, power",
         "error, peak contact, memory and sampled device measurements. A native",
         "step and a shell step cover very different durations. See the",
         "[paired changes](coupled_pairs.csv) and [material controls](earlier.md).",""]
    gpu=[r for k in (SINGLE+" "+PILE).split() for r in g[k]]
    sent.extend(device_report(gpu))
    sent+=["## Independent recordings","",
           "Physics re-executions with capture enabled are checked against each",
           "source event, asset and score. No recording increases the trial count.",
           "The mesh is a rendered midsurface. [Video index](contactfilm.json).","",
           "| Original | Source | View | Frames | Result |",
           "|---|---|---|---:|---|"]
    for q in clips:
        sent.append(f"| `{q['id']}` | `{q['source']}` | {q['task']} {q['tip']} | {q['frames']} | {q['outcome']} |")
    sent+=["","Regenerate with `python -m scripts.coupled_report`. For an individual",
           "run, use its recorded command in the full table. A camera view is",
           "never used to waive a dynamics, numerical or grip failure.","",
           "The source ledger below also includes four superseded single-item",
           "decisions, the six film repeats and all interrupted attempts.",
           "The 20 primary contact comparisons above exclude those rows.","",*sources(g)]
    return "\n".join(sent)+"\n"


def names():
    names=INPUTS
    if any(records(batch="flexresume")):
        names+=" "+EXTRA
    if any(records(batch="pileview")):
        names+=" pileview"
    return names


if __name__=="__main__":
    with Budget().reserve(40_000_000):
        g=groups(names())
        clips=coupled_views.inspect(stack="pileview" in g)
        rows,pairs=results(g)
        write_table(E/"coupled.csv",rows)
        write_table(E/"coupled_pairs.csv",pairs)
        panel(rows)
        (E/"coupled.md").write_text(report(g,rows,pairs,clips))
