"""One machine, with the same observed room pairs and task requirements."""
from collections import Counter
import numpy as np

from scripts.cloth_report import E,groups,sources,style,save,plt,write_table
from scripts.home_report import label
from scripts.entry_report import detail
from robot.home_domain import CELLS
from robot.home_layout import FULL
from robot.storage import Budget

INPUTS=("shortstow shortrooms homeclear roomclear homecarrier roomcarrier homeforce roomforce "
        "twinhome twinrooms twincontrol twintray twinfilm")
RIGID=INPUTS.split()[:-2]
LENGTHS=(30,60,12,24,10,20,4,8,30,60,60)
TABLES=("twin","kitchen_actions")


def row(r):
    c,m=r["initial"],r["metrics"]
    chosen=m["stops"][m.get("selected",-1)] if m["executed"] else {}
    z=detail(r)
    eligibility=z["screened"] if z["screened"] is not None else z["passed"]
    return dict(**z,accepted=eligibility,approach=chosen.get("path"),
                azimuth=chosen.get("azimuth"),steep=chosen.get("steep"),upward=int(c.get("upward",False)),
                force_rule=int(c.get("trim_force",False)),ref_speed_ratio=m.get("reference_speed_ratio"),
                worst_duty=m.get("duty_ratio"),reach_mm=m.get("reach_min_mm"),peak_hand_N=m.get("wrist_N"),
                pressure_N=m.get("peak_scrub_N"),initial_state=m.get("initial_sha256"),final_state=m.get("final_sha256"))


def kitchen(rows):
    out=[]
    for r in rows:
        m=r["metrics"]
        actions=m["actions"]
        assert [a["item"] for a in actions]==["drawer","block","cup"]
        a=actions[0]
        assert m["initial_sha256"]==a["initial_sha256"]
        for x,y in zip(actions,actions[1:]):
            assert x["final_sha256"]==y["initial_sha256"] and x["end_s"]==y["begin_s"]
        assert m["final_sha256"]==actions[-1]["final_sha256"]
        for i,a in enumerate(actions):
            out.append(dict(run=r["id"],mode=r["mode"],hz=round(1./r["initial"]["dt"]),
                            passed=int(not r["events"]),arm="ABA"[i],item=a["item"],
                            flags=" ".join(a["observed_events"]),begin_s=a["begin_s"],end_s=a["end_s"],
                            acquired_ms=a["acquired_ms"],carry_fraction=a["carry_fraction"],
                            drift_mm=a["drift_mm"],rise_mm=a["rise_mm"],end_mm=a["end_mm"],
                            free=a["free"],retreat_mm=a["retreat_mm"],opening=a["open_result"],
                            initial=a["initial_sha256"],final=a["final_sha256"],
                            tray_relative_mm=a.get("tray_relative_mm"),drawer_end_mm=m["open_end_mm"],
                            tip_mm=m["tip_mm"],wheel_slip_mm=m["wheel_slip_mm"],
                            wrist_Nm=m["wrist_Nm"],duty=m["duty_ratio"]))
    return out


def results(g):
    by_request={}
    rows=[]
    for n,needed in zip(RIGID,LENGTHS,strict=True):
        assert len(g[n])==needed
        for r in g[n]:
            c,m=r["initial"],r["metrics"]
            assert (not r["interventions"] and not r["retries"] and
                    c["design"]=="outboard155" and c["low_return"] and c["short_end"]=="ab")
            ident=(c["task"],c["cell"],c["seed"])
            assert by_request.setdefault(ident,m["room_sha256"])==m["room_sha256"]
            if n.startswith("twin") and c["task"] in ("bowl","plate","spoon") and m["executed"]:
                assert "support_audit" in m
            rows.append(row(r))
    assert len(by_request)==75
    for a,b in zip(g["twinrooms"],g["twincontrol"],strict=True):
        assert dict(a["initial"],mode="E")==b["initial"]
        for k in ("executed","stops","time_s","selected"):
            assert a["metrics"].get(k)==b["metrics"].get(k)
    for batch in ("home","room"):
        left=[r for r in g[batch+"carrier"] if r["initial"]["task"] in ("bowl","plate")]
        for a,b in zip(left,g[batch+"force"],strict=True):
            assert dict(a["initial"],trim_force=True)==b["initial"]
            assert a["metrics"]["stops"]==b["metrics"]["stops"]
    assert len(g["twintray"])==4
    for r in g["twintray"]:
        c=r["initial"]
        assert c["design"]=="outboard155" and c["short_end"]=="ab" and c["neutral"] and c["low_return"]
    return rows,kitchen(g["twintray"])


def records(rows,batch,**cond):
    return [v for v in rows if v["program"]==batch and all(v[k]==w for k,w in cond.items())]


def successes(group):
    return sum(v["accepted"] for v in group)


def count(rows,batch,**cond):
    return successes(records(rows,batch,**cond))


def paired(rows,a,b):
    before,after=[records(rows,q) for q in (a,b)]
    changes=Counter()
    for l,r in zip(before,after,strict=True):
        assert (l["room"],l["task"],l["cell"])==(r["room"],r["task"],r["cell"])
        changes[l["accepted"],r["accepted"]]+=1
    return changes


def panel(rows):
    from matplotlib.colors import ListedColormap
    style()
    f,(a,b)=plt.subplots(1,2,figsize=(12.5,7.6),gridspec_kw=dict(width_ratios=[1.55,1.]))
    f.subplots_adjust(left=.145,right=.95,top=.764,bottom=.139,wspace=.32)
    f.text(.044,.921,"One robot across fifteen household actions",fontsize=18,weight="bold")
    f.text(.044,.864,"Paired development starts   /   Known targets   /   Free base and objects   /   Dish and spoon load exclusions included",size=11)
    names=["shortrooms","twinrooms","twincontrol"]
    def status(v):
        return 0 if not v["executed"] else 1 if not v["passed"] else 2 if not v["accepted"] else 3
    matrix=[]
    for name in FULL:
        matrix.append([status(v) for program in names for v in records(rows,program,task=name)])
    a.imshow(matrix,aspect="auto",interpolation="none",vmin=0,vmax=3,
             cmap=ListedColormap(["#e6e7e9","#f8ded0","#f7d57a","#146962"]))
    a.set_yticks(np.arange(len(FULL)),map(label,FULL))
    a.set_xticks(np.arange(12),("Base","Item","Room","Both")*3,fontsize=8.8)
    a.tick_params(labeltop=True,labelbottom=False,length=0,pad=6)
    for i,line in enumerate(matrix):
        for j,value in enumerate(line):
            a.text(j,i,("—","×","!","✓")[value],ha="center",va="center",
                   fontsize=10,color="white" if value==3 else "#293d49",weight="bold")
    for k in range(1,12):
        a.axvline(k-.5,lw=4 if k%4==0 else .65,color="white")
    for i in range(1,len(FULL)):
        a.axhline(i-.5,lw=.65,color="white")
    for j,(name,title) in enumerate(zip(names,("G5b · M","G6 · M","G6 · E"))):
        a.text((j+.5)/3,1.083,title,ha="center",weight="bold",fontsize=10,transform=a.transAxes)
        a.text((j+.5)/3,-.047,f"{count(rows,name)}/60",ha="center",weight="bold",transform=a.transAxes)
    for side in ("bottom","left"):
        a.spines[side].set_visible(False)
    b.set_title("Passes out of fifteen",loc="left",pad=16)
    y=np.arange(5)
    for j,(prog,mode,color) in enumerate((("twinrooms","M","#17726b"),("twincontrol","E","#465695"))):
        series=[count(rows,"twinhome",mode=mode)]+[count(rows,prog,cell=k) for k in CELLS]
        bars=b.barh(y+(j-.5)*.32,series,color=color,height=.295,label=("Reference","Execution")[j])
        b.bar_label(bars,padding=4)
    b.set_yticks(y,["Nominal","Base","Item","Room","Both"])
    b.invert_yaxis()
    b.set_xticks([0,5,10,15])
    b.set_xlim(0,16.2)
    b.axhline(.5,color="#c4cbcd",lw=1.)
    b.legend(ncol=2,frameon=False,loc="lower left",bbox_to_anchor=(-.06,-.143),fontsize=9)
    f.text(.044,.038,"✓  Pass       ×  Miss       —  No feasible path       !  Excluded by load       •       Base is a new draw in a familiar layout. No held-out claims.",size=10)
    save(f,"twin")


def report(g,rows,actions):
    m,e=[records(rows,q) for q in ("twinrooms","twincontrol")]
    assert all(count(rows,"twinhome",mode=k)==14 for k in ("M","E"))
    both=paired(rows,"twinrooms","twincontrol")
    gain=paired(rows,"shortrooms","twinrooms")
    assert gain=={(1,1):34,(0,1):15,(0,0):11} and both=={(1,1):49,(0,0):11}
    assert all(a["passed"] and a["free"] for a in actions)
    assert len(g["twinfilm"])==21
    out=["# G6 · One mobile robot in a household work area","",
         "**14/15 nominal and 49/60 varied requests in each mode.** On these development "
         "starts the same commands succeed and fail in M and E. The previous routed robot "
         "with the same short tips passed 34/60 in M. All 34 survive the command changes. "
         "Setup and planning use exact scene state. There is no vision, autonomous recovery "
         "or physical validation in this score.","",
         "![Same scenes in three conditions](figures/twin.svg)","",
         "The free rolling base starts at rest. Both posts, low counterweight returns, remote "
         "wrist drives, finite jaw drives, R2 ends and unloaded arm stow remain installed. "
         "The controller can change approach, grasp pose and fore–aft stopping point. "
         "The route search samples link clearance at phase boundaries and at most 75 ms apart, "
         "with simplified jaw closure. It has no view of the dynamic outcome. This trial "
         "does not cover turning through a doorway, crossing a house or navigating around people.","",
         "## Continuous kitchen trial","",
         "A opens a drawer, B removes a loose block from it and A relocates and turns a cup. "
         "Check all eight adjacent pairs of action timestamps and state hashes across the four "
         "repeats. A final state includes the moving drawer, objects, both arms and chassis. "
         "There is no reset between actions. Each row below starts a fresh repeat in the same "
         "kitchen. The two step sizes test numerical sensitivity.","",
         "| Mode | Physics | Time, s | Drawer at end, mm | Block error, mm | Cup error, mm | Wheel margin, mm | Slip, mm | Wrist, N m | Duty ratio |",
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for a,b,c in zip(actions[::3],actions[1::3],actions[2::3],strict=True):
        out.append(f"| {a['mode']} | {a['hz']} Hz | {c['end_s']:.2f} | {a['drawer_end_mm']:.2f} | "
                   f"{b['end_mm']:.2f} | {c['end_mm']:.2f} | {a['tip_mm']:.2f} | "
                   f"{a['wheel_slip_mm']:.3f} | {a['wrist_Nm']:.3f} | {a['duty']:.3f} |")
    frames=sum(r["graphics"]["samples"] for r in g["twinfilm"])
    out+=["",f"**4/4 complete.** The first [uncut recording](twinfilm.json) is E at 4 kHz, "
          f"`{actions[6]['run']}`. Replay with `python -m robot.run replay {actions[6]['run']}`. "
          "The selected originals include all fifteen nominal E starts and five varied M starts, "
          f"{frames:,} frames at 20 fps including the missed wipe and clutter strikes. "
          "The new-room shelf had no command, so the filmed shelf is the first executable one. "
          "The [edit list](twin_cut.json) distinguishes complete runs from excerpts. "
          "Files stay local. [Action and boundary data](kitchen_actions.csv).","",
          "## Command transfer on the same robot","",
          "M uses known scenes and reference feedback. E uses the same scene, stops, "
          "duration and pose path with the execution controller. The starts below were "
          "inspected during development. Cells change the item, room or both from the base "
          "distribution. An individual row contains one of each draw. They are correlated "
          "across tasks. Use these as regression counts, without extrapolating to new homes.","",
          "The two nominal columns each have one request per task. The last three have "
          "four per task. A refusal counts as incomplete. Apply the 10 N excess support "
          "screen where audited on spoon, bowl and plate. The earlier G5b baseline has "
          "only the original gates. All final G6 passes in these tasks also meet the screen.","",
          "| Action | Nominal M | Nominal E | G5b M | G6 M | G6 E | Change in M |",
          "|---|---:|---:|---:|---:|---:|---:|"]
    for task in FULL:
        ns=[count(rows,"twinhome",mode=mode,task=task) for mode in ("M","E")]
        cs=[count(rows,k,task=task) for k in ("shortrooms","twinrooms","twincontrol")]
        out.append(f"| {label(task)} | {ns[0]} | {ns[1]} | {cs[0]} | {cs[1]} | {cs[2]} | {cs[1]-cs[0]:+d} |")
    out+=["| Total | 14/15 | 14/15 | 34/60 | 49/60 | 49/60 | +15 |","",
          "| Development cell | Scheduled | Ran | Both pass | Only M | Only E | Neither |",
          "|---|---:|---:|---:|---:|---:|---:|"]
    for cell in CELLS:
        cases=[(x,y) for x,y in zip(m,e,strict=True) if x["cell"]==cell]
        n11,n10,n01,n00=[sum((x["accepted"],y["accepted"])==q for x,y in cases)
                          for q in ((1,1),(1,0),(0,1),(0,0))]
        out.append(f"| {cell} | {len(cases)} | {sum(x['executed'] for x,y in cases)} | {n11} | {n10} | {n01} | {n00} |")
    out+=["","The solver found in-range paths on 58 requests. Each mode passed 49/58 of "
          "these. Three had predicted overlap even at the best stop. All three failed in "
          "dynamics. These deliberately simulated conflicts are unsafe to issue to hardware. "
          "The other 55 gave 49 passes. Four spoon successes have just 0.4 mm predicted "
          "gap. Requiring the full 4 mm sampled margin would leave 45 successes in 51 "
          "attempts and 9 refusals out of 60. Even this screen misses hazards during carry.",
          "","### Worst observed margins among passing varied requests","",
          "| Mode | Reach, mm | Wheel support, mm | Wheel slip, mm | Wrist, N m | Duty ratio | Dock error, mm |",
          "|---|---:|---:|---:|---:|---:|---:|"]
    for mode,group in (("M",m),("E",e)):
        passed=[v for v in group if v["accepted"]]
        z=[(min if key in ("tip_mm","reach_mm") else max)(v[key] for v in passed)
           for key in ("reach_mm","tip_mm","wheel_slip_mm","wrist_Nm","worst_duty","dock_mm")]
        out.append(f"| {mode} | "+" | ".join(f"{v:.3f}" for v in z)+" |")
    out+=["","A two-hand bin comes within 0.55 mm of the reach limit. These margins "
          "are simulated. They omit build tolerances and unmeasured compliance. "
          "A short duty calculation cannot qualify sustained operation.","",
          "## What the architectural changes bought","",
          "| Stage | Starts | Ran | Original pass | After load screen where available |",
          "|---|---:|---:|---:|---:|"]
    for k in RIGID:
        batch=records(rows,k)
        out.append(f"| {k} | {len(batch)} | {sum(r['executed'] for r in batch)} | "
                   f"{sum(r['passed'] for r in batch)} | {successes(batch)} |")
    out+=["","Successive diagnostic subsets change task mix. Only compare paired starts "
          "in the [attempt table](twin.csv).","",
          "- **Access.** Moving elbows clear before lateral travel, sliding the jar "
          "out before raising it and staggering withdrawal recover confined tasks. "
          "Lowering the rack grip alone loses all four varied extractions. The "
          "assembled drive leaves 33.6 mm behind the pinch center, versus 49 mm "
          "assumed from the guide. Restoring vertical entry when clear and trying "
          "steeper approaches recovers three of four racks.",
          "- **Coordination.** A short upward donor release clears the receiver on "
          "two tall handoffs. It loses the room-only handoff that passed before. "
          "M strikes the surface. E loses grip and exceeds the slider speed limit. "
          "Both controllers therefore fail the request by different routes.",
          "- **Load.** A known mass and friction estimate bounds dish closure at "
          "4.5–6 N per face. Nominal E plate excess falls from 10.53 to 9.37 N. "
          "The large clutter conflicts persist. The 10 N criterion is an experiment "
          "screen. It does not establish safe glass or ceramic handling.",
          "- **Cleaning.** On the nominal starts the free dry sponge travels only "
          "17.65 and 17.11 mm within the force window, compared with 213.98 and "
          "213.95 mm for the palm brush. The tool must also end at the return "
          "target. Both controllers miss it with the brush in one changed room.",
          "","### All shared misses","",
          "| Request | Cell | First M flag | First E flag | M contact | E contact | M end error, mm | E end error, mm |",
          "|---|---|---|---|---|---|---:|---:|"]
    def end(v):
        return f"{v['end_mm']:.2f}" if v["executed"] else "—"
    for x,y in zip(m,e,strict=True):
        if not x["accepted"]:
            out.append(f"| {label(x['task'])} | {x['cell']} | {x['first']} | {y['first']} | "
                       f"{x['contact'] or '—'} | {y['contact'] or '—'} | {end(x)} | {end(y)} |")
    out+=["","The same canister blocks one pad in both failed rim grasps. Two high "
          "shelves violate the lift and reach envelope before simulation. In the "
          "cluttered M plate attempt the excess load reaches 65.04 N before grip and the "
          "support margin drops to 27.87 mm. This is a simulated rejection. A draining "
          "board strike defeats one rack attempt. Do not assign these failures to "
          "recognition. Keep the current machine provisionally. Test on fresh layouts "
          "before choosing among more lift, changed wrist access, a second approach "
          "direction, or an explicit rearrangement action. Check the free brush "
          "and sponge at full rate. Audit pose error and retry using deployable "
          "observations separately.","",
          "Rebuild with `python -m scripts.twin_report`. Source counts below use the "
          "original outcome. Filmed replays and diagnostics add no independent trials.",
          "",*sources(g)]
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        batch=groups(INPUTS)
        tables=results(batch)
        for name,table in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),table)
        panel(tables[0])
        (E/"twin.md").write_text(report(batch,*tables))
