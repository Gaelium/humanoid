"""G9. Preserve complete outcomes, missed pickups and failures before the first close."""
import numpy as np

from robot.run import expand
from robot.storage import Budget
from scripts import recovery_trials as plan
from scripts.cloth_report import E,groups,sources,write_table,style,plt,save

INPUTS="bumpblock bumpseek"
HEADS=("M","E","stale","look","recover")
LABELS=("Reference","Known scene","One view","Timed view","Stop + retry")


def condition(r):
    return r["mode"] if r["mode"]!="A" else r["initial"]["policy"]


def by_cell(g):
    pairs={}
    for name,request in zip(INPUTS.split(),(plan.pilot(),plan.rest()),strict=True):
        for r,c in zip(g[name],expand(request),strict=True):
            assert r["initial"]==c and r["mode"]==c["mode"]
            pairs.setdefault((c["task"],c["pulse"]),[]).append(r)
    assert len(pairs)==9
    for rs in pairs.values():
        assert tuple(condition(r) for r in rs)==HEADS
        assert len({r["assets_sha256"] for r in rs})==1
        m,e,a,b,k=ms=[r["metrics"] for r in rs]
        for field in ("initial_sha256","room_sha256","applied_N"):
            assert len({t[field] for t in ms})==1
        # The drive noise changes the robot state even at stow in M.
        for key in ("post_sha256","desired_mm","delta_mm"):
            assert all(t[key]==e[key] for t in ms[1:])
        assert m["plans"]==e["plans"]
        assert all(np.allclose(t["delta_mm"],e["delta_mm"],atol=.001) for t in ms)
        assert a["plans"][:1]==k["plans"][:1]
        assert m["observations"]==e["observations"]==[]
        assert a["observations"]==b["observations"][:1]==k["observations"][:1]
        assert [v["time_s"] for v in b["observations"]]==[0.,1.75]
        assert a["attempts"][0]["guard"]["warning_s"]==k["attempts"][0]["guard"]["warning_s"]
        if len(k["observations"])==1:
            assert a["final_sha256"]==k["final_sha256"]
    return pairs


def selected(g):
    cells=by_cell(g)
    # First known controller, stale miss, scheduled views, success and failed retry.
    # Add a second object, a late retry, and a no-force control.
    rows=list(cells["block","early"][1:])
    rows.extend(cells["block","late"][3:])
    rows.extend(cells["spoon","late"][2::2])
    failed=next(r for rs in cells.values() for r in rs if condition(r)=="recover" and r["events"])
    rows.extend(cells[failed["initial"]["task"],failed["initial"]["pulse"]][2:])
    rows.append(cells["cup","still"][-1])
    return list({r["id"]:r for r in rows}.values())


def detail(r):
    m,c=r["metrics"],r["initial"]
    h=condition(r)
    actions=m["attempts"]
    ok=r["outcome"]=="pass"
    assert ok==(not r["events"]) and r["interventions"]==0
    assert len(actions)<=2 and r["retries"]==max(0,len(actions)-1)
    assert m["time_s"]<=80 and m["clock_hz"]==200
    if h!="M":
        assert m["delay_ms"]==m["feedback_ms"]==20
    if actions and h=="park":
        assert len(actions)==1 and m["matched_join"]
        assert actions[0]["start_s"]==round(m["park_s"]+m["hold_s"],6)
    elif actions:
        assert actions[0]["start_sha256"]==m["post_sha256"]
        assert actions[0]["start_s"]==3.5
    if len(actions)==2:
        t,u=actions
        assert h=="recover" and t["guard"]["reason"] and not t["completed"]
        assert t["returned"]==u["start_sha256"]
        assert abs(u["start_s"]-t["stop_s"]-t["unwind_s"])<1e-6
        assert u["start_s"]==m["observations"][1]["time_s"]
        if ok:
            assert t["withdrawal_mm"]>=60 and t["support_s"]>=.25 and t["speed_m_s"]<=.05
            assert m["max_pre_mm"]<=8 and m["tilt_pre_deg"]<=12
    final=actions[-1].get("action",{}) if actions else {}
    if ok:
        assert final["end_mm"]<=25 and final["retreat_mm"]>=60 and final["drift_mm"]<=8
        assert final["free"] and (c["task"]!="spoon" or m["peak_excess_N"]<=10)
    return dict(run=r["id"],task=c["task"],pulse=c["pulse"],policy=h,mode=r["mode"],
                accepted=int(ok),first_pass=int(ok and len(actions)==1),
                executed=int(m["executed"]),interventions=r["interventions"],retries=r["retries"],
                views=len(m["observations"]),warnings=sum(bool(t["guard"]["reason"]) for t in actions),
                push_N=m["applied_N"],shift_y_mm=m["delta_mm"][1],max_shift_mm=m["max_forced_mm"],
                settled_s=m["settled_s"],settled_m_s=m["settled_m_s"],max_pre_mm=m["max_pre_mm"],
                tilt_pre_deg=m["tilt_pre_deg"],max_tilt_deg=m["tilt_deg"],tip_mm=m["tip_mm"],
                slide_mm=m["wheel_slip_mm"],jaw_mm_s=m["jaw_mm_s"],peak_N=m["peak_excess_N"],
                end_mm=final.get("end_mm"),drift_mm=final.get("drift_mm"),release_mm=final.get("retreat_mm"),
                seconds=m["time_s"],planning_s=r["performance"]["planning_s"],
                support_alert_s=r["event_s"].get("tip"),events=" ".join(r["events"]),
                interference=" ".join(m["interference"] or ()),start=m["initial_sha256"],post=m["post_sha256"],
                final=m["final_sha256"])


def openings(r):
    m=r["metrics"]
    for a,p in zip(m["attempts"],m["plans"]):
        g=a["guard"]
        warning=None if g["warning_s"] is None else round(a["start_s"]+g["warning_s"]-a.get("resume_s",0.),6)
        if a.get("stop_s"):
            assert abs(a["stop_s"]-warning-.005)<1e-6
        yield dict(run=r["id"],number=a["number"],arm=g["arm"],start_s=a["start_s"],close_s=a["grip_s"],
                   commanded_open_mm=p["gap_mm"],close_effort_N=p["effort_N"],estimated_mm=a["width_mm"],
                   threshold_mm=g["threshold_mm"],read_min_mm=g["minimum_read_mm"],plant_min_mm=a["minimum_mm"],
                   observed_ms=g["observed_ms"],contact_ms=g["contact_ms"],alarm=g["reason"],warning_s=warning,
                   stop_s=a.get("stop_s"),back_s=a.get("unwind_s"),withdrawal_mm=a.get("withdrawal_mm"),
                   rest_s=a.get("support_s"),speed_m_s=a.get("speed_m_s"),end_s=a.get("end_s"),
                   state=a["start_sha256"],returned=a.get("returned"),command=p["path_sha256"])


def results(g):
    cases=list(by_cell(g).values())
    return ([detail(r) for rs in cases for r in rs],[a for rs in cases for r in rs for a in openings(r)])


def panel(rows,grasps):
    style()
    fig=plt.figure(figsize=(12.4,8.7))
    fig.text(.046,.942,"An empty grip can be detected too late",weight="bold",size=19)
    fig.text(.047,.903,"Three open-counter objects   /   Fixed force duration, 120 ms   /   45 complete-robot simulations",size=11.5)
    passed,failed="#00776e","#bd4822"
    fig.text(.048,.85,"Shift before approach (mm)",size=11.5,weight="bold")
    fig.text(.316,.85,"Elapsed time to final stop (s)",size=11.5,weight="bold")
    fig.text(.76,.85,"Excess support load (N)",size=11.5,weight="bold")
    y=-1.
    ticks,labels=[],[]
    a,b,f=[fig.add_axes((x,.176,w,.624)) for x,w in ((.14,.119),(.313,.383),(.76,.19))]
    pulls={g["run"]:g for g in grasps if g["number"]==1}
    for j,h in enumerate(HEADS):
        if j%2==0:
            for ax in (a,b,f):
                ax.axhspan(y+.5,y+10.,color="#edf2f4",zorder=-2)
        for r in (v for v in rows if v["policy"]==h):
            y+=1.
            ticks.append(y)
            labels.append(r["task"].capitalize()+"  ·  "+r["pulse"])
            clr=passed if r["accepted"] else failed
            sym="o" if r["accepted"] else "X"
            s=r["seconds"]
            a.plot(abs(r["shift_y_mm"]),y,sym,color=clr,ms=4.3)
            b.plot([0,s],[y,y],color="#a5b5bf",lw=1.,solid_capstyle="round")
            b.plot(s,y,sym,ms=5.,color=clr)
            g=pulls.get(r["run"],{})
            if g.get("warning_s"):
                b.plot(g["warning_s"],y,"|",ms=6,mew=1.7,color="#192f4b")
            if g.get("back_s"):
                x=g["stop_s"]
                b.plot([x,x+g["back_s"]],[y,y],color="#a97819",lw=2.2)
            if r["support_alert_s"] is not None:
                b.plot(r["support_alert_s"],y,"<",color=failed,ms=4.7)
            f.plot(r["peak_N"]+.1,y,sym,color=clr,ms=4.5)
        y+=.9
    a.set(yticks=ticks,yticklabels=labels,xlim=(-5,101),xticks=[0,45,90])
    a.tick_params(axis="y",labelsize=7.2,width=0,pad=1)
    b.set(xlim=(-.5,48),xticks=range(0,49,10),yticks=[])
    f.set(xscale="log",xlim=(.07,350),xticks=[.1,1.1,10.1,100.1],xticklabels=["0","1","10","100"],yticks=[])
    f.minorticks_off()
    for ax in (a,b,f):
        ax.grid(axis="x",color="#d0dbde",lw=.6)
        ax.set_axisbelow(True)
        ax.set_ylim(y-.6,-.62)
        ax.spines["left"].set_visible(False)
    for j,h in enumerate(LABELS[:-1]):
        b.text(34,j*9.9+4,h,ha="center",va="center",size=10.5,
               weight="bold",bbox=dict(facecolor="white",edgecolor="none",pad=2.))
    b.text(33.7,44.6,LABELS[-1],ha="center",va="center",size=10.5,
           weight="bold",bbox=dict(facecolor="white",edgecolor="none",pad=2.))
    for x,txt,clr in ((.046,"●  Passed",passed),(.145,"×  Failed",failed),(.242,"|  Grip warning","#192f4b"),
                      (.398,"◀  Low support margin",failed),(.618,"━  Reopen and back out","#a97819")):
        fig.text(x,.093,txt,color=clr,size=10.7,weight="bold")
    fig.text(.047,.05,"Object shift is the lateral offset at 3.5 s. Force shows peak excess over static weight after that time (log scale with 0.1 N offset).",size=10.)
    save(fig,"recovery")


def report(g,rows,grasps,clips):
    lines=["# When the object moves after the first image","",
           "G9 development trial, simulation only. One block, one spoon and one",
           "empty cup, each with a known category, on an open counter. The same two-arm",
           "mobile robot with short ends on both hands starts at stow. A lateral",
           "load acts on a free object for 120 ms, beginning at 0.42 s or 2.23 s.",
           "The unforced starts use the same wait. Motion begins at 3.5 s.",
           "Force pulses and starts repeat deliberately. These are nine paired",
           "conditions, not independent draws from a population of homes.","",
           "![Elapsed time, object shift and excess support loads](figures/recovery.svg)","",
           "## A second look helps only while its information is current","",
           "| Input | Early | Late | Still | First pass | Final | Warnings | Retries | Median sim, s |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for h,label in zip(HEADS,LABELS):
        z=[r for r in rows if r["policy"]==h]
        def total(key):
            return sum(r[key] for r in z)
        cells=" | ".join(str(sum(r["accepted"] for r in z if r["pulse"]==p))+"/3" for p in plan.TIMES)
        lines.append(f"| {label} | {cells} | {total('first_pass')}/9 | {total('accepted')}/9 | "
                     f"{total('warnings')} | {total('retries')} | {np.median([r['seconds'] for r in z]):.2f} |")
    runtime=[r["planning_s"] for r in rows]
    warnings=[r for r in rows if r["policy"]=="recover" and r["retries"]]
    a={r["run"]:r for r in grasps if r["number"]==1}
    lines.extend(["","M and E plan from measured post-load geometry. Their complete",
                  "reference commands match. E and the three A policies start motion",
                  "from identical full states within each condition. A uses a category",
                  "hint and simulated onboard depth. The first images match. The timed",
                  "view comes at 1.75 s. The grip response starts with the same motion",
                  "as the single view, opens on warning, undoes the empty approach and",
                  "takes another image from stow. State hashes link retreat and restart.",
                  "The delayed channels are 20 ms each for drive and hand readout.",
                  "Warnings have authority only for the last policy. M has no delayed",
                  "warning channel. Columns include failed attempts and failed retries.",
                  f"Interventions {sum(r['interventions'] for r in rows)}. Planning and sensing took",
                  f"{min(runtime):.2f}–{max(runtime):.2f} s of wall time across all policies, outside the",
                  "simulation clock. Computation latency in a changing scene remains untested.","",
                  "## Six stops, four credited recoveries","",
                  "| Move | Shift Y, mm | First alarm, s | Open at, s | Back out, s | Min gap, mm | Tip reserve, mm | Peak extra, N | End error, mm | Time, s | Credit |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|"])
    for r in warnings:
        t=a[r["run"]]
        lines.append(f"| {r['task']} {r['pulse']} | {r['shift_y_mm']:.1f} | {t['warning_s']:.3f} | "
                     f"{t['stop_s']:.3f} | {t['back_s']:.2f} | {t['plant_min_mm']:.2f} | {r['tip_mm']:.1f} | "
                     f"{r['peak_N']:.1f} | {r['end_mm']:.2f} | {r['seconds']:.2f} | {'yes' if r['accepted'] else 'no'} |")
    cup=next(r for r in warnings if r["task"]=="cup")
    alarm=a[cup["run"]]
    all_bad=[r for r in rows if not r["accepted"]]
    contacts=[r for r in all_bad if "collision" in r["events"]]
    assert len(warnings)==6 and sum(r["accepted"] for r in warnings)==4
    assert all(set(r["events"].split())=={"tip","slider_speed"} for r in warnings if r["task"]=="cup")
    lines.extend(["","All six first warnings were narrow openings. The measured minimum",
                  "includes overtravel after the open request. The successful withdrawals",
                  "and pickups do not erase earlier physical limit violations. For the",
                  f"early cup, the 30 mm support criterion first failed at {cup['support_alert_s']:.3f} s.",
                  f"The command to close began at {alarm['close_s']:.3f} s. The gap triggered opening",
                  f"at {alarm['stop_s']:.3f} s, after the approach had already loaded the cup.",
                  f"Peak slider speed reached {cup['jaw_mm_s']:.1f} mm/s. The final cup error was",
                  f"{cup['end_mm']:.2f} mm. The trial still fails. Low support margin measures",
                  "loss of reserve in the filtered wheel reactions. It does not establish",
                  "that the chassis overturned. Force is sampled table load above static",
                  "weight at 200 Hz. It is neither a skin force nor a calibrated impact.",
                  "",f"{len(contacts)} of {len(all_bad)} failures included a sustained collision.",
                  "All involved the single view or the timed view. The two pads can hit",
                  "one another if closed on air. A small negative calculated gap represents",
                  "soft contact in the solver. Test a pre-descent visual check before",
                  "changing finger shape. Retain an independent physical travel and load",
                  "limit. A safe physical recovery is unresolved.","",
                  "The 8 mm motion monitor covers approach, entry to withdrawal and",
                  "retreat. It omits the interior of the aborted closing interval.",
                  "Neither the state checks nor these simulated sensors authorize use",
                  "around people or fragile objects. No household reliability estimate.","",
                  "## Audit and replay","",
                  "[All requests](recovery.csv) · [All closures](recovery_openings.csv) ·",
                  "[Source movies](retryfilm.json) · [Predeclared comparison](../paper/experiments.md)",
                  "","The open command is a width. Closing uses a force request, so",
                  "the minimum gap is a measured outcome. Plant opening and the delayed",
                  "reading cover different intervals. The opening table preserves both.",
                  "","| Original | Parent | Object | Load | Policy | Frames | Result |",
                  "|---|---|---|---|---|---:|---|"])
    by_id={r["run"]:r for r in rows}
    for clip in clips:
        r=by_id[clip["source"]]
        lines.append(f"| `{clip['id']}` | `{clip['source']}` | {r['task']} | {r['pulse']} | "
                     f"{r['policy']} | {clip['frames']} | {clip['outcome']} |")
    lines.extend(["","```sh","source scripts/env.sh",f"python -m robot.run replay {cup['run']}",
                  "python -m scripts.recovery_report","```","",*sources({n:g[n] for n in INPUTS.split()+["retryfilm"]})])
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    from scripts.home_film import inspect
    with Budget().reserve(20_000_000):
        g=groups(INPUTS+" retryfilm")
        rows,grasps=results(g)
        write_table(E/"recovery.csv",rows)
        write_table(E/"recovery_openings.csv",grasps)
        panel(rows,grasps)
        (E/"recovery.md").write_text(report(g,rows,grasps,inspect("retryfilm",g)))
