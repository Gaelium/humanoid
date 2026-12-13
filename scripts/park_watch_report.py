"""G9b. A second depth frame from the parked chassis, with overruns kept visible."""
import numpy as np

from robot.storage import Budget
from scripts import recovery_report as baseline,home_film
from scripts.cloth_report import E,groups,write_table,style,plt,save,sources

INPUTS=baseline.INPUTS+" parkcup parkrest"


def results(g):
    pairs=baseline.by_cell(g)
    seen=set()
    out=[]
    for r in g["parkcup"]+g["parkrest"]:
        c,m=r["initial"],r["metrics"]
        key=c["task"],c["pulse"]
        assert key not in seen
        seen.add(key)
        controls=pairs[key]
        retry=controls[-1]
        b=retry["metrics"]
        assert c==dict(retry["initial"],policy="park",model="park_watch")
        assert r["assets_sha256"]==retry["assets_sha256"]
        assert r["retries"]==r["interventions"]==0
        for field in ("room_sha256","initial_sha256","post_sha256","applied_N","delta_mm",
                      "desired_mm","feedback_ms","delay_ms"):
            assert m[field]==b[field]
        first,last=m["observations"]
        assert {k:v for k,v in first.items() if k!="score"}==b["observations"][0]
        assert first["time_s"]==0. and last["time_s"]==m["park_s"]
        p,q=m["plans"]
        assert p==b["plans"][0]
        assert p["stop_m"]==q["stop_m"]==last["stop_m"] and m["matched_join"]
        assert all(step["mm"]==0. for step in q["stops"])
        op,=m["attempts"]
        assert abs(op["start_s"]-m["park_s"]-m["hold_s"])<1.e-6
        assert abs(op["start_s"]-op["resume_s"]+q["time_s"]-m["time_s"])<1.e-6
        v=baseline.detail(r)
        prev=baseline.detail(retry)
        new=r["performance"]
        dt=new["route_s"][1]+new["parked_depth_s"]
        if v["accepted"]:
            assert m["max_pre_mm"]<=8 and m["tip_mm"]>=30 and not v["warnings"]
        out.append(dict(task=key[0],pulse=key[1],run=r["id"],parent=retry["id"],
                   known=int(controls[1]["outcome"]=="pass"),timed=int(controls[3]["outcome"]=="pass"),
                   retry=prev["accepted"],park=v["accepted"],initial_error_mm=first["score"]["xy_mm"],
                   updated_error_mm=last["score"]["xy_mm"],stop_m=p["stop_m"],image_s=m["park_s"],
                   route_s=new["route_s"][1],depth_s=new["parked_depth_s"],processing_s=round(dt,6),
                   hold_s=m["hold_s"],overrun=int(dt>m["hold_s"]),seconds=m["time_s"],
                   retry_seconds=prev["seconds"],exit_mm=v["end_mm"],prior_exit_mm=prev["end_mm"],
                   peak_N=v["peak_N"],prior_N=prev["peak_N"],margin_mm=v["tip_mm"],
                   prior_margin_mm=prev["tip_mm"],speed_mm_s=v["jaw_mm_s"],prior_mm_s=prev["jaw_mm_s"],
                   warnings=v["warnings"],flags=v["events"],park_sha256=m["park_sha256"],
                   first_image=first["image_sha256"],park_image=last["image_sha256"],
                   initial_plan=p["path_sha256"],second_plan=q["path_sha256"],final=v["final"]))
    assert seen==set(pairs)
    return sorted(out,key=lambda d:list(pairs).index((d["task"],d["pulse"])))


def panel(rows):
    style()
    fig=plt.figure(figsize=(12.1,6.65))
    fig.text(.055,.917,"Checking the target after the drive",size=19,weight="bold")
    fig.text(.056,.856,"Onboard depth    /    Same nine starts    /    One second for the check    /    Open-counter simulation",size=11.5)
    size=len(rows)
    y=np.arange(size)
    old,new,amber="#6f728a","#037a70","#bd4528"
    for j,(title,first,last,max_x) in enumerate((
            ("Target error (mm)","initial_error_mm","updated_error_mm",100),
            ("Min support margin (mm)","prior_margin_mm","margin_mm",100),
            ("Processing time (s)",None,"processing_s",1.52))):
        ax=fig.add_axes((.175+.288*j,.235,.22,.52))
        ax.set_title(title,size=12,pad=15)
        ax.spines["left"].set_visible(False)
        ax.set(ylim=(size-.5,-.5),xlim=(-.04*max_x,max_x),yticks=y)
        ax.set_yticklabels([r["task"].capitalize()+"   /   "+r["pulse"] for r in rows] if j==0 else [])
        ax.tick_params(axis="y",length=0,pad=8)
        for a in (-.5,5.5):
            ax.axhspan(a,a+3,zorder=-5,color="#edf2f4")
        ax.grid(axis="x",lw=.65,c="#cfdce2")
        ax.set_axisbelow(True)
        if j:
            ax.axvline(30 if j==1 else 1.,color=amber,lw=1.35,ls="--")
        for i,r in enumerate(rows):
            x=r[last]
            if first:
                a=r[first]
                ax.plot([a,x],[i,i],color="#a8b7bb",lw=1.5)
                ax.plot(a,i,"o",ms=7,mfc="white",mec=old,mew=1.7)
            else:
                ax.barh(i,x,height=.28,color=amber if r["overrun"] else new)
            ax.plot(x,i,"o",c=amber if j==2 and r["overrun"] else new,ms=5.8)
    fig.text(.055,.124,"○   First frame or grip-retry policy",color=old,weight="bold",size=10.8)
    fig.text(.365,.124,"●   Parked view",color=new,weight="bold",size=10.8)
    fig.text(.548,.124,"– –   30 mm support gate or 1 s time allowance",color=amber,weight="bold",size=10.8)
    fig.text(.055,.058,"Timing uses actual depth acquisition, fitting and second planning on a loaded laptop. The simulation clock allows a fixed pause.",size=10.)
    save(fig,"park_watch")


def report(g,rows,clips):
    total=sum(r["park"] for r in rows)
    overdue=[r for r in rows if r["overrun"]]
    assert total==9 and len(overdue)==2 and all(r["task"]=="spoon" for r in overdue)
    out=["# Reobserve from the stopped base","",
         "The first cup's wheel reactions fell below the G9 support-margin limit",
         "before finger closure. G9b tests the same rigid robot with one more",
         "view from the right post and a fixed 1 s hold after parking.",
         "All nine approaches to the stop match the earlier retry policy,",
         "including first image, initial plan, free object disturbance,",
         "post-disturbance physics state and destination. A commanded offset",
         "places the new range map in the nominal frame. The planner cannot",
         "select another stop. No measured simulator pose enters the planner.",
         "The updated path starts from the same at-rest arm and base command.",
         "Command and hand readout delays are each 20 ms.","",
         "![Estimate, support margin and compute time](figures/park_watch.svg)","",
         "## Compare physical execution and available processing time","",
         f"Known-scene E completed {sum(r['known'] for r in rows)}/9. A with the timed",
         f"1.75 s image completed {sum(r['timed'] for r in rows)}/9. A with one grip-triggered",
         f"retry completed {sum(r['retry'] for r in rows)}/9. A with the parked view completed",
         f"{total}/9 without a retry. Only {total-len(overdue)}/9 also fit the nominal post-drive",
         "processing allowance on this loaded host. No delayed results were dropped.",
         "During computation the simulator pauses. The measured processing times",
         "are observations of this execution, not real-time guarantees. The two",
         "disturbed spoon trials need more than one second. No hardware savings",
         "or reliability outside the three objects can be inferred.","",
         "| Task | Pulse | Image, s | Initial → new XY, mm | Processing, s | Tip reserve, mm | Excess, N | Exit error, mm | Duration, s |",
         "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in rows:
        out.append(f"| {r['task']} | {r['pulse']} | {r['image_s']:.2f} | {r['initial_error_mm']:.2f} → "
                   f"{r['updated_error_mm']:.2f} | {r['processing_s']:.3f} | {r['margin_mm']:.1f} | "
                   f"{r['peak_N']:.2f} | {r['exit_mm']:.2f} | {r['seconds']:.2f} |")
    out+=["","The early cup support reserve changes from 0 to 82.2 mm,",
          "with excess table load falling from 161.8 to 1.36 N. Keep the",
          "parked observation as a development candidate. The aperture",
          "warning remains useful for empty grasps. It cannot prevent a",
          "descent onto a displaced rim. Neither test includes a disturbance",
          "after parking. Object category, counter access and the observation",
          "interval were supplied. Additional scenes and real sensing would",
          "be necessary before relying on this procedure.","",
          "[All matches, plans and times](park_watch.csv) · [Earlier starts](recovery.md) ·",
          "[Uncut 20 Hz simulations](parkview.json)",""]
    for q in clips:
        out.append(f"- `{q['id']}` matches `{q['source']}` for the {q['task']} in {q['frames']} frames.")
    out+=["","```sh","source scripts/env.sh","python -m scripts.park_watch_report",
          f"python -m robot.run replay {clips[0]['source']}","```","",*sources(g)]
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        cases=groups(INPUTS+" parkview")
        rows=results(cases)
        clips=home_film.inspect("parkview",cases)
        write_table(E/"park_watch.csv",rows)
        panel(rows)
        (E/"park_watch.md").write_text(report(cases,rows,clips))
