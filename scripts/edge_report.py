"""F35d,f. Why a spread interrupted before release failed the velocity guard."""
from robot.work_trace import TIMES_MS,SPEED
from robot.storage import Budget
from scripts import rejection_trials,work_trials
from scripts.cloth_report import groups,sources,save,write_table,perf,device_report,E,style,plt,COLORS
import numpy as np

INPUTS="faceaudit rejectstep edgework"
KINDS=("material","table","self","hand")


def results(g):
    original=g["faceaudit"][12]
    prior=dict(original["metrics"])
    assert prior.pop("nonfinite") is True
    assert g["rejectstep"] and len(g["rejectstep"])==2
    assert list(rejection_trials.cases(g["faceaudit"]))==[r["initial"] for r in g["rejectstep"]]
    assert work_trials.cases(g["rejectstep"])==[r["initial"] for r in g["edgework"]]
    stops,intervals=[],[]
    for r,w in zip(g["rejectstep"],g["edgework"],strict=True):
        assert r["assets_sha256"]==w["assets_sha256"]==original["assets_sha256"]
        m=dict(w["metrics"])
        x=m.pop("edge_work")
        assert m==r["metrics"] and original["events"]==r["events"]==w["events"]==["solver","clock"]
        p=m.pop("prediction")
        if not r["case"]:
            assert m==prior
        dt=r["initial"]["dt"]
        assert p["nonfinite_step"] is None and p["velocity_rejected"] and p["speed_m_s"]>=10.
        assert p["vertex"]==x["ids"][0]==195 and p["step"]==x["end_step"]==p["speed_step"]
        assert m["stop_s"]-.01<=p["t_s"]<m["stop_s"]
        assert p["hand_N"]==[0.,0.,0.]
        # Recompute the rejected update independently from the rounded record.
        force=sum(np.array(p[k]) for k in ("internal_N","table_gravity_N","self_N","hand_N"))
        np.testing.assert_allclose(np.array(p["prior_m_s"])+dt*force*1.e6/p["mass_mg"],
                                   p["proposed_m_s"],atol=1.e-5,rtol=0.)
        for a in (r,w):
            row=dict(id=a["id"],parent=original["id"],frequency_khz=round(.001/dt),
                     flags=" ".join(a["events"]),recorded_s=m["stop_s"],t_s=p["t_s"],step=p["step"],
                     vertex=p["vertex"],speed=p["speed_m_s"],mass_mg=p["mass_mg"],
                     original_hash=m["state_sha256"]==prior["state_sha256"],
                     trace_sha256=m["state_sha256"],**perf(a))
            for k in ("point_mm","prior_m_s","proposed_m_s","internal_N","table_gravity_N","self_N","hand_N"):
                row.update({k+"_"+j:y for j,y in zip("xyz",p[k],strict=True)})
            for k,h in zip(SPEED,x["first"],strict=True):
                assert h["speed_m_s"]>=k and h["step"]<=p["step"]
                row[f"first_{k:g}_lead_us"]=h["lead_us"] if a is w else None
            row.update(point_to_pad_us=round(1.e6*(p["t_s"]-x["last_hand_s"]),3) if a is w else None,
                       watched_bytes=x["buffer_bytes"] if a is w else None)
            stops.append(row)
        bins=x["bins"]
        assert bins[0]["end_us"]==-20000 and bins[-1]["end_us"]==0.
        for a,b in zip(bins,bins[1:]):
            assert a["end_us"]==b["start_us"] and a["end_uJ"]==b["prior_uJ"]
        for h,d in zip(TIMES_MS,x["last"],strict=True):
            assert round(.001*h/dt)==d["steps"]
        for kind,values in (("full",[x["window"]]),("last",x["last"]),("bin",bins)):
            for d in values:
                residual=d["end_uJ"]-d["prior_uJ"]-sum(d["work_uJ"])
                assert abs(residual-d["residual_uJ"])<5.e-6
                assert abs(residual)<=.005+.001*d["gross_uJ"]
                q=dict(id=w["id"],rate_khz=round(.001/dt),type=kind,
                       start_us=d.get("start_us",round(-d["steps"]*dt*1.e6,6)),end_us=d.get("end_us",0.))
                q.update({k:v for k,v in d.items() if not isinstance(v,list)})
                for name in ("work_uJ","force_N"):
                    q.update({k+"_"+name:v for k,v in zip(KINDS,d[name],strict=True)})
                intervals.append(q)
    return stops,intervals


def plot(g):
    _,rows=results(g)
    fig,axes=plt.subplots(1,3,figsize=(12.2,4.9))
    fig.subplots_adjust(left=.064,right=.977,bottom=.24,top=.74,wspace=.37)
    fig.suptitle("A fast cloth edge at the end of contact",weight="bold",fontsize=18,x=.038,y=.961,ha="left")
    fig.text(.038,.854,"CUDA cloth   /   material point 195   /   2.54 mg   /   5 mm mesh   /   includes the rejected velocity proposal",fontsize=10.)
    for i,hz in enumerate((96,192)):
        a,b,c=axes
        color=COLORS[i]
        data=[r for r in rows if r["rate_khz"]==hz and r["type"]=="bin" and r["start_us"]>=-1000.]
        xs=[d["end_us"] for d in data]
        args=dict(color=color,marker=("o","s")[i],lw=1.8,ms=4,mfc="white" if i else color)
        a.plot(xs,[d["maximum_m_s"] for d in data],**args,label=f"{hz} kHz")
        b.plot(xs,[d["end_uJ"] for d in data],**args)
        b.plot(xs,[d["local_out_uJ"]-d["end_uJ"] for d in data],color=color,ls="--",lw=1.3)
        data=[r for r in rows if r["rate_khz"]==hz and r["type"]=="last"]
        x=np.arange(4)
        c.bar(x-.175+i*.35,[r["hand_work_uJ"] for r in [data[j] for j in (0,2,3,6)]],width=.34,color=color)
    a.axhline(10.,color="#4c687a",ls=":",lw=1.2)
    a.set(ylabel="Peak in interval (m/s)",xlabel="End relative to stop (µs)",ylim=(-.3,11.))
    b.set(ylabel="Kinetic energy (µJ)",xlabel="End relative to stop (µs)")
    for ax in (a,b):
        ax.set_xticks([-800,-600,-400,-200,0])
    a.legend(frameon=False,fontsize=9)
    c.set(ylabel="Direct work on point (µJ)",xlabel="Interval ending at stop (ms)")
    c.set_xticks(x,["0.1","1","5","500"])
    c.axhline(0.,lw=.8,color="#57788b")
    for ax,title in zip(axes,("A    Velocity guard","B    Point vs. neighbors","C    Hand contribution")):
        ax.set_title(title,loc="left")
    fig.text(.038,.046,"Dashed curves sum the five neighbors. Direct work can change sign with the interval. These two trials repeat one failed spread.",fontsize=9.4)
    save(fig,"edge")

def report(g):
    lines=["# The spread hit a speed limit at the cloth edge","",
           "![Speeds, kinetic energies and hand work](figures/edge.svg)","",
           "## F35d · distinguish a guard from nonfinite arithmetic","",
           "Case 12 of [F35b](intrusion.md) stopped during the observation",
           "block ending at 5.36 s. Its historic `nonfinite` flag merged",
           "two different conditions. Here both replays found a finite",
           "velocity at or above 10 m/s first. The read-only 96 kHz",
           "repeat retained all original position hashes, metrics and",
           "events after removing that ambiguous field. At 192 kHz",
           "the state history differs but the material index and stop",
           "block match. No gate changed. All four additional attempts",
           "are diagnostic repeats of this one failed trial.","",
           "| Rate | Step | Time (s) | Point | Proposed m/s | Last hand load before stop (µs) |",
           "|---|---:|---:|---:|---:|---:|"]
    for r in g["edgework"]:
        p=r["metrics"]["prediction"]
        x=r["metrics"]["edge_work"]
        lines.append(f"| {round(.001/r['initial']['dt'])} kHz | {p['step']} | {p['t_s']:.6f} | {p['vertex']} | "
                     f"{p['speed_m_s']:.6f} | {1.e6*(p['t_s']-x['last_hand_s']):.0f} |")
    lines+=["","The 5 mm grid represents a 240 × 320 mm loose rectangular",
            "drop under two guided grippers on an uninterrupted table.",
            "Point 195 lies on a boundary and carries 2.538 mg. The",
            "first 5 and 8 m/s proposals occur about 135 and 52 µs",
            "before rejection at both rates. Measurements stop at the",
            "first rejected update. Its velocity and energy are values",
            "the solver proposed, without applying them to that point.",
            "Slip and final release cannot be scored on this trial.","",
            "## F35f · work changes with the interval","",
            "Sample each force increment on the GPU, multiply by the",
            "mean of incoming and proposed velocity and integrate over",
            "the step. The four terms sum to the change of kinetic",
            "energy. The full interval residual is below 0.00001 µJ at",
            "each rate. All first-stop metrics and trajectory hashes",
            "exactly match F35d. Buffers cover 4.80 s to 5.36 s and",
            "use at most 21.08 MB. See the [attempt table](edge.csv)",
            "and [work, forces and geometric checks](edge_bins.csv).","",
            "| kHz | Final ms | Material + drag (µJ) | Plane + gravity | Self | Hand | Point at stop (µJ) |",
            "|---:|---:|---:|---:|---:|---:|---:|"]
    for r in g["edgework"]:
        x=r["metrics"]["edge_work"]
        for t,d in zip(TIMES_MS,x["last"],strict=True):
            values=" | ".join(f"{a:.3f}" for a in d["work_uJ"])
            lines.append(f"| {round(.001/r['initial']['dt'])} | {t:g} | {values} | {d['end_uJ']:.3f} |")
    lines+=["","In the final 5 ms the hand contributes 123–133 µJ of work",
            "on this point. In the final 0.1 ms its contribution is",
            "zero. Material and drag then add about 82 µJ. Over half a",
            "second hand work is negative. Self-contact absorbs energy",
            "on the watched point in each tabulated window. None of",
            "these terms establishes the energy balance of the complete",
            "sheet. The six-point neighborhood contains about 142–144 µJ",
            "at the proposed stop, of which this point has about 128 µJ.",
            "The minimum area ratio over its incident triangles exceeds",
            "0.93 throughout both buffers. This rules out local collapse",
            "in the observed samples. Check the loaded fingertip region,",
            "released contact energy and stretch on those triangles",
            "before attributing the guard to a real material effect.","",
            "Replay with `bash scripts/gpu-run.sh replay ID` using the",
            "IDs below or in the attempt table. Regenerate with",
            "`python -m scripts.edge_report`. No intervention, continued",
            "trajectory or physical validation is inferred.",""]
    return "\n".join(lines+device_report(g["rejectstep"]+g["edgework"])+sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        style()
        g=groups(INPUTS)
        a,b=results(g)
        write_table(E/"edge.csv",a)
        write_table(E/"edge_bins.csv",b)
        plot(g)
        (E/"edge.md").write_text(report(g))
