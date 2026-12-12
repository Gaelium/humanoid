"""Motor and contact timing, F30d and F32b–i. Preserve unsuccessful and mistimed cases."""
from collections import Counter
import numpy as np

from scripts.cloth_report import groups,write_table,E,COLORS,sources,plt,save,style
from scripts.bridge_report import trial
from scripts.motor_report import rate
from robot.storage import Budget
from scripts.probe_rate import select

INPUTS="packten packfourteen jawfree jawcurrent jawtime jawplan jawtouch jawrefine jawclock jawslow jawwork rimrate rimlight rimstep rimbound"
READINGS="speed_mm_s rms_Nm peak_Nm curve max_mm asymmetry_mm peak_W peak_pwm limited_ms max_error_mm_s".split()
TRIGGER="early_fast_mm early_peak_s onset_s onset_speed_mm_s button_mm compress_mm preload_gap_mm probe_contacts".split()
RIM="guide_mm guide_N guide_ms guide_s bound_mm bound_s contact_N contact_ms contact_mm contact_s peak_at_s".split()


def peak(r,k):
    return max((a[k] for a in r["metrics"].get("jaw_drive",{}).values() if k in a),default=None)


def normal(m):
    """Per-side normal RMS in the sampled carry, per-site extrema at 200 Hz."""
    if not m.get("motion") or not m.get("drive"):
        return None,None
    start,end=m["motion"][0][0],m["motion"][-1][0]
    a=np.array([z[-2:] for z in m["drive"] if start<=z[0]<=end])
    return np.sqrt(np.mean(a**2,axis=0)),np.array(m["normal_peak_N"])


def mark(r):
    return r["batch"]=="jawtime" and r["case"] in range(3,8)


def entry(r):
    c,m=r["initial"],r["metrics"]
    tag=c.get("jaw_clock",{})
    patch=m.get("rim",{})
    rms,p=normal(patch)
    expected,measured=(m.get(k) for k in ("expected_mm_s","steady_mm_s"))
    d=dict(id=r["id"],batch=r["batch"],case=r["case"],mode=r["mode"],seed=r["seed"],
           outcome=r["outcome"],events=" ".join(r["events"]),prior=" ".join(m.get("prior_flags",{})),
           exclude_time=mark(r),dt=c.get("dt",.001),transmission=c.get("transmission"),request=c.get("request"),
           route=trial(r)["route"] if c.get("origin_batch") else "free",
           probe_cap=c.get("probe_cap"),period=tag.get("period"),feedback=tag.get("feedback"),
           cutback_mm=c.get("cutback",0.)*1000,wait_s=c.get("jaw_wait",0.),
           expected_mm_s=expected,steady_mm_s=measured,free_peak_mm_s=m.get("speed_mm_s"),
           slip_mm=m.get("slip_mm"),rim_rms_N=None if rms is None else max(rms),
           peak_site_N=None if p is None else p.max())
    d.update({"drive_"+k:peak(r,k) for k in READINGS})
    d.update({k:m.get(k) for k in TRIGGER})
    d.update({k:patch.get(k) for k in RIM})
    for j,key in enumerate(("backing_Ns","strip_Ns","nose_Ns")):
        d[key]=np.sum(patch["normal_impulse_Ns"],axis=0)[j] if "normal_impulse_Ns" in patch else None
    return d


def repeat(g):
    return list(zip(g["rimrate"][14:16]+g["rimstep"][6:],g["rimstep"][:6],strict=True))


def compare(a,b):
    assert a["initial"]|dict(dt=.000125)==b["initial"]
    m,n=a["metrics"],b["metrics"]
    p,q=m["rim"],n["rim"]
    errors=[abs(m["slip_mm"]-n["slip_mm"]),abs(p["guide_mm"]-q["guide_mm"])]
    bounds=[1.,1.]
    flags=[]
    if a["events"] or b["events"]:
        flags.append("task")
    for x,y,label in zip(normal(p),normal(q),("RMS","peak"),strict=True):
        diff=np.abs(x-y)
        if np.any(diff>np.maximum(1.,.20*np.abs(y))):
            flags.append(label)
        errors.append(diff.max())
    errors.append(max(abs(m["jaw_drive"][k]["speed_mm_s"]-n["jaw_drive"][k]["speed_mm_s"]) for k in "ab"))
    for i,label,bound in [(0,"slip",bounds[0]),(1,"gap",bounds[1]),(4,"speed",2.)]:
        if errors[i]>bound:
            flags.append(label)
    return errors,flags


def sensitivity(rows):
    by_key={}
    for r in rows:
        by_key.setdefault((r["seed"],r["mode"]),[]).append(r)
    errors=[]
    for key,x in by_key.items():
        assert len(x)==3 and {r["initial"].get("dt",.001) for r in x}=={.001,.0005,.00025}
        changed=len({tuple(r["events"]) for r in x})>1
        span=[]
        for k in ("early_fast_mm","compress_mm","onset_speed_mm_s"):
            z=[r["metrics"].get(k) for r in x]
            span.append(np.ptp(z) if None not in z else None)
        errors.append((changed,span))
    worst=[max((x[i] for _,x in errors if x[i]!=None),default=None) for i in range(3)]
    stable=sum(not changed and all(q is not None and q<=t for q,t in zip(x,(.10,.25,2.)))
               for changed,x in errors)
    return worst,f"{stable}/{len(errors)}"


def fmt(x):
    return f"{x:.3f}" if x is not None else "—"


def plot(g):
    fig,(a,b)=plt.subplots(1,2,figsize=(12,5.4),width_ratios=[1.,1.08])
    fig.subplots_adjust(left=.08,right=.983,wspace=.32,bottom=.22,top=.75)
    fig.text(.04,.914,"Two different clocks change the outcome",weight="bold",fontsize=17)
    fig.text(.04,.838,"Trigger motion with a 22% approach ceiling   /   heavy wet plate 23001 on the full-width grip")
    for j,label in enumerate(("1 ms feedback","5 ms feedback")):
        data=g["jawclock"][9*j:9*(j+1)]
        for idx in range(3):
            a.plot([.25,.5,1.],[r["metrics"]["early_fast_mm"] for r in data[idx::3][::-1]],
                   color=COLORS[j],marker=["o","D","s"][idx],label=label if idx==0 else None,ms=5.,lw=1.)
    a.axhline(1.8,ls="--",color="#5c6371",lw=1.)
    a.set(ylim=(1.29,2.29),xticks=[.25,.5,1],xticklabels=["0.25","0.50","1"],xlabel="Integration step (ms)",ylabel="Peak early travel (mm)")
    a.legend(fontsize=9,frameon=False,ncol=2,loc="upper center",bbox_to_anchor=(.5,1.04))
    for j,(r,label) in enumerate(((g["rimrate"][0],"1 ms"),(g["rimrate"][12],"0.5 ms"),
                                  (g["rimrate"][14],"0.25 ms"),(g["rimstep"][0],"0.125 ms"))):
        z=np.array(r["metrics"]["rim"]["motion"])
        b.plot(z[:,0],np.linalg.norm(z[:,1:4],axis=1),color=COLORS[(1,3,2,0)[j]],label=label,
               lw=1.85,ls="--" if j==3 else "-")
    b.axhline(10.,ls="--",color="#5c6371",lw=1.)
    b.set(xlabel="Time from cycle start (s)",ylabel="Relative motion (mm)",ylim=(-1,19.))
    b.legend(frameon=False,fontsize=9,loc="upper right",ncol=2)
    for ax in (a,b):
        ax.set_axisbelow(True)
        ax.grid(alpha=.17)
    fig.text(.04,.044,"Both studies use a low-inertia rack. The 1 ms transfer failed beyond the chart range. The motor clock on the right stays at 1 ms.",fontsize=9)
    save(fig,"rack")


def results(g):
    plot(g)
    write_table(E/"rack.csv",[entry(r) for rows in g.values() for r in rows])
    notes="""# Timing changes both pickup and carry

These are **model diagnostics**. The assumed drive inertia was much
too small to reproduce the [pendulum tests](pendulum.md). The
hand's modeled low inertia and back-EMF compensation can conceal
problems with continued grip and impact. Keep all numerical failures
and censored transfers.

![Integration and motor clock effects](figures/rack.svg)

## F30d · geometric follow-up

The original force source moves too quickly. Use its two stepped
pads to locate collisions only. The 10 mm lip passed 58/60 simulated
attempts. Unloads 34 and 35 touched the plate with the guide behind
the palm. The 14 mm lip passed 60/60 on the same inputs. The
[full-width face](package.md) also cleared 60/60.

## F32b · free motion

The split command applies damping separately at each linked
slider. A common tendon puts the damping on their mean. Each
group includes three integration rates.

| Drive | Request N | Pass | Peak mm/s | Steady min–max mm/s | Worst steady error mm/s |
|---|---:|---:|---:|---:|---:|""".splitlines()
    assert (rate(g["packten"]),rate(g["packfourteen"]))==("58/60","60/60")
    for x,y in zip(g["packten"],g["packfourteen"],strict=True):
        assert x["initial"]|dict(cutback=.014)==y["initial"]
    for mech in ("pair","tendon"):
        for request in (1.07,12.,36.):
            x=[r for r in g["jawfree"] if r["initial"]["transmission"]==mech and r["initial"]["request"]==request]
            steady=[r["metrics"]["steady_mm_s"] for r in x]
            peak_v=max(r["metrics"]["speed_mm_s"] for r in x)
            err=max(abs(r["metrics"]["steady_mm_s"]-r["metrics"]["expected_mm_s"]) for r in x)
            notes.append(f"| {mech} | {request:g} | {rate(x)} | {peak_v:.3f} | "
                         f"{min(steady):.3f}–{max(steady):.3f} | {err:.4f} |")
    old=g["jawcurrent"]
    good=g["jawtime"][:3]+g["jawplan"]+g["jawtime"][8:]
    notes+=["","## F32b–c · change only time at rest","",
            "With voltage limits only "+rate(old)+" completed on the old schedule.",
            "Adding 0.65 s at each opening and at each non-probe closure",
            "gave "+rate(good)+". Use the five corrected planner runs in place of",
            "jawtime 3–7. Those five inputs did not propagate the requested",
            "timing to the active kitchen reference. Their attempt rows",
            "remain marked in the CSV and in the original counts.","",
            "| Route | Seed | Mode | Original clock | Extra dwell | Corrected source |",
            "|---|---:|---|---|---|---|"]
    code=lambda r:r["events"][0] if r["events"] else "pass"
    for x,y in zip(old,good,strict=True):
        assert y["initial"]==x["initial"]|dict(jaw_wait=.65)
        notes.append(f"| {trial(x)['route']} | {x['seed']} | {x['mode']} | {code(x)} | {code(y)} | {y['id']} |")
    notes+=["","The table shows the first recorded flag. See the CSV for all",
            "flags including those prior to a tactile stop. On E 23001,",
            "jawplan 4, held slip and grip loss preceded a safe abort.","",
            "## F32c–g · avoid a premature press","",
            "The first comparison changes the upper voltage limit only,",
            "at a 1 ms step. Early travel must stay below 1.8 mm.","",
            "| Approach ceiling | Passed | Max early mm | Max onset speed mm/s | Min compression mm |",
            "|---:|---:|---:|---:|---:|"]
    at=lambda key,r:r["metrics"][key]
    assert select()==.22
    for i in range(0,24,6):
        x=g["jawtouch"][i:i+6]
        notes.append(f"| {x[0]['initial']['probe_cap']:.0%} | {rate(x)} | "
                     f"{max(at('early_fast_mm',r) for r in x):.3f} | "
                     f"{max(at('onset_speed_mm_s',r) for r in x):.2f} | {min(at('compress_mm',r) for r in x):.2f} |")
    notes+=["","With the chosen 22% limit and longer release the three full stick",
            "commands completed. Compare 1, 0.50 and 0.25 ms integration below.",
            "For the first two rows the feedback clock follows the integrator.",
            "Others hold the motor clock fixed. Test all three steps for each",
            "start. Require the same flags, ranges ≤0.1 mm early travel,",
            "≤0.25 mm aperture change and ≤2 mm/s onset velocity. Report",
            "maxima of ranges on complete triplets only. Missing values block",
            "agreement. Agreement alone can include repeated failures.","",
            "| Ceiling | Period ms | Feedback | Passes | Within tolerance | Δ early mm | Δ compression mm | Δ onset mm/s |",
            "|---:|---:|---|---:|---:|---:|---:|---:|"]
    blocks=[[r for r in g["jawtouch"]+g["jawrefine"] if r["initial"]["probe_cap"]==cap] for cap in (.79,.22)]
    blocks.extend(g[k][j:j+9] for k in ("jawclock","jawslow") for j in range(0,len(g[k]),9))
    for x in blocks:
        delta,count=sensitivity(x)
        c=x[0]["initial"]
        clock=c.get("jaw_clock",{})
        interval=f"{clock['period']*1000:g}" if clock else "step"
        notes.append(f"| {c['probe_cap']:.0%} | {interval} | {clock.get('feedback','exact')} | {rate(x)} | {count} | "
                     +" | ".join(fmt(u) for u in delta)+" |")
    notes+=["","At 22% and a fixed 5 ms period no attempt passed. With more",
            "time and less voltage, "+rate(g["jawslow"])+" passed but repeatability across",
            "integration rates remained unresolved. The coarse register can",
            "leave the output below a velocity count and stall pickup.",
            "The current sensing, speed register and control bandwidth of",
            "a real motor remain to be measured.",""]
    wet(g,notes)
    notes+=["[CSV and run IDs](rack.csv) · [Protocol](../paper/experiments.md).",
            "Run `python -m scripts.rack_report`. Timings and censored",
            "histories are stored in the individual JSON lines.","",*sources(g)]
    (E/"rack.md").write_text("\n".join(notes)+"\n")


def wet(g,notes):
    notes+=["## F32f–i · keep the plate in view","",
            "The 1 ms motor period stays fixed as integration steps change.",
            "The heavy 23001 M transfer on the full face lost the plate at",
            "1 ms. Its displacement decreased from 13.09 mm at 0.50 ms",
            "to 0.66 mm at 0.25 ms. E stopped early at 1 ms. Its",
            "incomplete transfer has no final slip score.","",
            "| Run | Seed | Mode | Lip mm | Step ms | First flag | Drift mm | Guide mm | Backing N s | Strip N s | Nose N s |",
            "|---|---:|---|---:|---:|---|---:|---:|---:|---:|---:|"]
    for r in g["rimlight"]+g["rimrate"][:16]+g["rimstep"]:
        x=entry(r)
        notes.append(f"| {r['batch']} {r['case']} | {r['seed']} | {r['mode']} | {x['cutback_mm']:g} | "
                     f"{x['dt']*1000:g} | {(r['events'] or ['pass'])[0]} | "+" | ".join(fmt(x[k]) for k in
                     ("slip_mm","guide_mm","backing_Ns","strip_Ns","nose_Ns"))+" |")
    notes+=["","Zero lip denotes a full-width face. The impulses sum both jaws",
            "over the sampled carry. During a loss, a large displacement",
            "measures separation after release as well as initial slip.","",
            "### Compare 0.25 ms against 0.125 ms","",
            "Apply 1 mm to drift and guide gap, 2 mm/s to speed. For force",
            "use the larger of 1 N and 20% of each fine value. Compare",
            "per-side RMS on the saved 10 Hz hold samples and per-side,",
            "per-surface peaks from the 200 Hz sampler. Report the largest",
            "absolute change in each family. None of these summaries",
            "bounds a faster impulse between samples.","",
            "| Coarser run | Finer rimstep | Drift mm | Gap mm | RMS N | Peak N | Speed mm/s | Disagreement |",
            "|---|---:|---:|---:|---:|---:|---:|---|"]
    for x,y in repeat(g):
        change,flags=compare(x,y)
        notes.append(f"| {x['batch']} {x['case']} | {y['case']} | "+" | ".join(fmt(q) for q in change)
                     +" | "+(", ".join(flags) or "none")+" |")
    x,y=g["rimrate"][16],g["rimbound"][0]
    assert x["events"]==y["events"] and x["assets_sha256"]==y["assets_sha256"]
    assert x["metrics"]["slip_mm"]==y["metrics"]["slip_mm"]
    q=y["metrics"]["rim"]
    notes+=["","### Contact versus unreliable penetration depth","",
            f"Case {x['id']} uses the unbounded velocity law",
            f"for diagnosis. {y['id']} logged the same",
            f"{y['metrics']['slip_mm']:.3f} mm drift, identical MJCF digest and flags.",
            f"The geometry query reported {q['guide_mm']:.2f} mm once at",
            f"{q['guide_s']:.3f} s. Analytic projections instead reached",
            f"{q['bound_mm']:.4f} mm at {q['bound_s']:.3f} s. The deepest solver",
            f"contact was {q['contact_mm']:.4f} mm at {q['contact_s']:.3f} s,",
            f"with {q['contact_ms']:.0f} ms accumulated loaded contact and",
            f"{q['contact_N']:.2f} N peak. Reject the depth estimate and retain",
            "the collision. Check every step for loaded contact and require",
            "positive support clearance at 200 Hz on the new transmission.",""]


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        style()
        results(groups(INPUTS))
