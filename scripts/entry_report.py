"""Paired whole-machine tests of spoon purchase, dish entry and load transfer."""
from collections import Counter

import numpy as np

from scripts.cloth_report import E,groups,sources,style,save,plt,write_table
from scripts.route_report import entry
from robot.storage import Budget

INPUTS="stowroute shortstow shortrooms rimreach rimrooms rimpath stemcheck lipstart liprooms landseat landclock landrooms endfilm"
BATCHES=INPUTS.split()
SIZES=(30,30,60,12,24,24,8,12,16,16,4,8,9)


def detail(r):
    c,m=r["initial"],r["metrics"]
    a=m.get("support_audit",{})
    log=m.get("landing",{}).get("samples",[])
    peak=a.get("peak_N")
    return dict(**entry(r,r["batch"]),end={"ab":"R2","a":"Mixed","":"R8"}[c.get("short_end","")],
                hz=int(round(1./c.get("dt",.00025))),aligned=int(c.get("align",False)),
                along=int(c.get("along",False)),shallow=int(c.get("shallow",False)),
                control=c.get("landing",""),**{k:a.get(k) for k in ("before_N","peak_N","phase","t_peak","over_ms")},
                trimmed_mm=log[-1][2] if log else None,unloaded_N=log[-1][1] if log else None,
                screened=(int(peak<=10 and not r["events"]) if peak is not None else 0 if not m["executed"] else None))


def subset(rows,*groups,**conditions):
    return [r for r in rows if (not groups or r["program"] in groups) and all(r[k]==v for k,v in conditions.items())]


def results(g):
    assert [len(g[k]) for k in BATCHES]==list(SIZES)
    out=[]
    identity={}
    for batch in BATCHES[:-1]:
        for r in g[batch]:
            z=detail(r)
            if batch in BATCHES[:3] and z["task"] not in ("bowl","plate","spoon"):
                continue
            assert r["interventions"]==0 and not r["retries"]
            key=(z["task"],z["cell"],z["seed"])
            assert identity.setdefault(key,z["room"])==z["room"]
            assert (z["peak_N"] is not None)==bool(r["initial"].get("load_audit") and z["executed"])
            out.append(z)
    for row in subset(out,"landclock","stemcheck",hz=8000):
        base="landseat" if row["program"]=="landclock" else "stemcheck"
        original,=subset(out,base,hz=4000,task=row["task"],mode=row["mode"],end=row["end"],control=row["control"])
        assert original["screened"]==row["screened"]
        if row["task"]=="spoon":
            assert all(abs(original[k]-row[k])<1. for k in ("end_mm","drift_mm"))
    return out


def panel(rows):
    style()
    f,(a,b)=plt.subplots(1,2,figsize=(11.7,5.45),gridspec_kw={"width_ratios":[1.,1.2]})
    f.subplots_adjust(left=.122,right=.961,top=.723,bottom=.21,wspace=.51)
    f.text(.045,.91,"Where the tool makes contact matters",fontsize=18,weight="bold")
    f.text(.045,.838,"Same outboard robot   /   Empty hands   /   Known nominal scene   /   4 kHz",fontsize=11)
    a.set_title("Spoon motion inside the grip",loc="left",pad=13)
    for i,(name,end) in enumerate(zip(("stowroute","shortstow","stemcheck"),("R8","R2","R2"))):
        for j,(mode,color) in enumerate(zip("ME",("#13736c","#4b569c"))):
            r,=subset(rows,name,task="spoon",mode=mode,end=end,hz=4000)
            x=r["drift_mm"]
            a.barh(i*2+(j-.5)*.54,x,height=.48,color=color,label=("Reference","Control")[j] if not i else None)
            a.text(1.2*x,i*2+(j-.5)*.54,f"{x:.2f}",va="center",fontsize=9,color=color)
    a.set_xscale("log")
    a.set_xlim(.085,540.)
    a.set_yticks([0,2,4],["R8 scoop","R2 scoop","R2 handle"])
    a.invert_yaxis()
    a.set_xticks([.1,1.,8.,100.],["0.1","1","8","100"])
    a.axvline(8.,ls="--",color="#b05030",lw=1.1)
    a.set_xlabel("Peak drift in mm · log scale")
    a.legend(loc="lower right",frameon=False,fontsize=9)
    b.set_title("Two-hand dish contact",loc="left",pad=13)
    names=["Deep","Shallow","Staged","Feedback"]
    for i,(batch,control) in enumerate(zip(("rimpath","lipstart","landseat","landseat"),("","","staged","wrist"))):
        s=subset(rows,batch,along=1,control=control,end="R2")
        assert len(s)==4
        for j,(task,offset,color) in enumerate((("bowl",-.145,"#14716d"),("plate",.145,"#9c5428"))):
            vals=[v["peak_N"] for v in s if v["task"]==task]
            b.plot(vals,[i+offset]*2,color=color,linewidth=2.,solid_capstyle="round")
            for k,v in enumerate(vals):
                b.scatter(v,i+offset,s=42,marker=("o","D")[k],color=color,zorder=3,
                          label=task.title()+"  "+("M","E")[k] if not i else None)
    b.axvline(10.,ls="--",color="#ae4828",lw=1.1)
    b.set_xscale("log")
    b.set_xlim(5.,280.)
    ticks=[5,10,20,50,100,200]
    b.set_xticks(ticks,list(map(str,ticks)))
    b.set_ylim(3.49,-.51)
    b.set_yticks(np.arange(4),names)
    b.legend(fontsize=9,frameon=False,loc="lower right",handlelength=1.)
    b.set_xlabel("Peak excess support force in N · log scale")
    f.text(.045,.046,"Dashed lines show the 8 mm slip gate and 10 N load screen. Deep entry uses the original depth along the wall. M and E share a start.",size=9)
    save(f,"entry")

def report(g,rows):
    assert len(rows)==148
    fixed=subset(rows,"landseat",control="staged")
    loop=subset(rows,"landseat",control="wrist")
    def error(values):
        return np.mean([abs(v["unloaded_N"]-3) for v in values])
    for a,b in zip(fixed,loop,strict=True):
        assert a["phase"]==b["phase"]=="Grip"
        assert a["peak_N"]==b["peak_N"] and a["screened"]==b["screened"]
    for k in ("staged","wrist"):
        assert sum(r["screened"] for r in subset(rows,"landseat",control=k))==4
    assert all(r["phase"]=="Place" and r["peak_N"]>10. for r in subset(rows,"lipstart"))
    assert all(r["passed"] for r in subset(rows,"rimrooms",task="spoon",end="R2"))
    assert all(not r["passed"] for r in subset(rows,"stemcheck",end="R8"))
    out=["# G5c–f · A spoon handle, a dish wall and a support","",
         "The straight handle with 2 mm fingertips resolves this utensil case. With the "
         "same fingers, both arms can lift, rotate, place and release the nominal bowl "
         "under the excess load screen. The plate still crosses the screen with realistic "
         "execution limits. The peak now occurs as the fingers close. Keep the load exclusions.",
         "","![Matched grip and pressure tests](figures/entry.svg)","",
         "[148 comparison rows](entry.csv) include repeats, time refinements and selected "
         "G4–5b controls. These are development starts. All free objects start on ordinary "
         "surfaces. M is the simulated reference and E adds execution errors. Both know the room.",
         "","## Utensil","",
         "The R8 scoop approach left the spoon behind. Its reported displacement includes "
         "the subsequent empty motion. R2 on the scoop transported the spoon but missed "
         "the 8 mm limit in M and E. The same end on the straight handle kept drift "
         "below 0.18 mm at both time steps in both modes. R8 failed on the handle four times.",
         "","| Contact | Mode | Rate, Hz | Lift, mm | Drift, mm | End error, mm | Result |",
         "|---|---|---:|---:|---:|---:|---|"]
    for r in subset(rows,"stowroute","shortstow","stemcheck",task="spoon"):
        grip=r["end"]+(" handle" if r["aligned"] else " scoop")
        out.append(f"| {grip} | {r['mode']} | {r['hz']} | {r['rise_mm']:.2f} | {r['drift_mm']:.2f} | "
                   f"{r['end_mm']:.2f} | {'pass' if r['passed'] else 'fail'} |")
    out.extend(["","Halving the step changed successful end error by at most 0.007 mm. "
                "R2 on the handle passed 4/4 M development requests compared with 2/4 on the scoop. "
                "An ordinary spoon still needs a dry physical trial. Include the scoop as a difficult control.",
                "","## Dishes","",
                "A static open-hand query in `scripts.lip_trials.witness` found 3.56 mm "
                "overlap at the nominal bowl. Sliding down the wall left the wide heel in "
                "the way. A shallower insertion, a 3 mm inset and a wider open aperture "
                "cleared this pose with both end shapes. This is a geometric diagnostic.",
                "","A pass in the last column needs all task gates and at most 10 N excess. "
                "The summed contact normals between the article and support, less modeled "
                "weight, are sampled every 5 ms from 300 ms onward. This is an engineering "
                "screen with no physical damage calibration. Never interpret it as a safe "
                "limit for glass or ceramic. The original program score is preserved.",
                "","| Condition | Requests | Simulated | Task passes | Peak range, N | With screen |",
                "|---|---:|---:|---:|---:|---:|"])
    for name,batch,kwargs in (("Deep, vertical","rimpath",dict(along=0)),
                              ("Deep, along wall","rimpath",dict(along=1)),
                              ("Shallow","lipstart",{}),
                              ("Staged","landseat",dict(control="staged")),
                              ("Wrist","landseat",dict(control="wrist")),
                              ("Wrist, R2, 8 kHz","landclock",{}),
                              ("Varied, shallow R2","liprooms",dict(end="R2")),
                              ("Varied, wrist R2","landrooms",{})):
        z=subset(rows,batch,**kwargs)
        peaks=[r["peak_N"] for r in z if r["executed"]]
        out.append(f"| {name} | {len(z)} | {len(peaks)} | {sum(r['passed'] for r in z)} | "
                   f"{min(peaks):.2f}–{max(peaks):.2f} | {sum(r['screened'] for r in z)} |")
    out.extend(["","Deep and shallow rows include a mixed pair as well as two symmetric sets. "
                "Staging and feedback use only the symmetric sets. All shallow nominal peaks occurred "
                "during placement. Staging the final 6.5 mm of descent moved the peak to grip closure "
                "on all 16 repeats. The two hand settings gave the following results.",
                "","| Ends | Item | Mode | Peak, N | Over 10 N, ms | Final Z trim, mm | End error, mm | Admissible |",
                "|---|---|---|---:|---:|---:|---:|---|"])
    for v in loop:
        out.append(f"| {v['end']} | {v['task']} | {v['mode']} | {v['peak_N']:.2f} | {v['over_ms']:.0f} "
                   f"| {v['trimmed_mm']:.3f} | {v['end_mm']:.2f} | {'yes' if v['screened'] else 'no'} |")
    out.extend(["",f"Mean absolute error of the last logged wrist estimate relative to the 3 N unloading "
                f"request fell from {error(fixed):.2f} to {error(loop):.2f} N. This signal is internal "
                "to the controller. Independently scored excess peaks and pass counts were unchanged by "
                "feedback. Use it to manage height variation only if later tests justify the sensor.",
                "","Halving the R2 feedback step kept all four nominal decisions. The largest changes "
                "were 0.287 N in peak, 0.006 mm in drift and 0.011 mm in end error, rounded up. "
                "The E plate exceeded the limit for 15 ms at each rate. Contact peaks between 5 ms "
                "samples remain unresolved.",
                "","Across the eight R2 wrist M development requests, four were infeasible before execution. "
                "The shifted plate hit the support with the guide and incurred a 131.18 N excess. The "
                "familiar bowl at a different start exceeded the screen by 0.15 N. Check full housing "
                "clearance, grip direction and room for lift before further material changes.",
                "","## Uninterrupted simulation recordings","",
                "The [frame and hash index](endfilm.json) identifies the local movies and numeric traces. "
                "All repeated inputs, physical metrics, failure times and final states match. With a load "
                "audit the display retains the maximum through the current frame. Each file starts at zero.",
                "","| File stem | Original | Item | Mode | Duration, s | Task | Load screen |",
                "|---|---|---|---|---:|---|---|"])
    from scripts.home_film import selected
    for r,orig in zip(g["endfilm"],selected("endfilm",g),strict=True):
        z=detail(r)
        flag="unscored" if z["peak_N"] is None else ("excluded" if z["peak_N"]>10. else "within")
        out.append(f"| {r['id'][:12]} | {orig['id']} | {z['task']} | {z['mode']} | "
                   f"{r['graphics']['samples']/20:.2f} | {r['outcome']} | {flag} |")
    out.extend(["","Regenerate with `python -m scripts.entry_report`. For the spoon, "
                f"`python -m robot.run replay {g['rimreach'][11]['id']}`. "
                "The source counts retain every parent trial, including actions outside this comparison. "
                "Recording repeats are excluded from the comparison.", "",*sources(g)])
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(25_000_000):
        g=groups(INPUTS)
        rows=results(g)
        notes=report(g,rows)
        write_table(E/"entry.csv",rows)
        panel(rows)
        (E/"entry.md").write_text(notes)
