"""F36q. Keep the ideal spring press, contact and material checks separate."""
from itertools import combinations
import numpy as np

from robot.storage import Budget
from scripts import seat_report as stop,midcloth_report as grip,phase_trials
from scripts.cloth_report import E,plt,groups,sources,device_report,save,write_table,style,COLORS
from scripts.drive_sample import high,low,count

INPUTS="earlystop kneegear earlycuda rackpick midcloth earlycloth"
NEW="earlycuda earlycloth"
NAMES=("Staged A","Middle A","Early A","Middle B","Early B")


def shaft(g):
    found=[]
    for x,y,c,h in zip(g["earlystop"],g["earlycuda"],phase_trials.stops(),g["kneegear"],strict=True):
        row=stop.evaluate(y,c)
        assert y["initial"]==dict(x["initial"],device="cuda:0")
        assert y["initial"]==dict(h["initial"],series=dict(h["initial"]["series"],spring="early"))
        assert y["assets_sha256"]==x["assets_sha256"]!=h["assets_sha256"]
        assert x["events"]==y["events"]
        row.update(cpu=x["id"],middle=h["id"],shift_um=c["shift_um"],middle_events=" ".join(h["events"]))
        for k in stop.METHOD:
            m=y["metrics"]["seat"][k]
            assert m["lo_N"]-1.e-6<=row[k+"_seat_N"]<=m["hi_N"]+1.e-6
            assert (m["changes"]==0)==(len(m["registers"])==1)
            change=stop.contrast(x,y,k)
            assert not change["issues"]
            row[k+"_device_bound_mm"]=change["enclosure_mm"]
            row[k+"_device_N"]=change["delta_N"]
            for field in ("seat_N","max_N","touch_ms","last_ms","shaft_peak","slide_peak","final_mm"):
                row[k+"_from_middle_"+field]=row[k+"_"+field]-h["metrics"][k][field]
        found.append(row)
    return found


def observe(r,g):
    a=grip.observe(r,g)
    c=r["initial"]
    a.update(method=c["series"]["spring"].title()+" "+c["jaw_tags"].upper())
    return a


def results(g):
    data={}
    for b,seq in (("midcloth",grip.spring_transfer.pinch()),("earlycloth",phase_trials.loads())):
        assert [r["initial"] for r in g[b]]==list(seq)
        for r in g[b]:
            row=observe(r,g)
            key=row["case"],row["method"],row["level"]
            assert key not in data
            data[key]=(r,row)
    tests=[]
    sites=[]
    def join(case,u,i,v,j,tag):
        a,x=data[case,u,i]
        b,y=data[case,v,j]
        if i==j:
            assert a["assets_sha256"]==b["assets_sha256"]
            c=a["initial"]
            if u==v or tag=="Slot":
                assert b["initial"]==dict(c,jaw_tags="b")
            else:
                assert b["initial"]==dict(c,series=dict(c["series"],spring="early"))
        row=grip.mesh_report.check(x,y,tag)
        row.update(before=u,after=v,grid_before=x["grid"],grid_after=y["grid"],
                   same_source=a["code_sha256"]==b["code_sha256"],
                   source_before=a["code_sha256"],source_after=b["code_sha256"])
        tests.append(row)
        for k in grip.sites_report.SET:
            values=grip.sites_report.compare(a,b,k,(i,j))
            sites.append(dict(**values,before=u,after=v,comparison=tag))
    for k in grip.SELECTED:
        for i,j in combinations(range(3),2):
            join(k,"Early A",i,"Early A",j,{(0,1):"Samples",(0,2):"Mesh",(1,2):"Both"}[i,j])
        for j in range(3):
            for source in NAMES[:2]:
                join(k,source,j,"Early A",j,source.split()[0])
        join(k,"Early A",1,"Early B",1,"Slot")
        join(k,"Middle B",1,"Early B",1,"Middle")
    assert len(data)==44 and len(tests)==44 and len(sites)==132
    return [x for r,x in data.values()],tests,sites


def plot(g):
    z,_,sites=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.45,7.6))
    fig.subplots_adjust(left=.076,right=.971,bottom=.151,top=.781,wspace=.20,hspace=.37)
    fig.text(.033,.932,"Lift, grip drift and load on the same pieces of cloth",weight="bold",fontsize=16.)
    fig.text(.033,.875,"Guided center pinch   /   240 × 180 mm flat dry pieces   /   96 kHz   /   36 or 22 mm opening   /   all attempts",fontsize=9.8,color="#455d6b")
    for ax,name,key in zip(axes.flat,("Upper mass lifted ≥25 mm (%)","Nearby patch displacement (mm)",
                                   "Peak pressure (kPa)","Peak spring force (N)"),
                           ("raised_pct","slide_mm","pressure_kPa","spring_N"),strict=True):
        for i,method in enumerate(NAMES):
            pool=[r for r in z if r["method"]==method]
            x=[grip.SELECTED.index(r["case"])*3+r["level"]+.157*(i-2) for r in pool]
            y=[r[key] if r[key] is not None else -.5 for r in pool]
            ax.scatter(x,y,s=25,c=COLORS[i],marker="oD^sv"[i],label=method,alpha=.91,zorder=3)
        if key=="slide_mm":
            ax.axhline(12.,ls="--",c="#9b4924",lw=1.)
        for h in (2.5,5.5,8.5):
            ax.axvline(h,lw=.7,ls=":",color="#81949d")
        ax.set(xticks=(1,4,7,10),xticklabels=grip.TITLES,xlim=(-.55,11.55))
        ax.tick_params(axis="x",labelsize=9)
        ax.set_title(name,loc="left",fontsize=11.)
    fig.legend(*axes.flat[0].get_legend_handles_labels(),ncol=5,loc="upper right",bbox_to_anchor=(.98,.863),frameon=False,fontsize=9.)
    fig.text(.033,.049,"Each group reads left to right    10 mm Q2   /   10 mm Q4   /   5 mm Q2. Slot B uses Q4 only. A mark below zero means no patch. Dashed line marks 12 mm.",
             fontsize=8.9,color="#455d6b")
    save(fig,"early_pick")

def report(g):
    press=shaft(g)
    rows,changes,sites=results(g)
    a=[r for r in rows if r["batch"]=="earlycloth"]
    double=[r for r in a if r["layers"]==2]
    assert len(a)==count(a,"strict_pass")==16 and len(double)==8
    assert len(press)==count(press)==48
    assert all(not r["numerical"] for r in a)
    def change(z,k):
        return max(abs(q[k]) for q in z)
    lines=["# F36q · same spring at a stop and in a guided lift","",
        "![Height, displacement, pressure and load](figures/early_pick.svg)","",
        "All 16 Early lifts clear the individual checks. None",
        "of the four pressure-only refinements or four mesh-only",
        "refinements meets the full agreement rule. The paired",
        "slot changes agree 4/4. Retain the success and the",
        "failed convergence checks together.","",
        "## What was moved","",
        "One 240 × 180 mm rectangular dry piece starts flat,",
        "alone or on another flat piece. The table is continuous.",
        "The two fingers begin clear and gather from above at a",
        "known center. The palm follows a prescribed motion. The",
        "M1 model drives the paired slides through the idealized",
        "Early spring, 100 µm encoder and delayed updates. This",
        "is the 155 mm hand with the earlier 44 mm stepped tip or",
        "the full rounded control. No slot, fastener, pre-lifted",
        "corner, particle attachment or perception model. A and",
        "B here denote serial read order, independent of autonomy.","",
        "Measure each run through holding, opening and retreat.",
        "The mass column uses the minimum share of the top piece",
        "at least 25 mm above its initial low point during the hold.",
        "The first displacement score tracks the 90th percentile",
        "motion of nodes within 2 mm of contact at 2.08 s relative",
        "to the finger midpoint. Nodes need not carry load. The",
        "last column gives peak vertical rise of the lower piece.","",
        "| Start | Grid | Slot | Mass (%) | Drift (mm) | Peak spring (N) | Pressure (kPa) | Lower rise (mm) |",
        "|---|---|---|---:|---:|---:|---:|---:|"]
    for r in a:
        title=grip.TITLES[grip.SELECTED.index(r["case"])]
        lift="—" if r["layers"]==1 else f'{r["lower_rise_mm"]:.3f}'
        lines.append(f'| {title} | {r["grid"]} | {r["method"][-1]} | {r["raised_pct"]:.2f} | '+
                     f'{r["slide_mm"]:.3f} | {r["spring_N"]:.3f} | {r["pressure_kPa"]:.2f} | {lift} |')
    lines+=["",
        f'All eight two-piece runs report a peak lower finger load',
        f'of {high(double,"lower_touch_N"):.6f} N or less. Peak lower rise is {high(double,"lower_rise_mm"):.3f} mm and',
        f'center drift is at most {high(double,"lower_drift_mm"):.4f} mm. Minimum final gap is',
        f'{low(a,"release_mm"):.3f} mm. Peak slide and shaft speeds are {high(a,"slider_mm_s"):.3f} and',
        f'{high(a,"shaft_mm_s"):.3f} mm/s, and maximum deflection is {high(a,"deflection_mm"):.3f} mm.',
        "These aligned pairs test separation only on the prepared",
        "dry stack. Mixed laundry, wrinkles, folds and regrasp after",
        "lifting require separate tests.","",
        "## Same locations and different load distributions","",
        "Use the earlier [numeric criteria](mesh.md) and separately",
        "compare matched rest-material coordinates. The first four",
        "comparisons stay on one source revision. Middle includes",
        "the later slot. Staged and Middle are **cross-revision**",
        "comparisons with Early as the second member. Their changes",
        "cannot be attributed to the spring alone. F36v repeated",
        "two Middle controls and found drift differences of",
        "0.000020 and 0.304592 mm across solver revisions. See",
        "the [same-source check plan](../paper/experiments.md) in F36y.","",
        "| Change | Both pass | All numeric checks | Largest drift Δ (mm) | Spring Δ (N) | Common / union of loaded sites |",
        "|---|---:|---:|---:|---:|---:|"]
    for k in ("Samples","Mesh","Both","Slot","Middle","Staged"):
        d=[r for r in changes if r["comparison"]==k]
        s=[r for r in sites if r["comparison"]==k and r["kind"]!="near"]
        delta=max(abs(r["change_slide_mm"]) for r in d if r["change_slide_mm"] is not None)
        share=sum(r["shared"] for r in s)/sum(r["union"] for r in s)
        lines.append(f'| {k} | {count(d,"both")}/{len(d)} | {count(d,"qualifies")}/{len(d)} | {delta:.3f} | '+
                     f'{change(d,"change_spring_N"):.3f} | {100*share:.1f}% |')
    lines+=["",
        "On the two-piece full pad, halving grid spacing raises",
        "nearby drift from 0.054 to 7.806 mm. Left loaded sets",
        "share 21 of 42 sites in the union. The 90th percentile",
        "displacement on those shared sites changes by just",
        "−0.043 mm. Agreement on survivors cannot recover missing",
        "contacts. On the two-piece stepped pad, denser pressure",
        "sampling at fixed mesh raises drift from 0.511 to 10.552 mm.",
        "Use the separate dense pressure study to test that change.",
        "Do not choose hardware from a single grip image.","",
        "## Stop and device control","",
        "All 48 Early stops repeat the CPU decisions. Both native",
        "and Warp results meet the same stop and tracking tests.",
        f'Maximum native versus Warp trajectory discrepancy is {high(press,"position_mm"):.4f} mm.',
        f'The CPU to CUDA difference in mean Warp reaction is at most',
        f'{change(press,"warp_device_N"):.6f} N in saved metrics. The coordinate error bound',
        f'from the sampled traces reaches {high(press,"warp_device_bound_mm"):.4f} mm. Compared',
        f'with the matching Middle runs, Early changes mean load by up',
        f'to {change(press,"native_from_middle_seat_N"):.4f} N in native and {change(press,"warp_from_middle_seat_N"):.4f} N in Warp.',
        "These stops use 2.3 and 20 N, with both motor fits and",
        "the original shifted seat positions. See [the pin transfer](pinport.md)",
        "for unresolved lighter and heavier force commands.","",
        "[48 stop comparisons](earlycuda.csv) · [44 pickups](earlycloth.csv) ·",
        "[44 contrasts](earlypairs.csv) · [132 material sets](earlysites.csv).",
        "Rebuild with `python -m scripts.early_pick`.","",
        "The following device summary covers lifts only. Stop timing,",
        "memory and peak power are listed individually in the stop CSV.","",
        *device_report(g["earlycloth"]),*sources({k:g[k] for k in NEW.split()}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        write_table(E/"earlycuda.csv",shaft(g))
        for k,x in zip(("earlycloth","earlypairs","earlysites"),results(g),strict=True):
            write_table(E/(k+".csv"),x)
        style()
        plot(g)
        (E/"earlycloth.md").write_text(report(g))
