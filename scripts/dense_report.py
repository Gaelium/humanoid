"""F36v. Compare a fixed quadrature spacing across both cloth meshes."""
from functools import lru_cache
from math import lcm
import numpy as np

from robot.storage import Budget
from robot.quadrature import samples
from robot.textile import rectangle
from scripts import dense_trials as trial,midcloth_report as grip
from scripts.cloth_report import E,groups,write_table,style,plt,COLORS,save,sources,device_report,NUMERICAL
from scripts.drive_sample import count,low,high

INPUTS="rackpick midcloth densepick"
NAMES=(*grip.GRID,"10 mm Q12","5 mm Q6")
GRIDS=((25,2),(25,4),(49,2),(25,12),(49,6))
LABELS=("Repeat","Coarse Q2","Coarse Q4","Fine Q2","Dense mesh")
# Common rest coordinates in integer units of 5/6 mm. Only compare the intersection
# of the candidate grids, preserving all loaded and near tags on their own grids.
SIDE=217


@lru_cache(maxsize=5)
def cuts(nx,order):
    ny=(nx-1)*3//4+1
    _,__,area=samples(rectangle((nx,ny),(.24,.18)),order)
    assert len(area)==((nx-1)*order+1)*((ny-1)*order+1)
    return len(area),.0001/area.max(),.0001/area.min()


def indexed(p,kind):
    """Return sparse displacements, mapped to the common grid, and site stride."""
    scale=3 if kind=="near" or "material_grid" not in p else 1
    step=3 if kind=="near" else round(p["spacing_mm"]*1.2)
    assert step in (6,3,1)
    if scale==3:
        values=grip.sites_report.unpack(p,kind)
    else:
        assert p["material_grid"]==[289,217] and p["reference_grid"]==[97,73]
        part=p["loaded"][("left","right").index(kind)]["pad"]
        values=dict(part["sites"])
        assert len(values)==part["count"]==len(part["sites"])
        if values:
            assert abs(np.percentile(list(values.values()),90)*.001-part["individual_mm"])<.000502
            assert abs(.001*max(values.values())-part["peak_mm"])<.000502
            assert part["simultaneous_mm"]<=part["individual_mm"]<=part["peak_mm"]
    result={}
    for k,v in values.items():
        i,j=divmod(k,73 if scale==3 else SIDE)
        u,w=scale*i,scale*j
        assert 0<=u<=288 and 0<=w<=216 and u%step==0 and w%step==0 and v>=0
        result[u*SIDE+w]=v
    assert len(result)==len(values)
    return result,step


def intersection(x,y):
    (u,a),(v,b)=x,y
    stride=lcm(a,b)
    def limited(d):
        return {i for i in d if (i//SIDE)%stride==0 and (i%SIDE)%stride==0}
    left,right=limited(u),limited(v)
    common=left & right
    either=left | right
    def quantile(d):
        return .001*np.percentile([d[i] for i in sorted(common)],90) if common else None
    p,q=quantile(u),quantile(v)
    return dict(step_mm=stride/1.2,total_before=len(u),total_after=len(v),n_1=len(left),n_2=len(right),
                shared=len(common),union=len(either),jaccard=len(common)/len(either) if either else None,
                p90_1_mm=p,p90_2_mm=q,delta_mm=q-p if common else None)


def observe(r,g):
    c,m=r["initial"],r["metrics"]
    assert c["series"]["plant"]=="m1" and c["series"]["spring"]=="middle" and c["patch_audit"]
    assert c["jaw_tags"]=="a" and c["dt"]==1./96000. and c["size"]==[.24,.18]
    nx,q=c["mesh"][0],c["order"]
    level=GRIDS.index((nx,q))
    assert (level>=3)==c.get("dense_sites",False)
    data=grip.bite_report.entry(r,g["rackpick"][c["matched_case"]],"packed155")
    p=m["material_patch"]
    n,l,h=cuts(nx,q)
    assert p["frames"]==128 and p["legacy"]["count"]==m["patch_size"]
    assert abs((p["legacy"]["simultaneous_mm"] or 0.)-(m["slide_mm"] or 0.))<.001
    if level>=3:
        assert abs(p["tag_min_Pa"]-l)<.00001 and abs(p["tag_max_Pa"]-h)<.00001
    data.update(level=level,grid=NAMES[level],source=r["code_sha256"],numerical=bool(NUMERICAL.intersection(r["events"])),
                sites_per_layer=n,spacing_mm=p["spacing_mm"],tag_min_Pa=l,tag_max_Pa=h,
                near_n=p["near"]["count"],near_mm=p["near"]["simultaneous_mm"],
                lift_mm=p["lift_mm"],separation_mm=p["separation_mm"])
    active={key:indexed(p,key) for key in grip.sites_report.SET}
    for j,k in enumerate(("left","right")):
        h=p["loaded"][j]
        num=len(active[k][0])
        assert num==h["mid"]["count"] and h["nearby"]<=num
        if level<3:
            assert h["nearby"]==len(active[k][0].keys() & active["near"][0].keys())
        for label,value in (("n",num),("near",h["nearby"]),("mm",h["pad"]["simultaneous_mm"]),
                            ("mid_mm",h["mid"]["simultaneous_mm"])):
            data[k+"_"+label]=value
    return r,data,active


def results(g):
    current=g["densepick"]
    assert [r["initial"] for r in current]==list(trial.cases())
    assert [r["initial"] for r in g["midcloth"]]==list(trial.pinch())
    assert len(set(r["code_sha256"] for r in current))==1
    rows=[]
    comparisons=[]
    material=[]
    data={}
    for r in g["midcloth"]+current:
        c=r["initial"]
        if c["series"]["spring"]!="middle" or c["jaw_tags"]!="a":
            continue
        obs=observe(r,g)
        a=obs[1]
        k=(a["case"],a["level"],r["batch"])
        assert k not in data
        rows.append(a)
        data[k]=obs
    def compare(old,new,label):
        r,x,u=old
        s,y,v=new
        match=grip.mesh_report.check(x,y,label)
        assert r["environment"]==s["environment"]
        if label=="Repeat":
            for k in ("initial","assets_sha256","interventions","retries"):
                assert r[k]==s[k]
        def first(a,b):
            assert len(a)==len(b)
            return next((j[0] for j,k in zip(a,b) if j!=k),None)
        a,b=r["metrics"],s["metrics"]
        match.update(same_source=r["code_sha256"]==s["code_sha256"],same_metrics=a==b,
                     same_assets=r["assets_sha256"]==s["assets_sha256"],first_changed_sample=first(a["curve"],b["curve"]),
                     grid_1=x["grid"],grid_2=y["grid"],change_near_mm=y["near_mm"]-x["near_mm"])
        comparisons.append(match)
        for kind in grip.sites_report.SET:
            material.append(dict(first=x["id"],second=y["id"],case=x["case"],kind=kind,
                        comparison=label,grid_1=x["grid"],grid_2=y["grid"],**intersection(u[kind],v[kind])))
    for r,i in zip(current[:2],trial.CONTROLS,strict=True):
        assert r["initial"]==g["midcloth"][i]["initial"]
        key=r["initial"]["matched_case"],r["case"]
        compare(data[key[0],key[1],"midcloth"],data[key[0],key[1],"densepick"],LABELS[0])
    for case in grip.SELECTED:
        old=[data[case,i,"midcloth"] for i in range(3)]
        a,b=[data[case,i,"densepick"] for i in (3,4)]
        for j,x in enumerate(old):
            compare(x,b if j==2 else a,LABELS[j+1])
        compare(a,b,LABELS[4])
    assert (len(rows),len(comparisons),len(material))==(22,18,54)
    return rows,comparisons,material

def matched(g,case):
    z=[r for r in g["densepick"] if r["case"]>=2 and r["initial"]["matched_case"]==case]
    assert len(z)==2
    return z


def plot(g):
    rows,pairs,sites=results(g)
    fig,ax=plt.subplots(1,2,figsize=(12.,5.4),gridspec_kw=dict(width_ratios=(1.17,1.)))
    fig.subplots_adjust(left=.072,right=.98,top=.755,bottom=.26,wspace=.22)
    fig.text(.03,.926,"Finer cloth changes which points the fingers hold",weight="bold",fontsize=16.)
    fig.text(.03,.87,"Matched pressure spacing of 0.833 mm   /   96 kHz   /   two finger faces, three acquisition measurements   /   dry cotton proxy",fontsize=9.4,color="#435d6d")
    a,b=ax
    z=[r for r in rows if r["level"]>=3]
    for j,(k,label) in enumerate((("slide_mm","Mesh nodes"),("near_mm","2.5 mm sites"),("left_mm","Loaded left"))):
        x=[i+(j-1)*.17 for i in range(8)]
        a.scatter(x,[r[k] for r in z],s=27,marker="o^s"[j],color=COLORS[j],label=label,zorder=3)
    for i in (1.5,3.5,5.5):
        a.axvline(i,lw=.6,color="#b8c1c6")
    titles=["One · step 36","One · step 22","Two · full 36","Two · step 36"]
    a.set(xlim=(-.5,7.5),ylim=(-.35,11.65),xticks=range(8),xticklabels=["10","5"]*4,
          ylabel="90th percentile displacement (mm)")
    for j,t in enumerate(titles):
        a.text(.125+.25*j,-.18,t,transform=a.transAxes,ha="center",fontsize=8.5)
    a.legend(frameon=False,ncol=3,fontsize=8.6,loc="upper left",columnspacing=.65,handletextpad=.3)
    a.set_title("A    Node pitch in mm and grip drift",loc="left",fontsize=11)
    b.set_title("B    Left finger on the two-piece step",loc="left",fontsize=11)
    u,v=[indexed(r["metrics"]["material_patch"],"left")[0] for r in matched(g,40)]
    for j,(keys,label) in enumerate(((u.keys()-v.keys(),"10 mm only"),(v.keys()-u.keys(),"5 mm only"),
                                      (u.keys() & v.keys(),"Both"))):
        xy=np.array([divmod(k,SIDE) for k in sorted(keys)])*(5./6.)
        b.scatter(xy[:,0]-120.,xy[:,1]-90.,s=9,c=COLORS[j],marker="os^"[j],lw=0,
                  label=f"{label}  ({len(keys)})")
    b.set(xlabel="Position across pinch in the flat cloth (mm)",ylabel="Along finger (mm)")
    b.legend(loc="upper right",frameon=False,fontsize=8.4,handletextpad=.15)
    b.set_xlim(right=b.get_xlim()[1]+.63*np.ptp(b.get_xlim()))
    fig.text(.032,.05,"Case labels give layers, tip and starting opening (mm). Color in B identifies material loaded during 2.06–2.10 s. Coordinates refer to the flat sheet.",
             fontsize=8.9,color="#435d6d")
    save(fig,"densepick")

def report(g):
    rows,pairs,sites=results(g)
    new=[r for r in rows if r["batch"]=="densepick"]
    controls=pairs[:2]
    assert count(controls,"same_assets")==count(controls,"same")==2
    assert not count(controls,"same_metrics") and not count(controls,"same_source")
    assert count(new,"strict_pass")==10
    assert all(p["same_source"]==(p["comparison"]==LABELS[-1]) for p in pairs)
    fresh=[r for r in new if r["level"]>=3]
    names=dict(zip(grip.SELECTED,grip.TITLES))
    take={r["id"]:r for r in rows}
    lines=["# F36v · keep the pressure spacing fixed across the two meshes","",
        "![Drift measurement and loaded points](figures/densepick.svg)","",
        "## The exact controls failed","",
        "Both unchanged controls matched assets, commands, environment",
        "and flags. Neither reproduced all saved samples. Code hashes",
        f'changed from `{rows[0]["source"][:12]}` to `{new[0]["source"][:12]}`.',
        "The stepped width moved from a kernel constant to an input",
        "among other changes. The discrepancy has no isolated cause",
        "yet. The comparisons with older runs below are diagnostic.",
        "See F36y in [the protocol](../paper/experiments.md).","",
        "| Original → control | First different curve sample (s) | Node drift (mm) | Peak jaw (N) | Numeric agreement |",
        "|---|---:|---:|---:|---|"]
    for q in controls:
        x,y=take[q["first"]],take[q["second"]]
        lines.append(f'| `{x["id"]}` → `{y["id"]}` | {q["first_changed_sample"]:.2f} | '
                     f'{x["slide_mm"]:.6f} → {y["slide_mm"]:.6f} | {x["force_N"]:.6f} → {y["force_N"]:.6f} | '
                     f'{"Yes" if q["agreement"] else "No"} |')
    lines+=["","The ten runs on the newer source all pass the pickup,",
        "hold and release checks on an uninterrupted table. Two",
        "are repeats and eight are dense trials. The four dense",
        "mesh pairs use that same source on both sides and fail",
        "the full numeric agreement tests in all four cases.",
        "Matching pressure sites alone does not resolve drift.","",
        "## Same pressure grid on both meshes","",
        "The dry sample measures 240 × 180 mm. Start above one flat",
        "piece or two aligned pieces. The 155 mm palm follows a",
        "reference from above. A delayed M1 drive in slot A closes",
        "the paired slides through the ideal Middle spring. No",
        "material attachment or prepared pinch point. Full uses",
        "the broad rounded end. Step uses the 44 mm end. Case",
        "labels include the initial jaw opening in mm.","",
        "Each 10 mm triangle edge in the cloth grid has twelve",
        "pressure subdivisions along the grid axes. The 5 mm grid",
        "has six. Both cover the same 289 × 217 sites per layer",
        "with different inertial nodes, basis functions, tributary",
        "areas and contact histories. Keep integration at 96 kHz.",
        "Report the least mass raised 25 mm, maximum spring load",
        "per jaw, pressure and maximum rise of the bottom piece.","",
        "| Start | Grid | Raised (%) | Spring (N) | Pressure (kPa) | Lower rise (mm) |",
        "|---|---|---:|---:|---:|---:|"]
    for x in fresh:
        lower="—" if x["lower_rise_mm"] is None else f'{x["lower_rise_mm"]:.3f}'
        lines.append(f'| {names[x["case"]]} | {x["grid"]} | {x["raised_pct"]:.2f} | {x["spring_N"]:.3f} | '
                     f'{x["pressure_kPa"]:.2f} | {lower} |')
    double=[x for x in fresh if x["layers"]==2]
    lines+=["",f'Peak direct finger load on the lower sheet is {high(double,"lower_touch_N"):.6f} N.',
        f'Maximum lower center drift is {high(double,"lower_drift_mm"):.4f} mm. Minimum opening',
        f'after release across dense trials is {low(fresh,"release_mm"):.3f} mm.',"",
        "## Where the grip moved","",
        "Track three populations for 128 frames from 2.08 s.",
        "Nodes are upper vertices initially near either finger.",
        "Sites use the same distance test on a 2.5 mm material",
        "grid on both meshes. Both measure displacement relative",
        "to the midpoint. Loaded uses each finger frame separately,",
        "tracking locations that exceed 0.1 mN normal reaction at",
        "least once from 2.06 to 2.10 s. Values are the maximum",
        "across frames of the 90th percentile displacement. These",
        "are distinct diagnostics. The node gate stays in force.","",
        "| Start | Grid | Nodes (mm) | Sites (mm) | Left / right tags | Loaded left / right (mm) |",
        "|---|---|---:|---:|---:|---:|"]
    for x in fresh:
        lines.append(f'| {names[x["case"]]} | {x["grid"]} | {x["slide_mm"]:.3f} | {x["near_mm"]:.3f} | '
                     f'{x["left_n"]} / {x["right_n"]} | {x["left_mm"]:.3f} / {x["right_mm"]:.3f} |')
    lines+=["","Count tags at equal rest coordinates on the original",
        "flat piece. Never round a sparse location to a different",
        "neighbor. The common lattice for two pressures uses the",
        "least common multiple of their integer strides. For shared",
        "points only, compute each point’s largest displacement",
        "during the hold, then the 90th percentile across points.","",
        "| Start | Left common / union | Right common / union | Shared left change (mm) | Failed agreement checks |",
        "|---|---:|---:|---:|---|"]
    for q in pairs:
        if q["comparison"]!=LABELS[-1]:
            continue
        l,r=[z for z in sites if z["first"]==q["first"] and z["kind"]!="near"]
        lines.append(f'| {names[q["case"]]} | {l["shared"]} / {l["union"]} | {r["shared"]} / {r["union"]} | '
                     f'{l["delta_mm"]:+.3f} | {q["issues"]} |')

    x,y=fresh[-2:]
    lines+=["",f'For the two-piece step on the coarse grid, nodes give',
        f'{x["slide_mm"]:.3f} mm but nearby sites give {x["near_mm"]:.3f} mm. On the finer grid',
        f'those measures are {y["slide_mm"]:.3f} and {y["near_mm"]:.3f} mm. Agreement on the',
        "surviving tags omits most of the load-bearing population.",
        "The force threshold is fixed per site. Smaller tributary",
        "areas therefore make the pressure threshold stricter.",
        "Bounds use the largest and smallest tributary areas over",
        "the entire sheet. They include boundary points.","",
        "## Numerical cost and comparisons","",
        "Mean step rates and process memory for original Q2 and Q4",
        "come from the 12 [previous Middle A starts](midcloth.md).",
        "They span another source revision and different competing",
        "work. The repeat controls are excluded from timing means.",
        "Only the last two rows share the new solver build.","",
        "| Grid | Sites per layer | Effective cutoff (Pa) | Steps/s | Mean run (s) | Peak process (MiB) |",
        "|---|---:|---:|---:|---:|---:|"]
    for level,k in enumerate(NAMES):
        z=[r for r in rows if r["level"]==level and (level>=3 or r["batch"]!="densepick")]
        assert len(z)==4
        x=z[0]
        lines.append(f'| {k} | {x["sites_per_layer"]:,} | {x["tag_min_Pa"]:.0f}–{x["tag_max_Pa"]:.0f} | '
                     f'{np.mean([r["steps_s"] for r in z]):,.0f} | {np.mean([r["wall_s"] for r in z]):.1f} | {high(z,"peak_process_mib")} |')
    lines+=["","Use the unchanged [F36d numeric limits](mesh.md).",
        "A passing contrast allows small changes in load and",
        "displacement. It does not require identical measurements.","",
        "| Before → after | Same code | Both pass | Agree | Largest node drift change (mm) |",
        "|---|---|---:|---:|---:|"]
    for label in LABELS[1:]:
        z=[p for p in pairs if p["comparison"]==label]
        lines.append(f'| {z[0]["grid_1"]} → {z[0]["grid_2"]} | {"Yes" if count(z,"same_source")==4 else "No"} | '
                     f'{count(z,"both")}/4 | {count(z,"agreement")}/4 | {max(abs(r["change_slide_mm"]) for r in z):.3f} |')
    lines+=["","Keep this grip unqualified. Recheck on a common revision",
        "and retain a comparison with the same pressure threshold",
        "on corresponding material sites. Separate a change in the",
        "selected region from movement during the hold.","",
        "[All starts](densepick.csv) · [differences](densepairs.csv) ·",
        "[material coordinates](densesites.csv) · `python -m scripts.dense_report`.","",
        *device_report(g["densepick"]),*sources({"densepick":g["densepick"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(28_000_000):
        g=groups(INPUTS)
        for key,z in zip(("densepick","densepairs","densesites"),results(g),strict=True):
            write_table(E/(key+".csv"),z)
        style()
        plot(g)
        (E/"densepick.md").write_text(report(g))
