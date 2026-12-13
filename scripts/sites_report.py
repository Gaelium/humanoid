"""F36g. Compare moving material in rest coordinates across three pressure grids."""
from itertools import combinations
import numpy as np

from robot.patch_audit import POINTS,SIDE
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources,perf,device_report
from scripts.patch_trials import SELECTED,cases
from scripts.shaft_step import PICKS

INPUTS="rackmesh patchcloth"
GRID=("10 mm Q2","10 mm Q4","5 mm Q2")
SET=("near","left","right")


def unpack(obs,kind):
    patch=obs["near"] if kind=="near" else obs["loaded"][("left","right").index(kind)]["pad"]
    d=dict(patch["sites"])
    assert len(d)==len(patch["sites"])==patch["count"]
    assert all(0<=i<POINTS and v>=0 for i,v in d.items())
    if d:
        assert abs(np.percentile(list(d.values()),90)/1000-patch["individual_mm"])<.000502
        assert abs(max(d.values())/1000-patch["peak_mm"])<.000502
        assert patch["simultaneous_mm"]<=patch["individual_mm"]<=patch["peak_mm"]
    else:
        assert all(patch[k] is None for k in ("simultaneous_mm","individual_mm","peak_mm"))
    return d


def domain(d,step):
    return {i for i in d if (i//SIDE)%step==0 and (i%SIDE)%step==0}


def compare(a,b,kind,levels=None):
    x,y=[r["metrics"]["material_patch"] for r in (a,b)]
    step=1 if kind=="near" else round(max(x["spacing_mm"],y["spacing_mm"])/2.5)
    u,v=unpack(x,kind),unpack(y,kind)
    left,right=domain(u,step),domain(v,step)
    common=left & right
    either=left | right
    def bound(d):
        return float(np.percentile([d[i] for i in sorted(common)],90))/1000 if common else None
    before,after=bound(u),bound(v)
    first,second=levels if levels is not None else (a["case"]//len(SELECTED),b["case"]//len(SELECTED))
    return dict(first=a["id"],second=b["id"],case=a["initial"]["matched_case"],
                grid_1=GRID[first],grid_2=GRID[second],
                kind=kind,step_mm=step*2.5,n_1=len(left),n_2=len(right),
                shared=len(common),union=len(either),jaccard=len(common)/len(either) if either else None,
                p90_1_mm=before,p90_2_mm=after,
                delta_mm=after-before if common else None)


def prior_rows(g):
    assert len(g["rackmesh"])==3*len(PICKS)
    for k,r in enumerate(g["rackmesh"]):
        c,m=r["initial"],r["metrics"]
        assert c["matched_case"]==PICKS[k%len(PICKS)]
        assert c["device"]=="cuda:0" and round(1./c["dt"])==96000
        for j,kind in enumerate(SET[1:]):
            s=m["interface"]
            yield dict(id=r["id"],case=c["matched_case"],grid=GRID[k//len(PICKS)],pad=kind,
                       passed=r["outcome"]=="pass",events=" ".join(r["events"]),layers=c["layers"],
                       slide_mm=m["slide_mm"],n=m["patch_size"],path_mm=s["path_mm"][j],
                       hold_N=s["hold_normal_N"][j],initial_share=s["initial_load_fraction"][j],
                       capped_share=s["sliding_fraction"][j],loaded_ms=s["loaded_ms"][j])


def results(g):
    prior=list(prior_rows(g))
    rows,pairs=[],[]
    for r,c in zip(g["patchcloth"],cases(),strict=True):
        k,j=divmod(r["case"],len(SELECTED))
        n=SELECTED[j]
        old=g["rackmesh"][k*len(PICKS)+PICKS.index(n)]
        assert c==r["initial"]==dict(old["initial"],patch_audit=True)
        for field in ("assets_sha256","events","outcome","interventions","retries"):
            assert old[field]==r[field]
        m=r["metrics"].copy()
        obs=m.pop("material_patch")
        assert m==old["metrics"] and obs["frames"]==128
        assert obs["spacing_mm"]==(5. if k==0 else 2.5)
        vertex=obs["legacy"]
        assert vertex["count"]==m["patch_size"]
        assert (m["slide_mm"] is None)==(vertex["simultaneous_mm"] is None)
        assert abs((m["slide_mm"] or 0.)-(vertex["simultaneous_mm"] or 0.))<=.001
        near=unpack(obs,"near")
        data=dict(id=r["id"],source=old["id"],case=n,grid=GRID[k],passed=r["outcome"]=="pass",
                  events=" ".join(r["events"]),layers=c["layers"],gap_mm=1000*c["opening"],
                  lift_mm=obs["lift_mm"],separation_mm=obs["separation_mm"],n=vertex["count"],
                  legacy_mm=m["slide_mm"],near=len(near),near_mm=obs["near"]["simultaneous_mm"],
                  near_individual_mm=obs["near"]["individual_mm"],**perf(r))
        for p,kind in enumerate(SET[1:]):
            d=unpack(obs,kind)
            assert domain(d,round(obs["spacing_mm"]/2.5))==set(d)
            h=obs["loaded"][p]
            assert h["nearby"]==len(near.keys() & d.keys())
            assert h["mid"]["count"]==len(d)
            for name,value in (("n",len(d)),("near",h["nearby"]),("pad_mm",h["pad"]["simultaneous_mm"]),
                               ("pad_individual_mm",h["pad"]["individual_mm"]),
                               ("mid_mm",h["mid"]["simultaneous_mm"])):
                data[kind+"_"+name]=value
            for key,value in m["interface"].items():
                data[kind+"_"+key]=value[p]
        rows.append(data)
    for j in range(len(SELECTED)):
        for a,b in combinations(g["patchcloth"][j::len(SELECTED)],2):
            for kind in SET:
                pairs.append(compare(a,b,kind))
    return prior,rows,pairs


def fmt(v,n=2):
    return f"{v:.{n}f}" if v is not None else "—"


def plot(g):
    _,rows,pairs=results(g)
    case=40
    trials=[r for r in g["patchcloth"] if r["initial"]["matched_case"]==case]
    fig,axs=plt.subplots(2,3,figsize=(12,7.8),gridspec_kw={"height_ratios":[1.18,1.]})
    fig.subplots_adjust(left=.075,top=.82,right=.967,bottom=.12,hspace=.62,wspace=.25)
    fig.suptitle("Which part of the cloth moved?",ha="left",x=.05,y=.972,fontsize=18,weight="bold")
    fig.text(.05,.90,"Case 40   /   two free layers   /   36 mm command   /   loaded material on the upper piece",fontsize=11)
    for k,(ax,r) in enumerate(zip(axs[0],trials,strict=True)):
        obs=r["metrics"]["material_patch"]
        for j,kind in enumerate(SET):
            sites=np.array(sorted(unpack(obs,kind)))
            ax.scatter(2.5*(sites//SIDE)-120,2.5*(sites%SIDE)-90,
                       marker=["s","o","x"][j],s=[9,33,19][j],c=["#c8d8e2",COLORS[0],COLORS[1]][j],
                       linewidths=[0,0,1.5][j],label=kind.capitalize())
        ax.set_title(GRID[k],loc="left")
        ax.set_xlim(-70,70)
        ax.set_aspect('equal')
        ax.set_ylim(-65,65)
        ax.set_xlabel("Rest x offset (mm)")
        if k==0:
            ax.set_ylabel("Rest y offset (mm)")
            fig.legend(*ax.get_legend_handles_labels(),loc='upper right',bbox_to_anchor=(.97,.94),
                       fontsize=9,ncol=3,frameon=False,handletextpad=.3,columnspacing=1.)
    for col,(u,v) in enumerate(combinations(GRID,2)):
        ax=axs[1,col]
        use=[t for t in pairs if t["case"]==case and (t["grid_1"],t["grid_2"])==(u,v)]
        positions=np.arange(3)
        for dx,field,label,clr in [(-.18,"p90_1_mm",u,COLORS[4]),(.18,"p90_2_mm",v,COLORS[3])]:
            ax.bar(positions+dx,[t[field] or 0. for t in use],.34,label=label,color=clr)
        ax.set_title("Shared sites",loc="left")
        ax.set_xticks(positions,[f"{kind.capitalize()}\nn = {d['shared']}" for kind,d in zip(SET,use)])
        if col==0:
            ax.set_ylabel("P90 of maxima (mm)")
        ax.set_ylim(0.,13.)
        ax.legend(fontsize=8,ncol=2,frameon=False)
    fig.text(.05,.015,"Each pair compares the same material coordinates. Nearby motion uses the hand midpoint. Loaded sites use their moving pad.",fontsize=9)
    save(fig,"sites")

def report(g):
    prior,rows,pairs=results(g)
    good=[r for r in prior if r["passed"]]
    loaded=[r for r in pairs if r["kind"]!="near"]
    ok=[r for r in rows if r["passed"]]
    a,b,c=[r for r in rows if r["case"]==40]
    d=next(r for r in rows if r["case"]==37 and r["grid"]==GRID[1])
    note=["# Did the grip slide or did the cloth change shape?",
          "","![Upper material in rest coordinates and shared-site excursions](figures/sites.svg)","",
          "## F36g · same commands and forces, new observations","",
          f"All {len(rows)} CUDA repeats reproduce the earlier asset digest, events,",
          "outcome and every earlier metric. Interpolating back to the",
          "original vertices reproduces the drift score within 1 µm.",
          f"{len(ok)}/{len(rows)} meet the original motion gates. These are repeats",
          "of selected controls in [F36d](mesh.md), with guided wrists",
          "and freely driven fingers. The 12 mm single-lift gate and",
          "2 mm comparison tolerance remain unchanged. There is still",
          "no fully converged passing case in that comparison.","",
          "## Three distinct motion measures","",
          "Case 40 with two loose layers illustrates the problem.",
          f"The vertex score changes from {fmt(a['legacy_mm'])} to {fmt(b['legacy_mm'])} to {fmt(c['legacy_mm'])} mm.",
          "At the initially loaded sites the corresponding larger",
          "pad-relative values are "+
          ", ".join(fmt(max(t['left_pad_mm'],t['right_pad_mm'])) for t in (a,b,c))+" mm.",
          "The second setting and the first share only two initially",
          "loaded sites per pad. Their individual excursions can still",
          "differ greatly. Low motion across most of a patch can hide",
          "local departures from the hand. Increasing the number of",
          "samples also changes which material is under compression.","",
          "| Case | Grid | Vertex n | Vertex mm | Near n | Near mm | Left n | Right n | Left mm | Right mm | Δ opening mm |",
          "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for case in SELECTED:
        for r in rows:
            if r["case"]==case:
                note.append(f"| {case} | {r['grid']} | {r['n']} | {fmt(r['legacy_mm'])} | {r['near']} | "
                            f"{fmt(r['near_mm'])} | {r['left_n']} | {r['right_n']} | {fmt(r['left_pad_mm'])} | "
                            f"{fmt(r['right_pad_mm'])} | {fmt(r['separation_mm'],3)} |")
    note+=["","Vertex and Near use distance from a finger below the shell",
           "radius plus 2 mm at 2.08 s. Near uses the same 2.5 mm resting",
           "lattice on all meshes. Left and Right use first-loaded upper",
           "material in the corresponding moving pad frame. An upper site",
           "is marked if its normal reaction exceeds 0.1 mN at any step",
           "strictly between 2.06 and 2.10 s. The reference instant",
           "falls inside this window. A mark can include brief contact.",
           "Lengths are maxima of simultaneous P90 excursions at 100 Hz",
           "through 3.35 s, relative to the hand midpoint for the first",
           "two sets. Δ opening uses the greatest change in the separation",
           "vector. Dashes indicate an absent patch. Case 37 on the first",
           "grid misses the grip, lift and drift checks.","",
           "## Same material locations","",
           f"{sum(t['shared']==0 for t in loaded)} of {len(loaded)} left or right comparisons have no shared loaded",
           "location. For example, in case 16 the two pressure orders on",
           "the coarse mesh give disjoint initially loaded sets even",
           "on common quadrature coordinates. Nearby points overlap.",
           "An overlap of zero at discrete sites cannot establish that",
           "the underlying continuous areas are disjoint.","",
           "| Case | First | Second | Near J | Left J | Right J | Shared L / R | Left P90 mm | Right P90 mm |",
           "|---|---|---|---:|---:|---:|---|---|---|"]
    for i in range(0,len(pairs),3):
        n,l,r=pairs[i:i+3]
        def link(t):
            return fmt(t["p90_1_mm"])+" / "+fmt(t["p90_2_mm"])
        note.append(f"| {n['case']} | {n['grid_1']} | {n['grid_2']} | {fmt(n['jaccard'])} | "
                    f"{fmt(l['jaccard'])} | {fmt(r['jaccard'])} | {l['shared']} / {r['shared']} | {link(l)} | {link(r)} |")
    note+=["","J is intersection size divided by union size after restricting",
           "both sets to the same eligible lattice. Initial pressure",
           "points are spaced 5 mm in 10 mm Q2 and 2.5 mm otherwise.",
           "The common displacement uses P90 of individual maxima",
           "rounded to µm at each site, before and after refinement.",
           "Two shared locations make this especially sensitive to the",
           "larger value. [All intersections and counts](sites_pairs.csv)",
           "include the nearby points and leave empty unions unscored.","",
           "## Load history","",
           f"Across the {len(good)//2} passing 96 kHz starts out of 33 in F36d,",
           f"the largest load-weighted tangential path was {max(t['path_mm'] for t in good):.3f} mm.",
           f"Only {100*d['left_initial_load_fraction']:.1f}% of the final-window left normal impulse is",
           "on initially loaded sites in case 37 with 10 mm Q4. That",
           "hand meets the original gates even though the material",
           "supporting the load changes. Track load redistribution in",
           "the two-hand experiment and measure the pressure footprint",
           "in a bench pinch before assigning a pad friction value.","",
           "Paths integrate instantaneous normal-force weighted",
           "tangential speed over 2.08–3.35 s for pad loads ≥0.05 N.",
           "The capped fraction uses impulse near the Coulomb bound.",
           "The initial-site share uses 3.05–3.35 s. A zero share with",
           "no load carries no evidence about retention. These quantities",
           "cannot replace the original drift score or distinguish shear",
           "in real fabric from motion at its surface.","",
           "[All 33 earlier holds by pad](sites_load.csv) · [12 observed holds](sites.csv).",
           "Rebuild the configuration with `python -m scripts.patch_trials`,",
           "run `bash scripts/gpu-run.sh batch patchcloth --workers 1`",
           "and rebuild this report with `python -m scripts.sites_report`.",""]
    return "\n".join(note+device_report(g["patchcloth"])+sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        style()
        data=groups(INPUTS)
        for name,items in zip(("sites_load","sites","sites_pairs"),results(data),strict=True):
            write_table(E/(name+".csv"),items)
        plot(data)
        (E/"sites.md").write_text(report(data))
