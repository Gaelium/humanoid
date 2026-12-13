"""F36h. Compare triangle witnesses to pressure samples at the stepped finger."""
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import groups,style,plt,COLORS,E,save,perf,sources,device_report,write_table
from scripts.corner_trials import cases,PICKS
from scripts.face_bounds import bounds

INPUTS="rackinset shoulder"
LABELS=("10 mm · order 2","10 mm · order 4","5 mm · order 2")


def results(g):
    trials=g["shoulder"]
    assert [r["initial"] for r in trials]==list(cases())
    observed,hits=[],[]
    for i,r in enumerate(trials):
        c,m=r["initial"],r["metrics"]
        base=g["rackinset"][PICKS[i%10]]
        if i<10:
            assert base["assets_sha256"]==r["assets_sha256"]
            assert {k:v for k,v in m.items() if k!="crossings"}==base["metrics"]
            assert base["events"]==r["events"]
        marks=bounds(r)
        assert len(marks)==2
        for t in marks:
            t.update(phase=None if not t["faces"] else
                     "closing" if t["cross_ms"]<1680. else "preload" if t["cross_ms"]<1870. else
                     "lift" if t["cross_ms"]<3050. else "hold" if t["cross_ms"]<3420. else "opening")
        hits.extend(marks)
        observed.append(dict(id=r["id"],case=i,parent=base["id"],source_case=c["matched_case"],
                        inset_mm=c["inset_mm"],layers=c["layers"],opening_mm=int(c["opening"]*1000),
                        pitch_mm=1000*c["size"][0]/(c["mesh"][0]-1),order=c["order"],khz=round(.001/c["dt"]),
                        outcome=r["outcome"],events=" ".join(r["events"]),faces=sum(j["faces"] for j in marks),
                        old_faces=sum(j["legacy_faces"] for j in marks),first=marks[0]["cross_ms"],
                        patch=m["patch_size"],slide_mm=m["slide_mm"],mass_lifted=m["mass_fraction"],
                        peak_N=m["peak_jaw_N"],ridge_mm=m["at_lift"]["ridge_mm"],
                        rise_lower_mm=m["lower_mm"][0],drift_lower_mm=m["lower_mm"][1],
                        release_mm=m["release_mm"],sample_max_mm=m["jaw_indent_mm"]-1.5,**perf(r)))
    return observed,hits


def plot(g):
    rows,marks=results(g)
    hits=[m for m in marks if m["faces"]]
    fig=plt.figure(figsize=(12.,7.2))
    gs=fig.add_gridspec(2,2,left=.075,right=.975,bottom=.095,top=.825,hspace=.48,wspace=.21)
    a,b,d=fig.add_subplot(gs[0,0]),fig.add_subplot(gs[0,1]),fig.add_subplot(gs[1,:])
    fig.text(.04,.947,"The stepped finger crossed the fabric between samples",fontsize=17,weight="bold")
    fig.text(.04,.894,"GPU simulation    /    ten matched starts on a solid table    /    contact and motion scored separately",
             color="#455d6b",fontsize=10.5)
    a.axvspan(.68,1.68,color="#e5f3ee")
    a.axvspan(1.87,3.05,color="#e1e8f2")
    a.text(1.16,len(hits)-.16,"Closing",ha="center",fontsize=9)
    a.text(2.46,len(hits)-.16,"Lift",ha="center",fontsize=9)
    for i,u in enumerate(hits):
        y=len(hits)-1-i
        a.scatter(u["cross_ms"]/1000.,y,c=COLORS[1],s=43)
        b.plot([u["sampled_mm"],u["lower_mm"]],[y,y],color="#99aaaf",lw=1.6)
        for k,j in (("sampled_mm",0),("lower_mm",1)):
            b.scatter(u[k],y,c=COLORS[j],s=40)
    for v in (a,b):
        v.set_yticks(range(len(hits)),[PICKS[u["case"]] for u in hits[::-1]])
        v.set_ylim(-.55,len(hits)+.25)
        v.set_ylabel("Source case")
    a.set(xlim=(.55,3.18),xlabel="First crossing (s)")
    a.set_title("A    One closing event and four during lift",loc="left")
    b.axvline(.5,lw=1,ls="--",color="#44596a")
    b.text(-1.31,len(hits)-.16,"Regular samples",color=COLORS[0],ha="center",fontsize=9)
    b.text(.31,len(hits)-.16,"Triangle",color=COLORS[1],ha="center",fontsize=9)
    b.set(xlim=(-1.88,.8),xlabel="Signed depth on first triangle (mm)")
    b.set_title("B    Triangle depth exceeds the 0.5 mm limit",loc="left")
    for i,u in enumerate(rows):
        j=i//10
        x=i%10+.21*(j-1)
        v=u["slide_mm"]
        d.scatter(x,v if v is not None else -1.6,c=COLORS[j],marker="o" if u["outcome"]=="pass" else "X",
                  s=55,label=LABELS[j] if i%10==1 else None)
    d.axhline(12.,lw=.85,ls="--",color="#44596a")
    d.set_xticks(range(10),[str(k) for k in PICKS])
    d.set(xlim=(-.6,9.6),ylim=(-3.,21.5),ylabel="Patch drift (mm)",xlabel="Source case")
    d.set_title("C    Crosses show failed trials. The gray strip marks a missing patch.",loc="left")
    d.axhspan(-3.,-.57,color="#edf1f3",zorder=-1)
    d.legend(loc="upper right",ncol=3,frameon=False,fontsize=8)
    save(fig,"shoulder")

def report(g):
    rows,hits=results(g)
    first=[x for x in hits if x["faces"]]
    assert len(first)==5 and all(x["decision"]=="inside" and x["tip"]==0 for x in first)
    assert all(x["faces"]==x["legacy_faces"] and x["pressure_ms"] is None for x in hits)
    lines=["# F36h · the first triangle at the stepped pad","",
        "![First crossings and lift errors on matched starts](figures/shoulder.svg)","",
        "The first five tested crossings are real intersections in the coarse",
        "mesh model. None of their regular pressure samples detected the intrusion.",
        "Doubling the pressure sampling order removed those events but three starts",
        "then lost tracking or lift. Halving mesh pitch and timestep together passed",
        "all ten starts. The different outcomes prevent a convergence claim.","",
        "Each start uses a freely resting cotton proxy on an uninterrupted plane.",
        "The gripper closes from above with two finite-drive opposed fingers. The",
        "test uses M1, Staged and a 44 mm wide central nose projecting 14 mm from",
        "the heel. These are single-hand acquisitions in mechanical reference mode.",
        "The measured drift concerns a material patch, with a 12 mm gate. Passing",
        "also requires a held lift, release, retreat, settling and limited motion",
        "of a second layer where present. This does not establish stack placement.","",
        "| Mesh pitch | Order | kHz | Passed /10 | Face incursions | Drift flags | Missing patch |",
        "|---:|---:|---:|---:|---:|---:|---:|"]
    for i in range(0,30,10):
        a=rows[i:i+10]
        u=a[0]
        lines.append(f'| {u["pitch_mm"]:.0f} mm | {u["order"]} | {u["khz"]} | '
                     f' {sum(not v["events"] for v in a)} | {sum(bool(v["faces"]) for v in a)} | '
                     f'{sum("slide" in v["events"] for v in a)} | {sum(not v["patch"] for v in a)} |')
    lines+=["","## First encounter on finger 0","",
        "Coordinates and depths are in millimetres, local to the finger.",
        "The bound is on the deepest point of the *first flagged triangle at",
        "that instant*. It cannot give a maximum penetration for the entire run.",
        "The sampled depth uses the pressure lattice on the same face. Negative",
        "values indicate exterior points in the bound's sign convention.","",
        "| Source | Inset | Opening | Layers | Phase | Time (s) | Triangle bound | Sampled | Axis Y |",
        "|---:|---:|---:|---:|---|---:|---:|---:|---:|"]
    for hit in first:
        a=rows[hit["case"]]
        lines.append(f'| {a["source_case"]} | {a["inset_mm"]} | {a["opening_mm"]} | {a["layers"]} | '
                     f'{hit["phase"]} | {hit["cross_ms"]*.001:.6f} | '
                     f'{hit["lower_mm"]:.6f}–{hit["upper_mm"]:.6f} | '
                     f'{hit["sampled_mm"]:.3f} | {hit["y_mm"]:.4f} |')
    lines+=["","Three first witnesses are about 0.5 mm inside the central",
        "strip end at Y = 22 mm. Two are about 0.5 mm inside the full",
        "width end at Y = 52 mm. A change confined to the inside corner",
        "would miss the second set. The [clipped-polygon check](../robot/shoulder_depth.py)",
        "confirms every first triangle in its saved floating-point frame.",
        "No threshold decision changed when the new inside-corner scan was",
        "added on these cases. All ten controls reproduce the original assets,",
        "events and measurements exactly after removing the observer.","",
        "The [full set](shoulder.csv) includes both openings, all ten starts",
        "and the three numerical settings. See the [per-tip bounds](shoulder_tips.csv)",
        "for legacy counts, sample times and local witness points. Rackinset 32",
        "loses its patch entirely at order 4. Cases 34 and 38 exceed 12 mm",
        "at that order. At the finer mesh the largest drift is",
        f'{max(a["slide_mm"] for a in rows[20:]):.2f} mm. Retain the initial',
        "crossings and repeat the higher order on the fine mesh. Resolve time",
        "and space separately with a common rate and the same material patch.",
        "Compare rounded ends only with a matching collision test at both ends.","",
        *device_report(g["shoulder"]),"",*sources(g),"",
        "Regenerate with `python -m scripts.shoulder_report`.",""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(9_000_000):
        g=groups(INPUTS)
        rows,hits=results(g)
        style()
        plot(g)
        write_table(E/"shoulder.csv",rows)
        write_table(E/"shoulder_tips.csv",hits)
        (E/"shoulder.md").write_text(report(g))
