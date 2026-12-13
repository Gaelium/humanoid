"""F36e. Separate mechanical grip loss, geometry and approach by distance to the edge."""
from collections import Counter
import numpy as np
from robot.storage import Budget
from scripts.inset_trials import OFFSETS
from scripts.cloth_report import groups,perf,write_table,style,E,save,plt,COLORS,sources,device_report

INPUTS="rackinset rackpick"
DIST=sorted(OFFSETS)
WIDTH=(36,22)


def observations(g):
    old=g["rackpick"]
    starts=g["rackinset"]
    assert len(old)==48 and len(starts)==56
    rows=[]
    for r in starts:
        c,m=r["initial"],r["metrics"]
        w=round(1000*c["opening"])
        d=c["inset_mm"]
        j=m["jaw_drive"][0]
        a=m["at_lift"]
        both=c["layers"]==2
        assert c["design"]=="packed155" and c["series"] and m["slide_mass_g"]==116.333333
        assert c["speed_gate"] and c["cutback"]==.014 and c["gripper"]=="stepped"
        assert c["center"]==[(d-120)/1000.,0] and a["time_s"]==1.87
        assert (r["outcome"]=="pass")== (not r["events"])
        src=None
        if d in (1,120):
            src=old[c["matched_case"]]
            assert src["initial"]==dict({k:v for k,v in c.items() if k not in
                                    ("inset_mm","matched_case","observe_gather")},design="packed")
            assert r["assets_sha256"]==src["assets_sha256"]
        rows.append(dict(id=r["id"],case=r["case"],inset_mm=d,opening_mm=w,layers=c["layers"],
            plant=c["series"]["plant"].upper(),passed=not r["events"],events=" ".join(r["events"]),
            raised_pct=100*m["mass_fraction"],held_pct=100*m["held_fraction"],hold_min_mm=m["hold_min_mm"],
            slide_mm=m["slide_mm"],patch_size=m["patch_size"],rise_mm=m["lower_mm"][0] if both else None,
            drift_mm=m["lower_mm"][1] if both else None,bottom_N=m.get("lower_dwell_N"),
            ridge_mm=a["ridge_mm"],gap_mm=a["gap_mm"],under_mm=a["underside_mm"],
            early_contact_pct=100*a["both_fraction"],jaw_indent_mm=m["jaw_indent_mm"],
            pressure_kPa=m["pressure_kPa"],peak_N=m["peak_jaw_N"],release_mm=m["release_mm"],
            slide_mass_g=m["slide_mass_g"],float_mm=j["float_mm"],shaft_mm_s=j["speed_mm_s"],
            slider_mm_s=j["slider_mm_s"],max_mm_s=m["jaw_m_s"]*1000.,peak_Nm=j["peak_Nm"],
            rms_Nm=j["rms_Nm"],motor_limit_ms=j["limited_ms"],spring_N=j["peak_N"],
            reference=src["id"] if src else None,
            same_flags=src["events"]==r["events"] if src else None,
            delta_mass_pt=100*(m["mass_fraction"]-src["metrics"]["mass_fraction"]) if src else None,
            delta_slide_mm=(m["slide_mm"]-src["metrics"]["slide_mm"] if src and
                None not in (m["slide_mm"],src["metrics"]["slide_mm"]) else None),**perf(r)))
    assert {(r["opening_mm"],r["inset_mm"],r["layers"],r["plant"]) for r in rows}=={
        (w,d,n,p) for w in WIDTH for d in DIST for n in (1,2) for p in ("M1","M6")}
    return rows


def passing(rows,w):
    complete=[all(r["passed"] for r in rows if r["inset_mm"]==d and r["opening_mm"]==w)
              for d in DIST]
    last=next((d for i,d in enumerate(DIST) if all(complete[i:])),None)
    interior=[DIST[i] for i in range(1,len(DIST)-1) if all(complete[i-1:i+2]) and
              min(DIST[i]-DIST[i-1],DIST[i+1]-DIST[i])>=10]
    return last,interior,[d for d,ok in zip(DIST,complete) if ok]


def plot(g):
    rows=observations(g)
    fig,axes=plt.subplots(2,3,figsize=(14.2,8.1))
    fig.subplots_adjust(top=.825,left=.076,right=.972,wspace=.28,hspace=.47,bottom=.16)
    fig.text(.02,.945,"A pinch can lift the cloth and still miss the grip criteria",fontsize=18,weight="bold")
    fig.text(.02,.90,"Unbroken surface   /   155 mm hand   /   14 mm shoulder   /   10 mm mesh   /   Known-state simulation")
    for j,(key,title) in enumerate((("passed","Passed all checks  ·  count of 4"),
              ("raised_pct","Mass lifted 25 mm or more  ·  %"),("ridge_mm","Ridge at 1.87 s  ·  mm"),
              ("drift_mm","Lower layer center motion  ·  mm"),
              ("slide_mm","Nearby material drift  ·  mm"),("slider_mm_s","Peak slider speed  ·  mm/s"))):
        ax=axes.flat[j]
        ax.set_title(title,pad=11,loc="left",fontsize=11)
        ax.set_axisbelow(True)
        ax.grid(axis="y",color="#e1e6eb")
        ax.set_xticks(np.arange(len(DIST)),DIST)
        if j>=3:
            ax.set_xlabel("Inset  ·  mm")
        if j==0:
            for h,w in enumerate(WIDTH):
                value=[sum(r["passed"] for r in rows if r["inset_mm"]==d and r["opening_mm"]==w)
                       for d in DIST]
                ax.bar(np.arange(len(DIST))+(h-.5)*.36,value,.33,color=COLORS[h])
            ax.set_ylim(0,4.35)
            ax.set_yticks(range(5))
            continue
        for h,w in enumerate(WIDTH):
            for n in (1,2):
                if j==3 and n==1:
                    continue
                data=[r for r in rows if r["opening_mm"]==w and r["layers"]==n and r[key] is not None]
                x=[DIST.index(r["inset_mm"])+(h-.5)*.38+(n-1.5)*.15+(.025 if r["plant"]=="M1"
                    else -.025) for r in data]
                y=[r[key] for r in data]
                if key=="slide_mm":
                    y=np.minimum(y,16)
                ax.scatter(x,y,marker=("o" if n==1 else "^"),s=30,edgecolors=COLORS[h],
                           c=[COLORS[h] if r["passed"] else "white" for r in data])
        if j==4:
            ax.axhline(12.,ls="--",color="#475861",lw=.9)
            ax.text(.015,.87,"↑ 71",transform=ax.transAxes,fontsize=8)
        if j==5:
            ax.axhline(40.,ls="--",color="#475861",lw=.9)
        if j in (2,3,5):
            ax.set_ylim(bottom=-1 if j==2 else 0.)
    from matplotlib.lines import Line2D
    keys=[Line2D([],[],lw=5,color=COLORS[h],label=f"{w} mm opening") for h,w in enumerate(WIDTH)]
    for mark,lab,fill in (("o","One layer",True),("^","Two layers",True),("o","Failed gate",False)):
        keys.append(Line2D([],[],ls="",marker=mark,markeredgecolor="#354754",
                           markerfacecolor="#354754" if fill else "white",label=lab))
    fig.legend(handles=keys,ncol=len(keys),loc="lower center",bbox_to_anchor=(.5,.035),frameon=False)
    fig.text(.5,.018,"Equal spacing between tested insets. Both motor fits shown. Missing grip patches have no drift score.",
             ha="center",fontsize=9)
    save(fig,"inset")


def summary(g):
    rows=observations(g)
    prior=[r for r in rows if r["reference"]]
    assert len(prior)==16
    miss=Counter(r["events"] for r in rows if r["events"])
    assert set(miss)=={"contact lift slide","slide","face_into_hand"}
    counts=[]
    for d in DIST:
        line=[str(d)]
        for w in WIDTH:
            subset=[r for r in rows if r["opening_mm"]==w and r["inset_mm"]==d]
            for n in (1,2):
                pair=[r for r in subset if r["layers"]==n]
                assert len(pair)==2 and len({r["events"] for r in pair})==1
                flag=pair[0]["events"]
                line.append({"":"2/2","contact lift slide":"miss","slide":"drift",
                             "face_into_hand":"geometry"}[flag])
        counts.append("| "+" | ".join(line)+" |")
    out=[]
    for w in WIDTH:
        last,interior,good=passing(rows,w)
        out.append(f"| {w} | {', '.join(map(str,good))} | {last} | {', '.join(map(str,interior)) or 'None'} |")
    assert not any(passing(rows,w)[1] for w in WIDTH)
    contacts=[r for r in rows if r["events"]=="face_into_hand"]
    low=[r for r in rows if r["layers"]==2]
    def peak(key,pool=rows):
        return max(r[key] for r in pool if r[key] is not None)
    text=f"""# Where can the hand pick up flat cloth?

![Aperture and placement](figures/inset.svg)

**{sum(r["passed"] for r in rows)}/56 passed** on a free, unmarked
240 × 180 mm piece on a continuous table. No sampled point
had qualifying neighbors on both sides. Delay selection for
a fold until a finer placement and contact check.

## F36e · interval check

Move both fingertips together along the 240 mm direction.
One layer tests initial pickup. Two coincident free pieces
test removing only the upper article. Each cell combines M1
and M6 with exactly the same flags. A word denotes two
failures. A miss lost contact, lift and drift. Geometry
denotes the existing face intrusion flag. Each drift-only
failure exceeded 12 mm. Retain all failures in the count.

| Inset mm | 36 mm, one | 36 mm, two | 22 mm, one | 22 mm, two |
|---:|---:|---:|---:|---:|
{chr(10).join(counts)}

| Opening mm | All four pass at mm | First with all larger passing, mm | Eligible interior mm |
|---:|---|---:|---|
{chr(10).join(out)}

The final column needs the previous and next tested insets
to pass across both motors and layer counts, each at least
10 mm away. A suffix including only the center leaves no
neighbor beyond it. The tests do not establish behavior in
the intervals between observations. At 21 and 31 mm the
preferred aperture reverses. At 41 mm each opening fails
on the pair of layers. Avoid a policy based only on getting
farther from an edge.

## Limits of the contact model

There were {miss["contact lift slide"]} misses, {miss["slide"]} isolated
drift failures and {len(contacts)} geometry flags. On the geometry
failures the largest sampled compression was {peak("jaw_indent_mm",contacts):.3f}
mm. With a 1.5 mm cloth radius the separate midsurface
intrusion gate is 2.0 mm of compression at a sampled point.
A continuous triangle test can still fail between samples.
The original stepped-root check omitted a thin region at
the inside corner. See [F36h](../paper/experiments.md) and
the [revised guard](../robot/inside_corner.py). These are
the original flags. Potential extra failures remain open
until the revised tests and independent triangle audit.

Maximum lower-layer rise {peak("rise_mm",low):.3f} mm and center motion
{peak("drift_mm",low):.3f} mm. The dwell measures material above 25 mm
from its initial low point, taking the least fraction over
3.05–3.35 s. Drift tracks vertices near either pad from 2.08 s,
including unloaded material. An empty set fails. The only
values clipped in the chart are the two large edge drifts.
The full table retains them.

## Match to the earlier slide

Change the simulated slide from 109 to 116.333 g at fixed
120 g carrier. Length enters this local model through mass.
Both use a guided wrist. Of the 16 paired starts at 1 and 120 mm,
{sum(r["same_flags"] for r in prior)} reproduced the earlier flags.
Maximum absolute change in retained mass
{max(abs(r["delta_mass_pt"]) for r in prior):.3f} percentage points and drift
{max(abs(r["delta_slide_mm"]) for r in prior if r["delta_slide_mm"] is not None):.3f} mm
where both patches exist. The new maximum slider speed is
{peak("slider_mm_s"):.3f} mm/s. Neither model includes arm deflection
or significant variation in surface properties.

[All starts and pairs](inset.csv) · [previous hand](bite.md).
Regenerate with `python -m scripts.inset_report`.
"""
    return "\n".join([text,*device_report(g["rackinset"]),"",*sources(g),""])


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        g=groups(INPUTS)
        style()
        write_table(E/"inset.csv",observations(g))
        plot(g)
        (E/"inset.md").write_text(summary(g))
