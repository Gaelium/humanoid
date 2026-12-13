"""F39c–e. Independent jaw slides, tolerance and tooth clearance."""
import json
from pathlib import Path

import numpy as np
from robot import jaw_guide as guide
from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from scripts import tooth_trials as coarse,gear_refine as fine,guide_trials as test
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.hub_report import check

INPUTS="jawguide toothfit gearstep"


def rack_check(g):
    target=coarse.choice(g["toothfit"])
    base=ROOT/"hardware"/"cad"
    d=json.loads((base/"rack_check.json").read_text())
    assert d["id"]==target["id"] and d["asset"]==target["assets_sha256"]
    assert d["implementation"]==hash_file(base/"rack_check.py")
    assert d["cad_lock"]==hash_file(base/"requirements.lock")
    assert d["phases"]==720 and len(d["tests"])==30
    comb=set()
    for t in d["tests"]:
        q=t["offset_mm"]
        comb.add((t["start_mm"],t["side"],q))
        assert t["checks"]==721 and t["intersections"]==721*(abs(q)>.05)
    assert len(comb)==30 and {k[1] for k in comb}=={-1,1}
    assert {k[2] for k in comb}=={0.,.025,-.025,.1,-.1}
    return d


def results(g):
    slides,tooth=[],[]
    for c,r in zip(test.cases(),g["jawguide"],strict=True):
        check(r,c,guide)
        m=r["metrics"]
        row=dict(id=r["id"],guide=c["guide"],face=c["face"],ratio=c["tangent"],
                 passed=not r["events"],issues=" ".join(r["events"]))
        for k,v in m.items():
            if isinstance(v,list):
                row.update({k+"_"+str(i):x for i,x in enumerate(v)})
            else:
                row[k]=v
        slides.append(row)
    assert test.select(g["jawguide"])=="MGN9H"
    assert coarse.choice(g["toothfit"])["case"]==28
    for name,cases in (("toothfit",coarse.cases()),("gearstep",fine.trials())):
        for c,r in zip(cases,g[name],strict=True):
            assert r["initial"]==c
            m=r["metrics"]
            parent=g["toothfit"][c.get("prior",r["case"])]
            p=parent["metrics"]
            assert parent["assets_sha256"]==r["assets_sha256"]
            assert m["phases"]==720*c.get("refine",1)
            assert abs(m["combined_um"]-m["max_um"]-30.)<2.e-6
            assert p["min_um"]<=m["min_um"]<=m["sample_min_um"]<=p["sample_min_um"]
            assert p["max_um"]>=m["max_um"]>=m["sample_max_um"]>=p["sample_max_um"]
            assert min(m["rail_end_mm"],m["engagement_mm"],m["root_mm"])>0.
            assert (m["min_um"]>0 and m["combined_um"]<=45.)==(not r["events"])
            row=dict(id=r["id"],coarse=parent["id"],segments=c["segments"],
                     pitch_play_mm=c["play_mm"],error_mm=c["error_mm"],
                     passed=not r["events"],issues=" ".join(r["events"]))
            row.update({k:v for k,v in m.items() if not isinstance(v,list)})
            tooth.append(row)
    rack_check(g)
    return slides,tooth


def plot(g):
    slides,teeth=results(g)
    rows=[r for r in slides if r["face"]=="full" and r["ratio"]==.85]
    fig,axes=plt.subplots(1,2,figsize=(11.8,5.6),gridspec_kw=dict(width_ratios=[.85,1.18]))
    fig.subplots_adjust(left=.106,right=.966,bottom=.211,top=.751,wspace=.34)
    fig.suptitle("Slide capacity and the cost of a running fit",ha="left",x=.042,y=.963,weight="bold",fontsize=18)
    fig.text(.042,.855,"Static geometry   /   36 N per jaw   /   108 mm opening   /   no bench data",fontsize=10.8)
    ax=axes[0]
    vals=[r["factor"] for r in rows]
    ax.barh(range(len(rows)),vals,color=[COLORS[0] if r["passed"] else "#a2b6c5" for r in rows],height=.65)
    for j,m in enumerate(vals):
        ax.text(m+.07,j,f"{m:.2f}",va="center",fontsize=8.4)
    ax.set_yticks(range(len(rows)),[r["guide"] for r in rows])
    ax.invert_yaxis()
    ax.axvline(2.,color=COLORS[1],linestyle="--",linewidth=1)
    ax.set(xlabel="Static margin, full face at 0.85 tangent ratio",xlim=(0,5.05))
    ax.set_title("A    Only the 9H clears both gates",loc="left")
    ax=axes[1]
    ax.axhline(45.,color=COLORS[1],linestyle="--",linewidth=1)
    ax.axvline(0,color="#556674",linestyle=":",linewidth=1)
    for j,k in enumerate((0.,.02,.1)):
        data=[r for r in teeth if r["segments"]==48 and r["error_mm"]==k and r["phases"]==720]
        xs=[r["min_um"] for r in data]
        ys=[r["combined_um"] for r in data]
        ax.plot(xs,ys,"o-",c=[COLORS[0],"#426485","#bd6143"][j],ms=5,lw=1.3,
                label=f"±{k*1000:g} µm" if k else "Exact centers")
    for j,r in enumerate(teeth[-3:]):
        x,y=r["min_um"],r["combined_um"]
        ax.plot([x],[y],marker="o",markersize=9,mfc="none",mec="#102a39",label="Refined" if not j else None)
    ax.annotate("Fit coupon",xy=(22,108),xytext=(48,159),fontsize=9,arrowprops=dict(arrowstyle="->",lw=.8))
    ax.text(-140,52,"45 µm budget",color=COLORS[1],fontsize=9)
    ax.set(xlabel="Minimum running clearance (µm)",ylabel="Maximum one-way play incl. hub (µm)",
           xlim=(-150,173),ylim=(0,360))
    ax.legend(loc="upper left",fontsize=8.4,ncol=2,frameon=False)
    ax.set_title("B    Bounds over a full tooth pitch",loc="left")
    fig.text(.042,.04,"Gray bars miss space or load limits. The lines connect six backlash settings. Rings repeat three cases at 8× phase resolution.",fontsize=9.1)
    save(fig,"gear")

def report(g):
    d=rack_check(g)
    lines=["# Sizing the slide and fitting the gear pair","",
           "![Combined load and running clearance](figures/gear.svg)","",
           "## F39c · one guide per moving jaw","",
           "The MGN9H block and a 100 mm rail per side are the only",
           "combination to pass all six load and space screens. The",
           "longer 12H handles larger moments but leaves only 0.10 mm",
           "at the rail ends. No candidate preserves the initial 11 mm",
           "front web. The 9H leaves 4.6 mm. Two blocks and two",
           "rails add up to 128 g per hand.",
           "The front linkage and all other moving parts still count.","",
           "| Size | Passed | Worst margin | Guide pair (g) | End (mm) | Web (mm) |",
           "|---|---:|---:|---:|---:|---:|"]
    for key in guide.DATA:
        series=[r for r in g["jawguide"] if r["initial"]["guide"]==key]
        m=min((r["metrics"] for r in series),key=lambda v:v["factor"])
        lines.append(f"| {key} | {sum(not r['events'] for r in series)}/6 | {m['factor']:.3f} | "
                     f"{m['combined_g']:.0f} | {m['end_mm']:.2f} | {m['web_mm']:.1f} |")
    lines+=["","At 36 N normal and up to 30.6 N tangential per jaw the",
            "three independent moment peaks on the selected slide are",
            "2.50, 2.89 and 2.81 N m about X, Y and Z. The worst",
            "simultaneous normalized sum is 0.434, above the 1/3 limit",
            "for a tripled reaction. This rejects the impact screen.",
            "The nominal margin is the reciprocal of that sum. Apply",
            "each of the 32 sign choices to the normalized force and",
            "moment vector. For each, maximize the linear form on the",
            "disk by adding the tangent limit times the Euclidean norm",
            "of its two coefficients. Convexity in each position",
            "coordinate permits testing only corners. This checks a",
            "static design rule. Measured preload, load sharing, shock",
            "and life remain open.","",
            "See [HIWIN, printed pp. 88–89](https://s3.amazonaws.com/www.motionusa.com/hiwin/2025/Linear-Guideway-Catalog-2025.pdf#page=91)",
            "for load, moment, mass and envelope inputs. The data refer",
            "to rated products. A different vendor needs separate tests.",
            f"Source file digest `{guide.SOURCE}`.","",
            "## F39d–e · clearance before calibration","",
            "The first screen passed 0/36 when both fit and lost motion",
            "were required. A coarse angular bound rejected one ideal",
            "mesh that clears after refinement. With ±20 µm center",
            "error and ±20 µm combined flank error applied together,",
            "the best refined running pair still has a one-way bound",
            "of 88.03 µm including the hub. The prior 45 µm allowance",
            "cannot be assumed for this mechanism.","",
            "| Parent | Phase samples | Pitch gap (µm) | Error (µm) | Min (µm) | Max (µm) | Max + hub (µm) |",
            "|---|---:|---:|---:|---:|---:|---:|"]
    for n,r in zip(fine.PICKS,g["gearstep"],strict=True):
        for a in (g["toothfit"][n],r):
            c,m=a["initial"],a["metrics"]
            lines.append(f"| {n} | {m['phases']} | {1000*c['play_mm']:.0f} | {1000*c['error_mm']:.0f} | "
                         f"{m['min_um']:.3f} | {m['max_um']:.3f} | {m['combined_um']:.3f} |")
    lines+=["","Min and max bound one-way movement at the pitch radius",
            "over a complete pitch, including unsampled phases. The",
            "minimum is a lower bound on room to run. The maximum",
            "is an upper bound on clearance to take up. A reversal",
            "can cross both sides of the gap. Relative to the nearest",
            "sample, allow tip motion 11 Δq/10 vertically, and that",
            "amount plus rack travel Δq horizontally. Here Δq is half",
            "a pitch divided by the phase count. Clip each flank at",
            "the tip plane before bounding horizontal clearance. Apply",
            "this expansion both ways. Bound the root and finite ends",
            "independently. This represents straight polygon segments,",
            "rigid teeth and zero shaft deflection.","",
            f"The fit coupon uses `{d['id']}` and 48 facets per",
            "involute flank. An independent planar intersection test",
            "in the [CAD environment](../hardware/cad/rack_check.py)",
            "verified 12,978 clear positions at nominal and ±25 µm,",
            "and 8,652 intersections at ±100 µm. These are 721 rigid",
            "poses over each of three pitches at the start, middle and",
            "end of travel, two racks and five offsets. They verify",
            "phase and orientation. The certification above also checks",
            "between poses. Neither method tests rubbing or tooth",
            "strength. Preserve case 28 for the assembly. Carry its",
            "extra downstream play into command and contact tests.","",
            "## Reproduce","",
            "Run `python -m scripts.guide_trials`, `python -m scripts.tooth_trials`",
            "and `python -m scripts.gear_refine`, then the corresponding",
            "batches below. After `bash scripts/cad-setup.sh`, run",
            "`.local/cad/bin/python -m hardware.cad.rack_check` for",
            "the [independent intersections](../hardware/cad/rack_check.json).",
            "Run `python -m scripts.gear_report` for [guides](jawguide.csv),",
            "[teeth](toothfit.csv) and the plot.",""]
    return "\n".join(lines+sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        g=groups(INPUTS)
        slides,teeth=results(g)
        write_table(E/"jawguide.csv",slides)
        write_table(E/"toothfit.csv",teeth)
        plot(g)
        (E/"gear.md").write_text(report(g))
