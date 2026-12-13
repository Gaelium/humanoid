"""F36w. Separate width, contact sampling, cloth mesh and passive friction."""
from collections import Counter
from itertools import combinations
from robot.storage import Budget
from robot import fingers,ledger

from scripts import early_pick,wide_cloth,mesh_report,sites_report
from scripts.cloth_report import E,groups,write_table,device_report,style,save,plt,COLORS,sources

INPUTS="rackpick earlycloth widecloth"
TABLES=("widecloth","widepairs","widesites")


def results(g):
    wide=g["widecloth"]
    assert len(wide)==17 and [r["initial"] for r in wide]==list(wide_cloth.pickup())
    old=[g["earlycloth"][i] for i,c in wide_cloth.matched()]
    data={}
    rows=[]
    for r in old+wide:
        c=r["initial"]
        sheet,x,n=fingers.fabric(c)
        tips=fingers.tips(c)
        geometry=[sheet.hash(),[(0.,0.,-.020,.5,.4,.020)],[t.__dict__ for t in tips],x[::n].tolist()]
        assert ledger.digest(ledger.canonical(geometry).encode())==r["assets_sha256"]
        a=early_pick.observe(r,g)
        a.update(sheet=sheet.hash(),start=ledger.digest(x.tobytes()))
        assert a["method"]=="Early A" and a["site"]=="Center" and a["motor"]=="M1"
        assert not (r["interventions"] or r["retries"]) and r["mode"]=="M"
        a.update(strip_mm=round(c.get("strip_span",.044)*1000),friction=c.get("friction_model","ideal"),
                 cartridge=c["series"].get("cartridge"),reserve=max(a["shaft_mm_s"],a["speed_mm_s"])<=36.)
        rows.append(a)
        data[r["id"]]=a
    pairs=[]
    tagged=[]
    def compare(a,b,tag):
        x,y=data[a["id"]],data[b["id"]]
        c,d=a["initial"],b["initial"]
        same=a["code_sha256"]==b["code_sha256"]
        assert same and a["environment"]==b["environment"]
        if tag=="Width":
            assert d==dict(c,strip_span=.064)
        elif tag=="Friction":
            assert d==dict(c,friction_model="slide") and c["friction_model"]=="hard"
        elif tag=="Assembly":
            assert d in list(wide_cloth.endpoints(c))
        else:
            assert d==dict(c,mesh=d["mesh"],order=d["order"])
        if x["level"]==y["level"]:
            assert (a["assets_sha256"]==b["assets_sha256"])==(tag!="Width")
            assert x["sheet"]==y["sheet"] and x["start"]==y["start"]
        q=mesh_report.check(x,y,tag)
        q.update(before=x["friction"],after=y["friction"],grid_1=x["grid"],grid_2=y["grid"],
                 same_source=same,change_left_mm=y["left_mid_mm"]-x["left_mid_mm"],
                 change_right_mm=y["right_mid_mm"]-x["right_mid_mm"])
        pairs.append(q)
        for kind in sites_report.SET:
            v=sites_report.compare(a,b,kind,(x["level"],y["level"]))
            tagged.append(dict(**v,comparison=tag))
    for a,b in zip(old,wide[:9],strict=True):
        compare(a,b,"Width")
    for i in range(3):
        for (a,b),tag in zip(combinations(wide[i:9:3],2),("Pressure","Mesh","Both"),strict=True):
            compare(a,b,tag)
    for i,j in enumerate((0,2,6,8)):
        a,b=wide[9+2*i:11+2*i]
        for v in (a,b):
            compare(wide[j],v,"Assembly")
        compare(a,b,"Friction")
    for i in range(9,13):
        compare(wide[i],wide[i+4],"Pin mesh")
    assert len(rows)==26 and len(pairs)==34 and len(tagged)==102
    return rows,pairs,tagged


def plot(g):
    rows,_,_=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.45,5.6))
    fig.subplots_adjust(left=.075,bottom=.232,right=.98,top=.795,wspace=.23)
    fig.text(.026,.931,"The wider fingertip keeps its grip, but lift height changes with mesh",fontsize=15.,weight="bold")
    fig.text(.026,.873,"64 mm end    /    14 mm projection    /    M1 powered hand    /    96 kHz    /    ordinary flat surface    /    240 × 180 mm sheet",size=9.3,color="#495e68")
    for j,label in enumerate(("One layer · 36 mm","One layer · 22 mm","Two layers · 36 mm")):
        z=rows[9+j:18:3]
        for ax,key in ((a,"hold_min_mm"),(b,"slide_mm")):
            ax.plot([0,1,2],[r[key] for r in z],label=label,color=COLORS[j],lw=1.8,marker=("o","s","^")[j],ms=6.,
                    linestyle=("-","--","-.")[j],markerfacecolor="white")
            ax.set(xticks=[0,1,2],xticklabels=["10 mm · Q2","10 mm · Q4","5 mm · Q2"],xlim=(-.17,2.17))
    a.set(ylabel="Minimum crest during hold (mm)",ylim=(74.,89.))
    a.legend(loc="upper left",frameon=False,fontsize=8.6)
    b.set(ylabel="Peak nearby-vertex motion (mm)",ylim=(-.5,13.))
    b.axhline(12.,ls="--",c="#5e6771",lw=1.)
    b.text(2.11,12.23,"12 mm limit",size=8.4,color="#5e6771",ha="right")
    fig.text(.028,.095,"Q denotes pressure sampling order. The middle and right settings use the same nominal pressure spacing. All three paths retain the original gates.",fontsize=9.,color="#455c6a")
    fig.text(.028,.047,"These nine comparisons use the ideal Early spring. The separate eight pin-driven tests keep the model of slide friction explicit.",fontsize=9.,color="#455c6a")
    save(fig,"widecloth")


def report(g):
    z,p,t=results(g)
    old=z[:9]
    wide=z[9:]
    counts=Counter(x["comparison"] for x in p if x["qualifies"])
    assert counts==Counter(Pressure=1,Width=5,Assembly=8,Friction=4)
    assert all(x["strict_pass"] and x["reserve"] and x["held_pct"]==100. for x in wide)
    lines=["# F36w · take the 64 mm end to the laundry table","",
        "![Height and nearby material shift](figures/widecloth.svg)","",
        "**17 of 17 pickups pass their individual checks. None of",
        "the seven mesh-only pairs agree.** The wider end can acquire",
        "and release this flat proxy in simulation. Preserve it for",
        "mechanical tests, withhold qualification and keep the",
        "44 mm end as a control.","",
        "## Common starts","",
        "One guided 155 mm hand moves down on an uninterrupted",
        "flat table above a 240 × 180 mm rectangular proxy. No",
        "attached nodes or artificial folds. The hand grips in",
        "the center at a 36 or 22 mm opening. The two-layer start",
        "uses 36 mm. Both layers are free and initially aligned.",
        "M provides the pose. The test has a 14 mm projection and",
        "a 64 mm wide contact end, Early M1, 96 kHz, feedback on",
        "bus position A and the existing release. Use 116.33 g",
        "nominal moving mass. This isolates geometry. It does not",
        "load the complete CAD assembly or activate optical sensing.",
        "Compare [the earlier 44 mm end](earlycloth.md) separately.",
        "All 26 rows use the same solver source. Reconstructed digests",
        "include the individual fingertip shape, rest sheet and table.",
        "Identical mesh rows also match full initial position hashes.","",
        "## What changed when widening the grip","",
        "| Layers | Open (mm) | Grid | Crest, 64 mm | Raised (%) | Nearby shift (mm) | Peak speed, 44 → 64 (mm/s) | Peak force, 44 → 64 (N) |",
        "|---:|---:|---|---:|---:|---:|---:|---:|"]
    for a,b in zip(old,wide[:9],strict=True):
        lines.append(f'| {b["layers"]} | {b["opening_mm"]} | {b["grid"]} | {b["hold_min_mm"]:.2f} | '
                     f'{b["raised_pct"]:.2f} | {b["slide_mm"]:.2f} | {a["speed_mm_s"]:.2f} → {b["speed_mm_s"]:.2f} | '
                     f'{a["force_N"]:.2f} → {b["force_N"]:.2f} |')
    lines+=["","The original nearby-point statistic stays below 12 mm.",
        "Crest is the minimum of the highest vertex's elevation over",
        "the 0.30 s hold, in mm. Raised is the smallest modeled mass",
        "fraction at least 25 mm above the initial lower surface of",
        "the moving sheet in that window. Neither metric establishes",
        "a complete lift. Both fingers exceed the load threshold",
        "throughout the hold in all 17 runs. Release leaves at least",
        "102 mm clearance. In seven two-layer runs the lower sheet",
        "receives zero direct finger load, moves at most 0.024 mm in",
        "the plane by center and rises at most 1.944 mm at any point.",
        "Keep this partial lift separate from extracting an item",
        "from a mixed pile.","",
        "Only one of three pressure-only pairs agrees, the two-layer",
        "case. Both one-layer starts show sensitivity. For 36 mm at",
        "10 mm Q2, speed changes from 25.05 to 35.58 mm/s with width.",
        "At the same pitch, changing Q2 to Q4 on that wide hand",
        "changes nearby shift from 9.93 to 0.11 mm. A 5 mm Q2",
        "repeat gives 8.59 mm. The 10 mm Q4 and 5 mm Q2 pressure",
        "grids have the same nominal spacing. Zero of 170 comparable",
        "tagged sites are common to both left-finger sets on that",
        "start. Hence a shift difference includes changes in which",
        "material becomes loaded. It cannot isolate friction.","",
        "## Test the fitted cartridge at both 36 mm starts","",
        "| Layers | Grid | Slide rule | Crest (mm) | Nearby shift (mm) | Rack (mm/s) | Spring (N) |",
        "|---:|---|---|---:|---:|---:|---:|"]
    for x in wide[9:]:
        lines.append(f'| {x["layers"]} | {x["grid"]} | {x["friction"]} | {x["hold_min_mm"]:.2f} | '
                     f'{x["slide_mm"]:.2f} | {x["slider_mm_s"]:.2f} | {x["spring_N"]:.2f} |')
    lines+=["","All eight ideal-to-center-pin comparisons and all four",
        "friction-rule contrasts stay within the F36d limits.",
        "The largest friction change in crest height is 0.071 mm",
        "and the largest change in peak finger force is 0.355 N.",
        "All four pin mesh comparisons miss at least the height,",
        "raised mass and speed tolerances. Retain the [unpowered",
        "slide discriminator](../hardware/slide.md) and inspect",
        "the 0.42 mm/s residual speed margin on the ideal case.","",
        "## Reproduction","",
        "The [observations](widecloth.csv) include the nine controls.",
        "Read the [34 contrasts](widepairs.csv) with the same F36d",
        "limits. Only the three pressure, three mesh, three combined",
        "and four pin mesh changes are numerical refinements. Width,",
        "pin assembly and friction are design comparisons. Review",
        "the [102 tagged sets](widesites.csv) before interpreting",
        "loaded versus nearby shift. Run `python -m scripts.wide_report`.","",
        *device_report(g["widecloth"]),*sources({"widecloth":g["widecloth"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        g=groups(INPUTS)
        for key,rows in zip(TABLES,results(g),strict=True):
            write_table(E/(key+".csv"),rows)
        style()
        plot(g)
        (E/"widecloth.md").write_text(report(g))
