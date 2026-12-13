"""F45a,b. Force balance, passive placement and physical failure controls."""
import numpy as np

from hardware.cad import seated_check as check
from hardware.fea import seat_balance as eq
from robot.storage import Budget
from scripts.cloth_report import plt,style,COLORS,save,E,write_table

TABLES=("seat_balance","seated","seat_paths")
NAMES={"short":"8 mm support","long":"38 mm support"}


def compact(p):
    # Keep enough figures to check the residual gates independently of rounding.
    return {k:round(float(v),10) if isinstance(v,(float,np.floating)) else v for k,v in p.items()}


def results(local=False):
    d=check.check(local=local)
    loads=[compact(p) for p in eq.cases()]
    assert len(loads)==248
    bodies=[]
    paths=[]
    for key in ("short","long"):
        item=d["designs"][key]
        row=item["seat"]
        gap=d["controls"]["old_gap_mm"]
        b=item["bodies"]
        stem=item["files"]["stem"]
        bodies.append(dict(seat=key,length_mm=eq.LENGTHS[key]-126.,pilots=2*len(eq.LOCS[key]),
                           shape_check=item["passed"],old_gap_mm=gap,new_gap_mm=row["gap_mm"],
                           mismatch_mm3=d["controls"]["mismatch_mm3"],area_mm2=row["seat_mm2"],
                           ideal_mm2=round(check.area(key),6),
                           pos_x_mm3=row["offsets"][4][3],pos_z_mm3=row["offsets"][5][3],
                           neg_z_mm3=row["offsets"][6][3],normal_mm3=row["offsets"][7][3],
                           access_mm3=max(row["access"].values()),skin_mm3=max(map(abs,row["common_volume_error_mm3"])),
                           tip_g=b["tip0"]["g"],slide0_g=b["slide0"]["g"],slide1_g=b["slide1"]["g"],
                           added_g=max(item["added_g"]),stem_volume_mm3=stem["check"]["volume_mm3"],
                           stem_sha256=stem["step"]["sha256"]))
        for i,p in enumerate(item["poses"]):
            for side in (0,1):
                paths.append(dict(seat=key,i=i,side=side,**{k:p[k] for k in (
                    "half_gap_mm","twist_rad","float_mm","axial","pairs")},
                    overlaps=len(p["overlap_mm3"]),worst_mm=p["nominal"][side]["mm"],
                    inward_mm=p["inward"][side]["mm"],**{k+"_mm":v for k,v in p["added_mm"][side].items()}))
    return loads,bodies,paths


def envelope(rows,key,cut=True):
    return {(r["x_mm"],r["z_mm"]):r["tension_N"] for r in rows if
            r["seat"]==key and r["N"]==36. and r["access"]==cut}


def plot(tables):
    loads,bodies,paths=tables
    style()
    fig,ax=plt.subplots(1,2,figsize=(12.5,5.25))
    fig.subplots_adjust(left=.073,right=.974,bottom=.18,top=.74,wspace=.28)
    fig.suptitle("Moving the bearing forward reduces the required tension",fontsize=17,
                 x=.026,y=.975,ha="left",weight="bold")
    fig.text(.026,.863,"36 N normal force  /  rigid core  /  compression-only seat  /  axial pilot forces  /  lower bounds",
             fontsize=11)
    x=np.arange(126.,184.001,.1)
    for j,k in enumerate(("short","long")):
        p=envelope(loads,k)
        line=[eq.lower(k,q,0.,36.,True) for q in x]
        a=ax[0]
        a.plot(x,line,color=COLORS[j],label=NAMES[k],lw=2.3)
        xx,yy=zip(*[(u,t) for (u,z),t in p.items() if z==0.])
        a.scatter(xx,yy,color=COLORS[j],s=24,zorder=4)
        a=ax[1]
        zz=np.arange(-52.,52.1,.1)
        a.plot(zz,[eq.lower(k,155.,z,36.,True) for z in zz],color=COLORS[j],lw=2.3)
        xx,yy=zip(*[(z,t) for (u,z),t in p.items() if u==155.])
        a.scatter(xx,yy,color=COLORS[j],s=24,zorder=4)
    for a,title,xlabel in zip(ax,("A   Through the middle of the pad","B   Across the heel at X = 155 mm"),
                              ("Forward coordinate X  (mm)","Position across the jaw Z  (mm)"),strict=True):
        a.set(title=title,xlabel=xlabel,ylabel="Minimum total tension  (N)")
        a.grid(alpha=.17)
    ax[0].legend(frameon=False,loc="upper left")
    ax[0].set_xticks([126,134,145,155,164,176,184])
    ax[0].axvline(155,c="#556575",ls=":",zorder=0,lw=1.)
    ax[0].text(157.,154.,"189 N",color=COLORS[0],fontsize=10)
    ax[1].set_xticks([-52,-25,0,25,52])
    ax[1].axvspan(eq.MIN_Z,19.,color="#657d91",alpha=.12)
    ax[1].text(1.9,92,"Compression\npossible",color="#31475a",ha="center",fontsize=10)
    fig.text(.974,.024,"Markers show constrained solutions. Curves use moment arms. No preload, strength or deflection model.",
             ha="right",fontsize=9)
    save(fig,"seated")


def report(tables):
    loads,items,checks=tables
    a,b=items
    p,q=(envelope(loads,k) for k in ("short","long"))
    low=envelope(loads,"long",False)
    big=max(q,key=q.get)
    n=sum(v<1.e-6 for v in q.values())
    m=max(p.values())
    gate=q[155,0]<1.e-6 and max(q.values())<=m/2
    assert gate and m==450. and p[155,0]==189. and a["old_gap_mm"]==.2
    body="\n".join(f"| {NAMES[r['seat']]} | {r['pilots']} | {r['area_mm2']:.2f} | "
                   f"{r['tip_g']:.3f} | {r['slide0_g']:.3f} | {r['slide1_g']:.3f} | "
                   f"{r['added_g']:.3f} | {'Pass' if r['shape_check'] else 'Miss'} |" for r in items)
    probes="\n".join(f"| {x:.0f} | {z:.0f} | {p[x,z]:.2f} | {q[x,z]:.2f} | {low[x,z]:.2f} |"
                     for x,z in ((126,0),(130,0),(155,0),(170,0),(184,0),(184,32),(155,52),(155,-52)))
    cut=min(min(w[k+"_mm"] for w in checks) for k in ("block","rail","rack"))
    return f"""# Can the shoe actually sit on its support?

F45a,b · A static lower bound and 18 digital assembly checks.
The [previous tab](elastic.md) starts at Y = 5.0 mm, while the
rear pocket of the unfastened core ends at Y = 4.8. Taking up
the {a['old_gap_mm']:.2f} mm gap by moving the shoes would increase
the opposed opening by {2*a['old_gap_mm']:.2f} mm at the same carriage
position. The earlier fixed mount imposes seating. Keep that
assumption visible, including in the [dynamic response](decay.md).

Both revised pockets seat without moving the exterior. The 38 mm
support reduces the best possible required tension at X = 155,
Z = 0 under 36 N from {p[155,0]:.0f} N to {q[155,0]:.0f} N.
The largest lower bound falls from {m:.0f} N to {q[big]:.2f} N.
Advance the extended support to joint opening and flexibility tests.
No fastener specification follows from this calculation.

![Normal-force comparison](figures/seated.svg)

## Why the shorter tab needs tension

A central load at 155 mm misses the 134 mm end by 21 mm. The
widest possible reaction couple has just 4 mm between its
compressive edge and tensile pilot. Even perfect edge support
therefore needs at least 36 × 21 / 4 = 189 N in total tension
and 225 N in compression. A general distributed reaction can give
a different answer when it includes tensile tractions away from
the pilot centers. The earlier elastic field applies a prescribed
distribution with no screw constraints.

| X mm | Z mm | Short N | Long N | Long without groove N |
|---:|---:|---:|---:|---:|
{probes}

At 36 N the extended seat admits pressure-only balance on {n}/{len(q)}
positions in the relaxed footprint. The strongest lower bound is
at Z = {big[1]:.0f} mm. The access cut reduces the pressure envelope to
Z = {eq.MIN_Z:.3f} through 19 mm. Removing the other through-groove
and the holes from the interior does not change the convex hull
because its four extreme points remain. The slot in the shoe has
width 38.4, leaving 0.20 mm per side. The support is 38 mm wide.

The [equilibrium calculation](../hardware/fea/seat_balance.py)
uses compression at the four bounding corners and tensile force
only at two or four pilot centers. Both resultants must balance
normal force and moments around two axes. A nonnegative linear
program and its dual agree with independent moment ratios on
all {len(loads)} combinations at 10 and 36 N within 0.000001 N.
Force and moment errors remain below 0.000001 N and 0.0001 N mm.
The control with no groove keeps the full ±19 mm span. Extreme
loads at the curved tip are projected wrenches. Exclude tangential
forces, actual contact location, screw stiffness, preload, yielding,
prying, core flex and bearing pressure from this claim.

## Independent fit checks

| Support | Pilots | Nominal seat mm² | End g | Slide A g | Slide B g | Added per slide g | Fit |
|---|---:|---:|---:|---:|---:|---:|---|
{body}

Each slide includes its end. Two grams per pilot fastener is an
estimate. The longer pocket removes core stock while the support
and additional fasteners add mass. The [solid model](../hardware/cad/seated.py)
leaves the 64 mm nose, 104 mm heel and inside skin unchanged.
Plane intersection agrees with rectangle area minus the two circular
access cuts through the section and the core's clearance holes.
Moving 0.1999 mm toward the end or either side avoids detectable
overlap. A 0.21 mm displacement in each direction and 0.01 mm
closing displacement all produce overlap. The extended stem in the
short pocket intersects by {a['mismatch_mm3']:.3f} mm³.

Each of {len(checks)//2} layouts checks 2,080 pairs among 65 parts.
{sum(r['overlaps']>0 for r in checks[::2])} layouts exceed 0.001 mm³.
Minimum nominal cover separation is {min(r['worst_mm'] for r in checks):.3f} mm,
or {min(r['inward_mm'] for r in checks):.3f} mm after a 0.20 mm inward
shift. Minimum separation of added tab material from block, rack and
rail is {cut:.3f} mm. Access gauges use a bare core and a bare
support. The smooth grip skin covers the heads after installation.
The deeper rear opening still needs a seal. The changes have no
manufacturing, strength, wet handling or durability qualification.

[Fit sheet and passive test](../hardware/seat.md) · [Nominal loads](seat_balance.csv)
· [Assembly](seated.csv) · [All poses](seat_paths.csv) · [CAD manifest](../hardware/cad/seated.json)

```bash
python -m hardware.cad.seated_check
python -m scripts.seated_report
python -m scripts.seat_kit
```

The fit sheet and local verification require the original private
exports. Public tables reproduce from the compact manifest. See
the [protocol](../paper/experiments.md) for prior bounds.
"""


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        tables=results()
        for name,rows in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),rows)
        plot(tables)
        (E/"seated.md").write_text(report(tables))
