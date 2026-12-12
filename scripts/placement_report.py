"""Coarse motion gains and loss of grasp under pressure and material refinement."""
import json
import numpy as np

from robot.storage import Budget
from scripts.free_report import values,promote
from scripts.cloth_report import groups,sources,write_table,device_report,E,save,style,plt,COLORS

INPUTS="bareplace barerate barestep placefilm"
STEPS=["Time step","Denser contact","5 mm nodes","5 mm dense","Diagonal /","Diagonal \\"]
DRAG=("72","88","110","Inset −1.5 mm","Inset +3.5 mm","Layer μ .18","Layer μ .60",
      "Table μ .18","Table μ .60","Larger sheet")


def entry(r):
    c,m=r["initial"],r["metrics"]
    return dict(values(r),batch=r["batch"],case=r["case"],axial_damping=c.get("axial_damping",31.),
                reflected_kg=c.get("reflected_kg",0.),friction=c["friction"],layer_mu=c["layer_mu"],
                withdraw_mm=-1000*c["release_shift"],diagonal=c.get("diagonal","alternate"),
                order=c["order"],pitch=1000*c["size"][0]/(c["mesh"][0]-1),rate_hz=round(1/c["dt"]),
                speed_mm_s=1000*m["pair_speed_m_s"],hot_left_ms=m["excess_ms"][0],hot_right_ms=m["excess_ms"][1],
                peak_left_ms=m["jaw_peak_ms"][0],peak_right_ms=m["jaw_peak_ms"][1],
                pickup_points=min(m["patch_size"]),near_end_mm=m["near_edge_mm"][0],far_end_mm=m["far_end_mm"][0])


def changes(base,r):
    a,b=base["metrics"],r["metrics"]
    criteria=[("median","fold_mm",3.),("p90","p90_mm",5.),("far","stationary_mm",3.),
              ("area","projection",.02),("force","peak_jaw_N",a["peak_jaw_N"]*.20)]
    keys=("mesh","diagonal","dt","order")
    common=lambda x:{k:v for k,v in x["initial"].items() if k not in keys}
    assert common(base)==common(r)
    return [name for name,key,tol in criteria if abs(a[key]-b[key])>tol]+([] if promote(r) else ["gates"])


def plot(g):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.,5.6),width_ratios=(.97,1.12))
    fig.subplots_adjust(left=.075,right=.978,wspace=.41,top=.765,bottom=.20)
    fig.text(.038,.91,"A good fold that disappears on a finer mesh",weight="bold",fontsize=18)
    fig.text(.038,.842,"Bare 240 × 320 mm rectangle   /   guided hands   /   different pressure and material sampling   /   40 g reflected load")
    for k,(color,label) in enumerate(zip(COLORS[:2],["Open in place","Retract 18 mm"])):
        r=g["bareplace"][[6,8][k]]
        z=np.array(r["metrics"]["curve"])
        end=np.array(r["metrics"]["far_curve"])
        a.plot(z[:,0],z[:,3]-end[:,1],c=color,label=label,linewidth=2)
    a.axvspan(7.56,8.78,color="#e9e4da",alpha=.6,zorder=-4)
    a.axhline(0.,c="#587583",lw=.85)
    a.set(title="What changed during opening",xlim=(7.2,11.),ylim=(-64.,65.),
          xlabel="Simulation time (s)",ylabel="Near minus far edge position (mm)")
    a.text(7.67,51,"Open",color="#766d56")
    a.legend(frameon=False,fontsize=9,loc="lower right")
    x=np.arange(7)
    for j,kind in enumerate(("Locked rollers","Full R8")):
        first=[g["bareplace"][14],g["barerate"][0]][j]
        rows=[first]+g["barestep"][j::2]
        y=[r["metrics"]["fold_mm"] for r in rows]
        b.scatter(y,x+.11*(2*j-1),c=COLORS[j],s=30,marker=("o","s")[j],label=kind)
    b.axvline(15,c="#627886",lw=1.,ls="--")
    b.set(yticks=x,yticklabels=["48 kHz"]+STEPS,xlabel="Median fold mismatch (mm)",ylim=(6.56,-.6),xlim=(-5,145),
          title="From 48 to 96 kHz")
    b.legend(loc="lower right",fontsize=9,frameon=False)
    for axis in (a,b):
        axis.set_axisbelow(True)
        axis.grid(alpha=.19)
    fig.text(.038,.045,"The dashed line marks one gate. Both R8 mismatches above 120 mm followed missed pickup. Small errors can conceal slip or excessive speed.",fontsize=9)
    save(fig,"placement")


def results(g):
    plot(g)
    place,rate,steps,film=[g[k] for k in INPUTS.split()]
    ref=[place[14],rate[0]]
    flat=[r for rows in g.values() for r in rows]
    write_table(E/"placement.csv",list(map(entry,flat)))
    runs=json.loads((E/"placefilm.json").read_text())
    assert all(z["within"] and not z["exact"] for z in runs)
    assert [sum(not r["events"] for r in x) for x in (place,rate,steps)]==[7,6,8]
    assert [sum(promote(r) for r in x) for x in (place,rate,steps)]==[6,3,3]
    out=["""# Withdrawing as the fingers open

A backward palm motion improved one coarse-mesh fold. Refinement
changed pickup itself. Neither contact shape cleared the required
numerical checks. These are development simulations on a bare level
plane with an initially flat sheet and accurate state. No attachment,
slot, panel, prepared edge or programmed cloth motion. The wrist
requests pass a kinematic check. The rig has individual guides and
a lightweight opening drive. The [motor study](pendulum.md) rules
out transferring these results directly to the selected motor.

![Edge separation and sensitivity of mismatch](figures/placement.svg)

## F24c · position while releasing

Compare bareplace 6 and 8. Moving the hand 18 mm backward as
the fingers opened reduced median mismatch from %.1f to %.1f mm.
Both exceeded 40 mm/s by %.2f mm/s for %.3f ms per pair
during the earlier pickup, peaking at %.4f s. The move could
improve release geometry while leaving acquisition unchanged.
Of 22 settings, seven passed the basic screen. Six of those
also passed the tighter limits. All six used the locked cylinder.

Every input, timing and flag appears in the [per-attempt data](placement.csv).
A positive value for short means placing the lifted edge short
of the far end. Back is commanded withdrawal during release.
The first case of each shape had no added reflected mass.
The next ten per shape added 40 g per side.

| Case | Tip | Damping N s/m | Gap mm | Short mm | Height mm | Back mm | Peak mm/s | Drift mm | Fold mm | First flag |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"""%(
        place[6]["metrics"]["fold_mm"],place[8]["metrics"]["fold_mm"],
        entry(place[8])["speed_mm_s"]-40,entry(place[8])["hot_left_ms"],entry(place[8])["peak_left_ms"]/1000)]
    for r in place:
        z=entry(r)
        out.append(f"| {r['case']} | {z['method']} | {z['axial_damping']:g} | {z['opening_mm']:.0f} | "
                   f"{z['short_mm']:.0f} | {z['height_mm']:.0f} | {abs(z['withdraw_mm']):.0f} | "
                   f"{z['speed_mm_s']:.2f} | {z['drift_mm']:.2f} | {z['fold_mm']:.1f} | {first(r)} |")
    out+=["""
## F24d · higher damping behind the wide contact

All three nominal settings met the tighter screen. Perturbations
at 88 N s/m show how little this establishes. None of seven also
met the tighter criteria. Holding the mesh fixed and changing
only the intended position by 2.5 mm could lose the grasp. The
larger sheet failed at the original grip geometry.

| Change or damping N s/m | Peak mm/s | Dwell % | Fold mm | p90 mm | Stationary mm | First flag |
|---|---:|---:|---:|---:|---:|---|"""]
    for label,r in zip(DRAG,rate,strict=True):
        z=entry(r)
        out.append(f"| {label} | {z['speed_mm_s']:.2f} | {100*z['worst_hold']:.1f} | {z['fold_mm']:.2f} | "
                   f"{z['p90_mm']:.2f} | {z['stationary_mm']:.2f} | {first(r)} |")
    out+=["""
## F24e · refinement rejects both candidates

Both reference controls ran on a 10 mm mesh at 48 kHz, with
pressure sampled at 5 mm. The first two rows below change only
time step. Order 4 adds pressure samples at 2.5 mm without
moving material nodes. A 5 mm mesh at order 1 provides the same
nominal pressure pitch as the original at twice the resolution
in each material direction. Order 2 on that mesh again uses a
2.5 mm pressure pitch. Forward and reverse diagonals preserve
the coarser mesh with order 2. All twelve use 96 kHz. Eight
passed the basic gates, three also met the accuracy and speed
limits. Compare each with its own original control. Last column
includes any change over 3 mm in median or far-half drift,
5 mm in p90, 2 percentage points in coverage or 20% in peak
drive effort. Gates include 15/30/15 mm and 40 mm/s.

| Case | Tip | Pitch mm | Order | Diagonal | Fold mm | p90 mm | Drift mm | Peak N | Steps/s | MiB | First flag | Outside tolerance |
|---:|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---|---|"""]
    for i,r in enumerate(steps):
        x=entry(r)
        reasons=changes(ref[i%2],r)
        out.append(f"| {i} | {x['method']} | {x['pitch']:g} | {x['order']} | {x['diagonal']} | "
                   f"{x['fold_mm']:.2f} | {x['p90_mm']:.2f} | {x['stationary_mm']:.2f} | "
                   f"{x['peak_jaw_N']:.2f} | {x['steps_s']:.0f} | {x['peak_process_mib']:.0f} | "
                   f"{first(r)} | {', '.join(reasons) or 'none'} |")
    out+=["""
The 5 mm order 2 R8 result lost both contacts, and the drive
peaked at %.2f mm/s. The matching locked drive exceeded the
12 mm pickup drift gate. Changing only pressure sampling on
the 10 mm mesh also lost R8. Test edge pressure, mesh and
finite shaft dynamics separately before revising the controller.
The wider R8 backing remains important for [wet tools](series.md).

## Three continuous repeat recordings

The original selected simulations had no video. These are fresh,
continuous recorded runs, each 11 s at real-time playback, 20 fps.
All three met repeat tolerances including the failed overspeed.
None matched every metric exactly. The coarse results cannot be
used as evidence of mesh independence.

| Recording | Original | Decision | Median change mm | p90 change mm | Peak speed change mm/s |
|---|---|---|---:|---:|---:|"""%entry(steps[7])["speed_mm_s"]]
    for item in runs:
        out.append(f"| `{item['id']}` | `{item['repeat_of']}` | {item['outcome']} | {item['fold_mm']:.3f} | "
                   f"{item['p90_mm']:.3f} | {item['peak_speed_mm_s']:.3f} |")
    out+=["","[Local media manifest](placefilm.json) · [Methods](../paper/experiments.md).",
          "Regenerate with `python -m scripts.placement_report`.","",*device_report(flat),*sources(g)]
    (E/"placement.md").write_text("\n".join(out)+"\n")


def first(r):
    return r["events"][0] if r["events"] else "tight" if promote(r) else "basic"


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        style()
        results(groups(INPUTS))
