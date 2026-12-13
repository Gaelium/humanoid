"""F43a–c. Check both cut boundaries, load responses and rejected command timing."""
from functools import lru_cache
from itertools import product
import numpy as np
from robot import garment,garment_pattern,garment_path,fold_path
from robot.ledger import digest,canonical
from robot.run import clean
from robot.storage import Budget
from scripts import garment_trials,stitch_trials
from scripts.cloth_report import E,groups,write_table,sources,save,style,plt,COLORS

INPUTS="stitchcpu garmentlift"
TABLES=("threadloads","openings","hemlift")
NAMES={"tee":"T-shirt","pants":"Pants"}


def probes():
    for k,d,u,a in product((40000.,80000.,160000.),(-.25,0.,.25,.5,1.,2.),(-.4,0.,.4),
                           ((0.,0.,1.),(.36,.48,.8))):
        if d or u==0.:
            yield k,d,u,a


def forces(rows):
    cases=list(stitch_trials.cases(rows[0]["initial"]["device"]))
    assert [r["initial"] for r in rows]==cases
    data=[]
    sizes=[]
    tests=list(probes())
    assert len(tests)==96
    for c,r in zip(cases,rows,strict=True):
        p=garment_pattern.cut(c["item"],c["pitch"],c["diagonal"])
        m=r["metrics"]
        assert not r["events"] and r["assets_sha256"]==digest(canonical([p.identity(),tests]).encode())
        faces=4 if c["item"]=="tee" else 3
        assert list(p.assembly(True))==m["joins"]==[1,faces]
        assert list(p.assembly(False))==m["apart"]==[2,2]
        assert m["features"]==clean(p.lengths()) and m["panel_nodes"]==p.n
        assert m["seam_m"]==(.90 if faces==4 else 1.36)
        assert m["panel_m2"]==(.0898 if faces==4 else .1016)
        assert len(p.seam[0])==m["ties"]
        a=dict(id=r["id"],item=c["item"],mm=c["pitch"],phase=c["diagonal"])
        for group,length in p.lengths().items():
            sizes.append(dict(**a,region=group,edges=len(p.edges[group]),
                    length_mm=round(1000*length,4),linked=group.startswith("join_"),
                    nodes=p.n,area_mm2=round(p.panel.area*1.e6),ports=faces,ties=m["ties"]))
        for i,(case,o) in enumerate(zip(tests,m["loads"],strict=True)):
            k,d,u,axis=case
            j,nominal,measured,ppm,residual,moment,travel,force=o
            expected=k*max(0.,.001*d+c["seam_tau"]*u) if d>0. else 0.
            assert i==j and abs(expected-nominal)<1.e-6 and abs(expected-measured)<max(.00001,expected*.0001)
            assert ppm<100. and residual<10. and moment<1. and (travel>1.5)==(d>1.5)
            assert abs(travel-max(0.,d))<=.000002
            data.append(dict(**a,probe=i,k_kN_m2=k/1000,extension_mm=d,velocity_m_s=u,
                         oblique=axis[0]!=0.,target_N_m=nominal,computed_N_m=measured,relative_ppm=ppm,
                         residual_uN=residual,residual_uNm=moment,positive_mm=travel,peak_N=force,
                         beyond=travel>1.5))
    return data,sizes


@lru_cache(maxsize=32)
def motion(raw):
    import json
    c=json.loads(raw)
    return clean(garment_path.check(c))


def results(g):
    data,sizes=forces(g["stitchcpu"])
    rows=g["garmentlift"]
    assert [r["initial"] for r in rows]==list(garment_trials.cases())
    plans=[]
    for r in rows:
        c=r["initial"]
        assert r["cause"]=="planning" and r["events"]==["reference"] and "performance" not in r
        assert r["assets_sha256"]==digest(canonical(garment.build(c).geometry()).encode())
        # Identical commands for both topology controls.
        a=motion(canonical(dict(c,sewn=True)))
        b=motion(canonical(dict(c,sewn=True,travel=2.)))
        assert r["metrics"]["reference"]==a and not a["feasible"] and b["feasible"]
        assert a["down_m_s"]>.12>b["down_m_s"] and min(a["joint_margin"])>0
        plans.append(dict(id=r["id"],item=c["item"],sewn=c["sewn"],press_mm=c["press_mm"],
                         inset_mm=round(1000*c["inset"]),rejected_mm_s=round(a["down_m_s"]*1000,3),
                         revised_mm_s=round(b["down_m_s"]*1000,3),reach_mm=b["reach_mm"],
                         gap_mm=b["housing_gap_mm"],speed_ratio=max(b["speed_ratios"]),
                         jaw_mm_s=round(b["closure_m_s"]*1000,3),lowest_mm=b["low_command_mm"],
                         original=a["feasible"],revised=b["feasible"]))
    return data,sizes,plans


def plot():
    fig,axes=plt.subplots(1,3,figsize=(12.55,5.6),gridspec_kw={"width_ratios":(1.1,.85,1.4)})
    fig.subplots_adjust(left=.06,right=.974,top=.758,bottom=.236,wspace=.28)
    fig.text(.022,.923,"Separate the seams from the grasp",size=16,weight="bold")
    fig.text(.022,.858,"Two free panels per item    /    tension only along green lines    /    3 mm effective layer spacing    /    nominal 10 mm pitch",size=9.7,color="#405866")
    for item,a in zip(NAMES,axes):
        p=garment_pattern.cut(item,10)
        xy=1000*p.panel.vertices
        a.set_aspect("equal")
        a.grid(False)
        a.triplot(xy[:,1],xy[:,0],p.panel.triangles,color="#d8e2e1",lw=.33)
        for key,e in p.edges.items():
            closed=key.startswith("join_")
            a.plot(xy[e,1].T,xy[e,0].T,c=COLORS[0] if closed else COLORS[1],lw=2.)
        for dy in (88.,-88.) if item=="tee" else (90.,-90.):
            x0=xy[:,0].min()
            for dx in (1.,48.):
                a.plot([dy-32,dy+32],[x0+dx,x0+dx],color=COLORS[2],lw=1.7,marker="|",ms=5.)
        a.set_title(NAMES[item],size=10.5,loc="left")
        a.set(xlim=(-220,220) if item=="tee" else (-155,155),
              ylim=(-222,222),xlabel="Across (mm)")
        if item=="tee":
            a.set_ylabel("Along the body (mm)")
    a=axes[2]
    c=next(garment_trials.cases())
    for i,period in enumerate((1.4,2.)):
        b=dict(c,travel=period)
        t=np.arange(3.72,6.26,.005)
        request=garment_path.request(b,t)
        speed=-1000*fold_path.velocity(request,.005)[:,0,2]
        a.plot(t[:-1],speed,color=COLORS[1-i],lw=2.,label=f"{period:.1f} s")
    a.axhline(120.,color="#7b5c4c",lw=1.,ls="--")
    a.text(6.18,124.,"120 mm/s limit",size=8.7,ha="right",color="#7b5c4c")
    a.set(xlabel="Time from motion start (s)",ylabel="Commanded descent (mm/s)",
          xlim=(3.75,6.22),ylim=(-4,178))
    a.legend(loc="upper left",frameon=False,ncol=2,fontsize=8.7)
    a.set_title("Return to the table",size=10.5,loc="left")
    fig.text(.025,.075,"Orange marks open boundaries. Violet bars show the two proposed centers and the 64 mm gripping span. No material point is attached to a hand.",size=8.9,color="#405666")
    fig.text(.025,.031,"The first return is rejected before simulation. Only the duration changes in the second command. Patterns and material response remain uncalibrated.",size=8.9,color="#405666")
    save(fig,"stitch")


def report(g,values):
    loads,sizes,plans=values
    ppm=max(r["relative_ppm"] for r in loads)
    control=sum(r["beyond"] for r in loads)
    return f"""# F43a–c · cut patterns and the first timing rejection

![Panel boundaries and commanded descent](figures/stitch.svg)

**Both two-panel patterns have the intended open boundaries
at both pitches.** A mechanical unit test of the link forces
passes on Warp CPU. The first 16 return plans all exceed
the descent limit. Keep the rejected references separate
from dynamic cloth trials.

## Where the panels connect

| Pattern | Envelope (mm) | Area per side (m²) | Joined (mm) | Openings | Links at 10 / 5 mm |
|---|---:|---:|---:|---:|---:|
| Tee | 320 × 400 | 0.0898 | 900 | 4 | 94 / 184 |
| Pants | 400 × 280 | 0.1016 | 1,360 | 3 | 139 / 275 |

The tee retains an open neck, two sleeves and the lower hem.
The trouser cut retains two ankles and the waist. Each trial
uses two independent membrane charts with self collision.
Massless tensile links along selected edges represent a
distributed seam. Each vertex receives half the length of
each adjacent joined edge. The free link length is the 3 mm
effective spacing. At positive extension the force is the
tributary length times stiffness times the nonnegative part
of extension plus 40 µs times separation velocity. Slack
links carry zero load. No table or hand connection exists.

## Verify implementation, leave calibration open

Eight CPU trials exercise two shapes, pitches and diagonal
phases. Each applies 96 prescribed probes with two directions,
three line stiffnesses, relative speeds up to 0.4 m/s and
extensions between −0.25 and 2 mm. The test compares forces
on the actual seam nodes with a closed-form reference.
Worst normalized error is {ppm:.4f} parts per million, with
a 1 mN denominator floor. All {control} deliberately overextended
probes cross the 1.5 mm diagnostic limit. Each 0.25 mm
static probe at 80 kN/m² returns 20 N/m of sewn line.
The solver also passed an independent energy gradient
and damping sign check. A live 60-step CPU contact test
under gravity starts with a uniform 0.25 mm extension.
It recovers the 0.20 N peak on a 10 mm tributary and
the center of mass follows the discrete gravity update.

These loads verify an implementation. Local stiffness and
thickness are assumptions. Neither adult garment sizes nor
thread failure nor bending of a real seam are established.
See [the design and sources](../design/garments.md).

## Reject the first request before scoring a grasp

The same 36 mm opening and two locations per cut place
the jaws 1 or 48 mm in from the open edge. The revised
return takes 2.0 s, lowering the peak request from
155.34 to 108.74 mm/s under a 120 mm/s limit. At 200 Hz
all corrected commands meet the kinematic screen. The
minimum calculated shoulder reach surplus is
{min(r["reach_mm"] for r in plans):.1f} mm, and the two
rectangular housing envelopes leave 12 or 16 mm between
them. A trajectory check cannot certify arm forces or
contact acquisition. The dynamics comparison is a
separate batch.

## Reproduction

Inspect [the edges](openings.csv), [768 force probes](threadloads.csv)
and [16 motion pairs](hemlift.csv). Run `python -m scripts.stitch_report`
in the native project environment. For CPU link tests use
`source scripts/gpu-env.sh` then
`"$GPU_PYTHON" -m robot.run batch stitchcpu --workers 1`.
The [integrator check](../accelerated/garment_checks.py) uses
the same accelerated lock on CPU.

"""+"\n".join(sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(30_000_000):
        g=groups(INPUTS)
        tables=results(g)
        for key,table in zip(TABLES,tables,strict=True):
            write_table(E/(key+".csv"),table)
        (E/"stitch.md").write_text(report(g,tables))
        style()
        plot()
