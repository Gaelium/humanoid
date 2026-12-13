"""F35g. Contact work over all samples incident on the fast cloth point."""
import numpy as np

from robot.storage import Budget
from scripts.region_trials import cases
from scripts.cloth_report import E,groups,style,save,plt,COLORS,write_table,perf,device_report,sources

INPUTS="edgework edgeseats"
ENERGY=("contact","history","membrane","bend","kinetic","point")
INTERVALS=(.1,.5,1.,5.,20.)


def results(g):
    controls=g["edgework"]
    assert [r["initial"] for r in g["edgeseats"]]==cases(controls)
    batches,work,hits=[],[],[]
    for before,r in zip(controls,g["edgeseats"],strict=True):
        assert all(r[k]==before[k] for k in ("events","assets_sha256","outcome"))
        m=dict(r["metrics"])
        d=m.pop("edge_region")
        assert m==before["metrics"] and d["samples"]==4 and m["prediction"]["vertex"]==195
        assert d["valid"] and 0.<=d["max_error_N"]<=d["limit_N"]==.001
        assert 0<d["loaded_steps"]<d["observations"]
        assert [a["ms"] for a in d["windows"]]==list(INTERVALS)
        x=np.array(d["lead_us"])
        assert np.all(np.diff(x)<0.) and x[0]==20000. and x[-1]==0.
        header=dict(id=r["id"],parent=before["id"],khz=round(.001/r["initial"]["dt"]))
        item=dict(**header,events=" ".join(r["events"]),**perf(r))
        for key in ("max_stretch","max_shear","max_angle","loaded_steps","observations","max_error_N"):
            item[key]=d[key]
        for k in ENERGY:
            y=np.array(d["series_uJ"][k])
            peak=d["peak_uJ"][k]
            assert len(x)==len(y) and min(y)>=0. and max(y)<=peak and y[-1]==d["terminal_uJ"][k]
            item.update({f"peak_{k}_uJ":peak,f"end_{k}_uJ":y[-1]})
        end=d["terminal_uJ"]
        v=m["prediction"]
        speed_sq=np.dot(v["prior_m_s"],v["prior_m_s"])
        assert np.isclose(.5*speed_sq*v["mass_mg"],end["point"],atol=.0001)
        batches.append(item)
        for w in d["windows"]:
            flat=dict(w)
            begin=flat.pop("start_uJ")
            ds=sum(end[k]-begin[k] for k in ("contact","history"))
            assert abs(ds-w["storage_change_uJ"])<3.e-6
            assert abs(w["sample_uJ"]-w["tip_uJ"]+ds-w["relative_plus_change_uJ"])<4.e-6
            assert w["steps"]==round(header["khz"]*w["ms"])
            work.append(dict(**header,**flat,**{"start_"+k+"_uJ":begin[k] for k in ENERGY}))
        assert [t["metric"] for t in d["maxima"]]==["negative_distance","force_N","stored_uJ"]
        for t in d["maxima"]:
            h=dict(t)
            xyz=h.pop("local_mm")
            assert abs(1000*r["initial"]["radius"]-h["distance_mm"]-h["overlap_mm"])<2.e-6
            hits.append(dict(**header,**h,**{f"local_{k}_mm":v for k,v in zip("xyz",xyz,strict=True)}))
    return batches,work,hits


def plot(g):
    rows=g["edgeseats"]
    fig,ax=plt.subplots(2,2,figsize=(11.8,6.4))
    fig.subplots_adjust(left=.078,right=.98,bottom=.12,top=.805,wspace=.22,hspace=.60)
    fig.text(.035,.945,"The cloth edge accelerates as the grip unloads",weight="bold",fontsize=17)
    fig.text(.035,.885,"GPU simulation    /    4 material samples incident on vertex 195    /    last accepted state at 0 ms",
             color="#455d6b",fontsize=10)
    for j,r in enumerate(rows):
        d=r["metrics"]["edge_region"]
        y={k:np.array(v) for k,v in d["series_uJ"].items()}
        x=-np.array(d["lead_us"])/1000.
        a=ax[0,j]
        for series,label,n in ((y["contact"]+y["history"],"Contact",0),
                               (y["bend"]+y["membrane"],"Cloth elastic",2),
                               (y["kinetic"],"Kinetic",1)):
            a.plot(x,series,label=label,color=COLORS[n],lw=2.)
        a.set(xlim=(-5.,0.),ylim=(-3.,272.),ylabel="Local energy (µJ)",xlabel="Time to stop (ms)")
        a.set_title(("A" if j==0 else "B")+f"    {96*(1+j)} kHz integration",loc="left")
        if not j:
            a.legend(frameon=False,fontsize=8,loc="lower left",ncol=3)
    for j,r in enumerate(rows):
        d=r["metrics"]["edge_region"]
        x=np.arange(len(INTERVALS))+(j-.5)*.35
        for a,kind in zip(ax[1],("sample_uJ","relative_plus_change_uJ"),strict=True):
            a.bar(x,[w[kind] for w in d["windows"]],width=.33,color=COLORS[j],label=str(96*(1+j))+" kHz")
    for j,a in enumerate(ax[1]):
        a.axhline(0.,lw=.7,color="#365164")
        a.set_xticks(range(len(INTERVALS)),["0.1","0.5","1","5","20"])
        a.set(ylabel="Work (µJ)",xlabel="Length of final interval (ms)")
        a.set_title(("C    Work on incident samples","D    Relative work + change in storage")[j],loc="left")
    ax[1,0].legend(loc="upper left",frameon=False,fontsize=8,ncol=2)
    save(fig,"region")

def publish():
    g=groups(INPUTS)
    comparison,work,hits=results(g)
    style()
    plot(g)
    for name,rows in (("region",comparison),("region_work",work),("region_hits",hits)):
        write_table(E/(name+".csv"),rows)
    lines=["# F35g · cloth motion as the finger releases the edge","",
        "![Contact storage, local motion and signed work](figures/region.svg)","",
        "Both GPU runs match their [F35f parents](edge.md) in every earlier",
        "measurement, event and asset. Both stop on the attempted velocity",
        "update at vertex 195. The last accepted states are used below.",
        "We did not advance either run past the guard. No part of this test",
        "establishes a successful spread, physical speed or safe release.","",
        "| kHz | End point energy (µJ) | End local kinetic (µJ) | Peak stretch term | Peak shear term | Peak hinge angle (rad) |",
        "|---:|---:|---:|---:|---:|---:|"]
    for r in comparison:
        lines.append(f'| {r["khz"]} | {r["end_point_uJ"]:.2f} | {r["end_kinetic_uJ"]:.2f} | '
                     f'{r["max_stretch"]:.4f} | {r["max_shear"]:.4f} | {r["max_angle"]:.3f} |')
    lines+=["","[Local energy and GPU timings](region.csv). The plotted kinetic energy",
        "includes neighboring vertices. The elastic trace covers incident triangles",
        "and hinges. The contact trace sums normal potential and a quadratic",
        "estimate of storage in tangential displacement. These overlapping sets",
        "exchange work with the rest of the sheet. Their sum has no conservation",
        "guarantee. Extrema extend beyond the five milliseconds shown.","",
        "## Which contact","",
        "Reconstruct four incident material samples against all four moving tips",
        "from positions, relative velocities and prior shear states. Omit the first",
        "reading without an incoming history. The reconstructed load at the point",
        "agrees to better than the 1 mN criterion. The largest recorded differences",
        "round to zero at six decimal places in newtons. Distances are signed from",
        "sample centers to the rigid geometry. Overlap includes 1.5 mm cloth radius.","",
        "| kHz | Extremum | Tip | Region | Sample | Lead (ms) | Distance (mm) | Overlap (mm) | Sample load (N) |",
        "|---:|---|---:|---|---:|---:|---:|---:|---:|"]
    for v in hits:
        tag={"negative_distance":"Closest","force_N":"Largest force","stored_uJ":"Most stored"}[v["metric"]]
        lines.append(f'| {v["khz"]} | {tag} | {v["tip"]} | {v["region"]} | {v["sample"]} | '
                     f'{v["lead_us"]/1000:.3f} | {v["distance_mm"]:.3f} | '
                     f'{v["overlap_mm"]:.3f} | {v["force_N"]:.3f} |')
    lines+=["","See [all positions and weights](region_hits.csv). The nearest sample",
        "center remains outside the solid in this neighborhood. Overlap is large",
        "relative to the imposed thickness. The interpolation sample with the",
        "highest load differs from the closest vertex. Other regions can still",
        "intersect the solid. Contact samples cannot rule out face intrusion.","",
        "## Work up to the last accepted state","",
        "Values are µJ. Sample work uses the sum of forces dotted with material",
        "displacements. Tip work uses translation of the matching tip. The last",
        "column is sample work minus tip work plus the change in contact storage.",
        "Point work includes the weighted sample forces applied at vertex 195 only.",
        "Use [the table](region_work.csv) for step counts and all starting energies.","",
        "| kHz | Last ms | Point | Samples | Tip | Storage change | Relative + change |",
        "|---:|---:|---:|---:|---:|---:|---:|"]
    for w in work:
        lines.append(f'| {w["khz"]} | {w["ms"]:g} | '+ " | ".join(f"{w[k]:.2f}" for k in (
            "vertex_uJ","sample_uJ","tip_uJ","storage_change_uJ","relative_plus_change_uJ"))+" |")
    assert all(w["relative_plus_change_uJ"]<0. for w in work)
    lines+=["","During the last 5 ms contact storage falls by 216–231 µJ. Sample work",
        "is positive and tip motion supplies only about 14 µJ. The relative",
        "balance is negative for every interval on both grids. These observations",
        "are consistent with release of stored energy. They do not show an",
        "unexplained energy source in the observed neighborhood. Over 20 ms",
        "the sign of sample work itself changes with timestep. Peak point",
        "speed at a guard threshold cannot serve as a convergence test.","",
        "Next separate hand withdrawal from local unloading. Reproduce the",
        "pre-release state, shorten the interval of assumed elastic friction or",
        "change its stiffness while checking steady drag, and test an independent",
        "tip indentation curve. Record edge velocity and deformation below the",
        "guard on more than one spatial mesh. Keep all stopped attempts.",
        "The physical test needs a measured normal and shear loading and unloading",
        "loop on the actual fabric and a view of the free edge.","",
        *device_report(g["edgeseats"]),"",*sources(g),"",
        "Regenerate with `python -m scripts.region_report`.",""]
    (E/"region.md").write_text("\n".join(lines))


if __name__=="__main__":
    with Budget().reserve(8_000_000):
        publish()
