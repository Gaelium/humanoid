"""F40l and F40m. Couple static displacement, rigid shoe inertia and clock error."""
from functools import lru_cache
from itertools import product

import numpy as np

from hardware.fea import seat_source
from robot import seat_data,seat_flex as s
from robot.ledger import ROOT
from robot.storage import Budget
from scripts.cloth_report import groups,sources,E,style,plt,COLORS,write_table,save
from scripts.shoe_response import motion

INPUTS="seatload seatdecay"
TABLES=("seat_static","seat_release","seat_rate")
MODULUS=(2000.,2116.8,1898.7)


def static(local=False):
    a,b=seat_source.inspect(local=local)
    assert (ROOT/"robot/seat_data.py").read_text()==seat_source.source()
    for key in seat_source.SUPPORT:
        x,y=[np.asarray(m["solver"][key]["C_mm_N"]) for m in (a,b)]
        change=np.linalg.norm(x-y)/np.linalg.norm(y)
        worst=np.max(abs((x-y)/y))
        for X,Z,F,M in product((130,155,169,176),(-52,-25,0,25,52),(10.,36.),MODULUS):
            v=s.point(X,Z)
            first,last=[v@C@v*F*2000./M for C in (x,y)]
            delta=abs(first-last)
            yield dict(support=key,x_mm=X,z_mm=Z,N=F,modulus_MPa=M,virtual=X==176 and abs(Z)>32,
                       coarse_mm=first,final_mm=last,warning=last>1.,change_mm=delta,
                       relative=delta/last,matrix_change=change,entry_change=worst,
                       passes=max(change,worst,delta/last)<=.10 and delta<=.025)


@lru_cache(maxsize=32)
def analytic(key,side,zeta,x,z,load):
    c=dict(support=key,side=side,zeta=zeta,N=load,x_mm=x,z_mm=z)
    t=np.arange(1,round(s.EXTENDED*128000)+1)/128000.
    u=motion(c,seat_data.FLEX[key],t)
    released=t>s.RELEASE
    d=s.settle(t[released],u[released],s.point(x,z))
    return d["shoe"]["settled_ms"],u[31::32]


def releases(g):
    a,b=g["seatload"],g["seatdecay"]
    assert len(a)==len(b)==96
    for r,t in zip(a,b,strict=True):
        c=r["initial"]
        old,new=r["metrics"],t["metrics"]
        assert t["initial"]==dict(c,decay=True) and t["assets_sha256"]==r["assets_sha256"]
        assert old["trace"]==new["trace"][:len(old["trace"])]
        assert all(v==new[k] for k,v in old.items() if k not in ("trace","time_s"))
        assert new["short_ring"]==("seat_ring" in r["events"])
        assert not t["events"] and set(r["events"])<={"seat_ring"}
        assert old["residual_mm"]==new["decay"]["general"]["short_mm"]
        x,z,f=c["x_mm"],c["z_mm"],c["N"]
        ref,v=analytic(c["support"],c["side"],c["zeta"],x,z,f)
        measured=np.asarray(old["trace"])
        interval=(measured[:,0]>=.039)&(measured[:,0]<=.046)
        data=measured[interval]
        assert len(data)==29
        exact=v[np.rint(data[:,0]*4000).astype(int)-1]
        diff=abs(exact-data[:,1:4])
        error=abs(exact@s.point(x,z)-data[:,4])
        r0=new["decay"]["shoe"]
        dt=abs(r0["settled_ms"]-ref)
        tol=1000./min(old["mode_hz"])
        yield dict(id=r["id"],extended=t["id"],support=c["support"],side=c["side"],zeta=c["zeta"],
                   x_mm=x,z_mm=z,N=f,hz=c["hz"],mode1=min(old["mode_hz"]),mode3=max(old["mode_hz"]),
                   matrix_ppm=max(old["matrix_ppm"]),target_mm=old["target_mm"],
                   peak_mm=old["peak_point_mm"],general_mm=old["peak_general_mm"],
                   angle_deg=old["peak_angle_deg"],hold_mm=old["hold_error_mm"],
                   short_general_mm=old["residual_mm"],short_point_mm=new["decay"]["point"]["short_mm"],
                   short_shoe_mm=r0["short_mm"],short_pass=r["outcome"]=="pass",end_mm=r0["residual_mm"],
                   general_ms=new["decay"]["general"]["settled_ms"],point_ms=new["decay"]["point"]["settled_ms"],
                   shoe_ms=r0["settled_ms"],predicted_ms=ref,delta_ms=dt,tolerance_ms=tol,
                   dwell_agree=dt<=tol,transient_mm=error.max(),coordinate_error_mm=diff.max())


def rates(rows):
    for i,(a,b) in enumerate(zip(rows,rows[1:])):
        if b["hz"]==4000:
            continue
        assert a["hz"]*2==b["hz"]
        assert all(a[k]==b[k] for k in ("support","side","zeta","x_mm","z_mm","N"))
        keys=("peak_mm","general_mm")
        delta=max(abs(a[k]-b[k]) for k in keys)
        change=max(abs(a[k]-b[k])/b[k] for k in keys)
        dt=abs(a["shoe_ms"]-b["shoe_ms"])
        yield dict(coarse=a["id"],fine=b["id"],hz=b["hz"],change=change,error_mm=delta,
                   dwell_ms=dt,agree=dt<=b["tolerance_ms"],peak=delta<=.025 and change<=.05)


def results(g,local=False):
    rows=list(releases(g))
    return list(static(local)),rows,list(rates(rows))


def plot(g,tables):
    static,rows,_=tables
    style()
    fig,ax=plt.subplots(2,2,figsize=(11.8,7.4))
    fig.subplots_adjust(left=.08,right=.973,top=.83,bottom=.09,wspace=.24,hspace=.53)
    fig.suptitle("Motion after the load comes off",x=.045,y=.983,ha="left",weight="bold",fontsize=18)
    fig.text(.045,.913,"Rigid 65 g end on an elastic support  /  simulated release  /  provisional modulus 2 GPa",fontsize=11)
    a,b,c,d=ax.ravel()
    a.set_title("A   Response to 36 N across the heel",loc="left")
    b.set_title("B   First 6 ms after release",loc="left")
    c.set_title("C   The last corner to settle",loc="left")
    d.set_title("D   Longest settling time by support",loc="left")
    for m in ax.ravel():
        m.grid(axis="y",alpha=.18)
    for key,color,name in zip(("land","holes"),COLORS,("Land","Screws")):
        for x,ls in ((155,"-"),(169,"--")):
            p=[r for r in static if r["x_mm"]==x and r["N"]==36. and r["modulus_MPa"]==2000.
               and r["support"]==key]
            a.plot([r["z_mm"] for r in p],[r["final_mm"] for r in p],color=color,
                   marker="o",ls=ls,markersize=4,label=f"{name}, X {x}")
    a.set(xlabel="Offset across the face (mm)",ylabel="Relative travel (mm)")
    a.legend(fontsize=8.5,frameon=False,loc="upper left",ncol=2)
    test=g["seatdecay"][31]["initial"]
    assert test["N"]==36 and test["support"]=="holes" and test["zeta"]==.05
    tx=np.arange(0,200.001,.03125)
    ref=motion(test,seat_data.FLEX["holes"],.040+tx*.001)
    b.plot(tx[:193],ref[:193]@s.point(155.,0.),color="#273c49",lw=1.5,label="Exact modes")
    for j,n in enumerate((28,31)):
        r=g["seatdecay"][n]
        x=np.asarray(r["metrics"]["trace"])
        u=x[(x[:,0]>=.040)&(x[:,0]<=.046)]
        b.plot(1000.*u[:,0]-40.,u[:,4],color=COLORS[j+1],ls="--",label=f"{r['initial']['hz']//1000} kHz")
    b.legend(fontsize=9,frameon=False,loc="lower left")
    b.set(xlabel="Time since 36 N removal (ms)",ylabel="Load point (mm)")
    c.axhline(.01,ls="--",color="#657580",lw=.9)
    c.axvline(50.,ls=":",c="#657580",lw=.9)
    c.text(53.,.0005,"50 ms",fontsize=9)
    c.text(153.,.014,"10 µm",fontsize=9)
    x=np.asarray(g["seatdecay"][31]["metrics"]["trace"])
    f=x[x[:,0]>=.040]
    for k,(basis,name) in enumerate(((np.eye(3),"Coordinates"),(s.envelope(),"Whole shoe"))):
        y=np.max(abs(f[:,1:4]@basis.T),axis=1)
        c.semilogy(1000.*f[:,0]-40.,np.maximum(y,.00001),label=name,color=COLORS[k],lw=1.2)
    c.set(xlabel="Time since 36 N removal (ms)",ylabel="Sampled magnitude (mm)",ylim=(.0002,3.),xlim=(0.,200.))
    c.legend(fontsize=9,frameon=False,loc="upper right")
    d.axvline(50.,ls="--",c="#657580",lw=.9)
    for j,k in enumerate(("general_ms","point_ms","shoe_ms")):
        values=[]
        for key,z in product(("land","holes"),(.20,.05)):
            values.append(max(r[k] for r in rows if r["support"]==key and r["zeta"]==z))
        d.barh(np.arange(4)+.22*(j-1),values,height=.2,color=COLORS[j],
               label=("Coordinates","Force point","Whole shoe")[j])
    d.set(xlabel="Time to remain within 0.01 mm (ms)",yticks=range(4),
          yticklabels=["Land 20%","Land 5%","Screws 20%","Screws 5%"],ylim=(3.5,-.5),xlim=(0,132))
    d.legend(fontsize=8,frameon=False,loc="upper right")
    save(fig,"decay")

def report(g,tables):
    stat,rows,rates=tables
    base=[t for t in stat if t["N"]==36. and t["modulus_MPa"]==2000.]
    actual=[r for r in base if not r["virtual"]]
    virtual=[r for r in base if r["virtual"]]
    assert len(base)==40 and len(rates)==72
    mirror=sum(a["metrics"]["trace"]==b["metrics"]["trace"] for a,b in
               zip(g["seatload"][:48],g["seatload"][48:],strict=True))
    a=next(t for t in actual if t["x_mm"]==155 and t["z_mm"]==0 and t["support"]=="holes")
    b=next(t for t in actual if t["x_mm"]==155 and t["z_mm"]==0 and t["support"]=="land")
    last=[r for r in rates if r["hz"]==32000]
    fields=("transient_mm","coordinate_error_mm")
    output=["# How much can the end move after the rack stops?","",
            "F40l–m · No fabric, plate, arm, motor or gravity in this isolated test.",
            "Lengths use the linear projection of the rigid shoe. Free motion uses",
            "MuJoCo with the full shoe mass and inertia, two hinges and a slide.","",
            f"The central 36 N load predicts {b['final_mm']:.3f} mm with a fixed land and",
            f"{a['final_mm']:.3f} mm with the screw masks. Each number applies to one jaw.",
            "A drive-only measurement can miss a larger, offset-dependent change",
            "at the contact. Include this in an arm comparison before freezing",
            "the design. Do not count the simulated decay as measured damping.","",
            "![Compliance, transient and decay](figures/decay.svg)","",
            "## Directional compliance","",
            "A positive Y force on one face gives the conjugate load vector",
            "`[1, (X−130)/25, Z/25]` times force, in local millimeter coordinates.",
            "The directional projection is the quadratic form on the symmetric",
            "3 × 3 matrix. Opposed shoes rotate 180° about their X axis. Both",
            "matrices are positive definite. The largest entry change is",
            f"{max(t['entry_change'] for t in base):.2%} and the largest relative Frobenius change",
            f"is {max(t['matrix_change'] for t in base):.2%}. All three independent fields reproduce the",
            "specified resultants. The reconstructed original fields agree",
            "within 0.000001 mm. The nominal screening cases follow.","",
            "| Support | Location | 36 N directions | Above 1 mm | Max travel mm | Max Δ mm | Max Δ relative |",
            "|---|---|---:|---:|---:|---:|---:|"]
    for support in ("land","holes"):
        for name,region in (("On span",actual),("Beyond nose",virtual)):
            q=[p for p in region if p["support"]==support]
            output.append(f"| {support} | {name} | {len(q)} | {sum(r['warning'] for r in q)} | "
                          f"{max(r['final_mm'] for r in q):.4f} | {max(r['change_mm'] for r in q):.5f} | "
                          f"{max(r['relative'] for r in q):.2%} |")
    output+=["","Only X = 176 mm and |Z| = 52 mm lie beyond the projecting nose.",
             "The heel check uses X = 169 mm. The 1 mm flag is a sensitivity",
             "warning. None of these measurements is a plate clearance.","",
             "Scale the fitted 2 GPa matrix uniformly using two [printed PETG coupon",
             "means](https://wiki.polymaker.com/polymaker-products/more-about-our-products/documents/technical-data-sheets/petg-pet/polylite-tm-petg).",
             "This ignores anisotropy. The printed bracket has no calibrated properties.","",
             "| Assumed MPa | Peak over on-span 36 N checks, mm | Both mesh gates at 10 and 36 N |",
             "|---:|---:|---:|"]
    for m in MODULUS:
        q=[t for t in stat if t["modulus_MPa"]==m]
        peak=max(t["final_mm"] for t in q if not t["virtual"])
        output.append(f"| {m:.1f} | {peak:.4f} | {sum(t['passes'] for t in q)} / {len(q)} |")
    output+=["","## Release after a 20 ms rise and a 20 ms hold","",
             "Fixed tendons implement independent modes using a work-preserving",
             "coordinate transform. Damping is an assumed fraction of critical.",
             f"Worst compiled mass, stiffness or damping error {max(t['matrix_ppm'] for t in rows):.6f} ppm",
             f"at log precision. {mirror}/48 mirrored traces match at recorded precision.",
             f"Worst final hold error {max(t['hold_mm'] for t in rows):.6f} mm. Largest angular excursion",
             f"{max(t['angle_deg'] for t in rows):.3f}°. All 96 longer runs reproduce their complete short",
             "sampled histories, peaks, matrix checks and original short decisions.","",
             "Count a short miss if any sample in the last 5 ms exceeds 0.01 mm.",
             "Only the generalized length test was scored in the original runs.",
             "The shoe includes eight corners of the projected support. Settling",
             "is the first tick after the last violation with at least 5 ms to",
             "observe. These times exclude that observation delay.","",
             "| Support | Damping | Slow Hz | Short misses, lengths / point / shoe per 24 | Last settling ms, same order |",
             "|---|---:|---:|---|---|"]
    for support,z in product(("land","holes"),(.05,.20)):
        q=[t for t in rows if t["support"]==support and t["zeta"]==z]
        counts=" / ".join(str(sum(t[f"short_{k}_mm"]>.01 for t in q)) for k in ("general","point","shoe"))
        times=" / ".join(f"{max(t[k+'_ms'] for t in q):.2f}" for k in ("general","point","shoe"))
        output.append(f"| {support} | {z:.0%} | {q[0]['mode1']:.2f} | {counts} | {times} |")
    output+=["",f"At 200 ms the largest residual over any shoe is {max(t['end_mm'] for t in rows):.6f} mm.",
             "No extra dwell was added to any task controller. Check the difference",
             "between exact linear motion at 128 kHz and the recorded motion",
             "at 4 kHz across the 39–46 ms interval. Panels B and C show one",
             "36 N local-restraint release with 5% damping. Timing scores use",
             "every integration tick. Panel C is sampled and can omit peaks.","",
             "| Integrator kHz | Worst point error mm | Worst component mm | Worst shoe time error ms | Within a slow period |",
             "|---:|---:|---:|---:|---:|"]
    for hz in s.CLOCKS:
        q=[t for t in rows if t["hz"]==hz]
        u,v=[max(t[k] for t in q) for k in fields]
        output.append(f"| {hz//1000} | {u:.6f} | {v:.6f} | {max(t['delta_ms'] for t in q):.4f} | "
                      f"{sum(t['dwell_agree'] for t in q)} / {len(q)} |")
    output+=["",f"{sum(t['peak'] for t in rates)}/72 adjacent clock pairs meet 5% and 0.025 mm for peak",
             f"point and generalized motion. {sum(t['agree'] for t in last)}/24 final pairs meet the slow-period",
             f"settling comparison. The largest difference is {max(t['dwell_ms'] for t in last):.4f} ms.",
             "The result does not establish a suitable contact integration step.",
             "The patch assumes tension transfer. Backlash and flex of the skin,",
             "rail, bearing or mount are outside this isolated test.","",
             "[Static grid](seat_static.csv) · [Release histories and errors](seat_release.csv) ·",
             "[Clock comparison](seat_rate.csv) · [Bracket](elastic.md) · [Methods](../hardware/fea/README.md)","",
             "```bash",g["seatload"][31]["replay"],g["seatdecay"][31]["replay"],
             "python -m scripts.decay_report","```","",*sources(g),""]
    return "\n".join(output)


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        g=groups(INPUTS)
        tables=results(g)
        for name,rows in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),rows)
        (E/"decay.md").write_text(report(g,tables))
        plot(g,tables)
