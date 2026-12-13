"""F39o. Realized pin effort at the stop, with no feedback from the stop."""
import numpy as np

from robot.storage import Budget
from robot.pin_law import FITS,geometry,configuration
from scripts import pin_trials,pin_bins
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import low,high

INPUTS="pinbench earlystop"
PULSES=(1.07,2.3,20.,31.5)
NAMES=("Ideal","Zero","Center","Clear","Drag","Soft","Hard")


def observe(r):
    c,m=r["initial"],r["metrics"]
    a,b=m["native"],m["native_drive"]
    t=c["pulse"]
    s=c["series"]
    key=s.get("cartridge")
    if key and key.startswith(("w_","t_","u_")):
        gap,rate,mu,radii,touch=configuration(key)
    else:
        gap,rate,mu,radii,touch=geometry(key) if key else (None,None,None,None,None)
    load_err=a["seat_N"]/t-1.
    tol=.20 if t<10. else .10
    release=2.85 if t==1.07 else 1.30
    assert m["release_s"]==release and m["observations"]==round((release+.7)/c["dt"])
    assert abs(load_err-m["error"])<1.1e-6
    assert m["peak_error_nN"]<=1.e4 and 0<=m["error_step"]<m["observations"]
    assert (abs(load_err)>tol)==("regulation" in r["events"])
    assert (a["max_N"]>36.)==("stop_load" in r["events"])
    assert (b["deflection_mm"]>2.65)==("hard_stop" in r["events"])
    assert (b["peak_N"]>36.)==("spring_force" in r["events"])
    assert (r["outcome"]=="pass")==bool(not r["events"])
    assert b["bus"]["read_us"]==(0 if c["jaw_tags"]=="a" else 250)
    assert a["touch_ms"] is not None and a["touch_ms"]<1000*(release-.2)
    assert a["last_ms"]>=release*1000 and a["last_ms"]<1000*(release+.7)
    assert a["final_mm"]>3.+.001*c["shift_um"]
    return dict(id=r["id"],case=r["case"],fit=key or "ideal",inverse="Center" if s.get("pin_inverse") else "Early",
        gap_um=gap,scale=rate,friction=mu,slide_um=s["scale_um"],shift_um=c["shift_um"],
        motor=s["plant"].upper(),slot=c["jaw_tags"],khz=round(.001/c["dt"]),N=t,
        passed=r["outcome"]=="pass",events=" ".join(r["events"]),prior_checks=" ".join(m["original"]),
        target_room_N=t*tol-abs(a["seat_N"]-t),pct=load_err*100.,limit_pct=tol*100.,
        seat_N=a["seat_N"],seat_min_N=m["seat_min_N"],seat_max_N=m["seat_max_N"],
        seat_sd_N=m["seat_sd_N"],mean_spring_N=m["series_N"],extension_mm=m["extension_mm"],
        peak_N=a["max_N"],peak_spring_N=b["peak_N"],travel_mm=b["deflection_mm"],
        first_ms=a["touch_ms"],reverse_s=release,last_ms=a["last_ms"],open_mm=a["final_mm"],
        shaft_mm_s=b["speed_mm_s"],slide_mm_s=b["slider_mm_s"],shaft_Nm=b["peak_Nm"],
        rms_Nm=b["rms_Nm"],observations=m["observations"],passive_error_nN=m["peak_error_nN"],
        codes_100um=" ".join(map(str,m["codes"])),changes_100um=m["changes"],wall_s=r["wall_s"])


def results(g):
    rows=[]
    expected=list(pin_trials.cases())
    for i,(r,c) in enumerate(zip(g["pinbench"],expected,strict=True)):
        assert r["initial"]==dict(pin_bins.COMMON,seed=0,mode="M",**c)
        ref=None
        if i<32 and not i%2:
            ref=g["earlystop"][i//2]
            assert ref["initial"]==dict({k:v for k,v in r["initial"].items() if k!="reference"},
                model="axis_check",backend="Warp and native MuJoCo")
            assert r["assets_sha256"]==ref["assets_sha256"]
            for k in ("native","native_drive"):
                assert r["metrics"][k]==ref["metrics"][k]
            assert r["metrics"]["original"]==ref["metrics"]["native_flags"]
        row=observe(r)
        row.update(original=ref and ref["id"],control=g["pinbench"][i%32]["id"])
        rows.append(row)
    assert sum(bool(r["original"]) for r in rows)==16
    for i,r in enumerate(rows):
        other=rows[i^16]
        assert r["khz"]!=other["khz"] and all(r[k]==other[k] for k in ("N","fit","inverse","slot","motor"))
        second=rows[i+192 if i<224 else i-192] if i>=32 else None
        if second:
            assert second["inverse"]!=r["inverse"] and all(r[k]==second[k] for k in ("N","fit","khz","slot","motor"))
            assert g["pinbench"][i]["assets_sha256"]==g["pinbench"][second["case"]]["assets_sha256"]
        r.update(clock_pair=other["id"],clock_delta_N=abs(r["seat_N"]-other["seat_N"]),
                 same_outcome=r["passed"]==other["passed"],inverse_pair=second and second["id"])
    return rows


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.45,8.15))
    fig.subplots_adjust(left=.074,bottom=.12,right=.976,top=.819,wspace=.17,hspace=.4)
    fig.text(.035,.932,"A nominal force curve trades high readings for low ones",fontsize=16.5,weight="bold")
    fig.text(.035,.876,"Simulated moving stop    /    200 ms mean reaction per jaw    /    both motors, serial slots and time steps    /    one point per run",fontsize=10.,color="#455d6b")
    for j,(ax,t) in enumerate(zip(axes.flat,PULSES,strict=True)):
        bound=20. if t<10. else 10.
        ax.axhspan(-bound,bound,color="#e7f2ef",alpha=.85)
        ax.axhline(0.,lw=.8,color="#7f919a")
        for y in (-bound,bound):
            ax.axhline(y,lw=.8,ls="--",color="#9a5c47")
        for h,inv in enumerate(("Early","Center")):
            for i,name in enumerate(NAMES):
                z=[r for r in rows if r["fit"].title()==name and r["N"]==t and r["inverse"]==inv]
                if not z:
                    assert h and not i
                    continue
                offsets=np.arange(len(z))*.032-.112
                x=i+((h-.5)*.31 if i else 0.)+offsets
                ax.scatter(x,[r["pct"] for r in z],color=COLORS[h],s=16,marker="oD"[h],
                    label=inv+" inverse" if i==1 else None,zorder=3)
        ax.set(xticks=range(7),xticklabels=NAMES,xlim=(-.5,6.5),ylim=(-bound*1.43,bound*1.43))
        if j in (0,2):
            ax.set_ylabel("Mean error (%)")
        ax.set_title(f"{chr(65+j)}    {t:g} N",loc="left",fontsize=11.)
        if not j:
            ax.legend(frameon=False,ncol=2,loc="upper left",fontsize=8.8)
    fig.text(.074,.035,"Shaded bands are the force tolerances. The ideal spring is the original control. Soft and hard vary both rate and gap at a sliding coefficient of 0.10.",fontsize=9.,color="#455d6b")
    save(fig,"pinbench")


def report(g):
    rows=results(g)
    violations=[r for r in rows if not r["passed"]]
    assert len(violations)==15 and all(r["events"]==r["prior_checks"]=="regulation" for r in violations)
    assert sum(r["passed"] for r in rows[:32])==32
    changes=[r for r in rows if not r["same_outcome"]]
    assert [r["case"] for r in changes]==[397,413]
    assert [r["codes_100um"] for r in changes]==["19","18"] and not any(r["changes_100um"] for r in changes)
    both=[r for r in rows[32:224] if r["passed"] and rows[r["case"]+192]["passed"]]
    assert len(both)==180
    lines=["# F39o · moving a loaded pin coupling","",
        "![Force errors](figures/pinbench.svg)","",
        "Neither command law transfers across all six simulated assemblies.",
        "The original inverse passes 184/192. A nominal circular inverse",
        "passes 185/192. It fixes five high readings on the hard assembly",
        "and adds four low readings on the soft one. Both pass the same",
        "180 conditions. The ideal Early control passes 32/32.","",
        "## Measured in simulation","",
        "Each jaw travels from 12 mm toward a compliant stop at 3 mm.",
        "The controller has a 100 µm slide scale. The stop force is hidden",
        "from it. Score the reaction on one slide during the last 200 ms",
        "of closure. The 1.07 N pulse gets an extra 1.55 s for slow travel.",
        "Require ±20% on the two light requests and ±10% on the two heavier",
        "ones. All runs made contact, retained positive mean force and",
        "reopened clear. All 15 failures also fail the older force gates.",
        "Both commands use the same physical assembly within a pair.","",
        "| Hardware | Gap (µm) | Rate | μ | Inverse | Passed | 1.07 N | 2.3 N | 20 N | 31.5 N |",
        "|---|---:|---:|---:|---|---:|---:|---:|---:|---:|"]
    for (key,inv) in pin_trials.VARIANTS:
        z=[r for r in rows if r["fit"]==(key or "ideal") and (r["inverse"]=="Center")==inv]
        assert len(z)==32
        gap,k,mu=FITS.get(key,("–","–","–"))
        values=[]
        for n in PULSES:
            x=[r["seat_N"] for r in z if r["N"]==n]
            values.append(f"{min(x):.3f}–{max(x):.3f}")
        lines.append(f'| {z[0]["fit"].title()} | {gap} | {k} | {mu} | {z[0]["inverse"]} | {sum(r["passed"] for r in z)}/32 | '+" | ".join(values)+" |")
    a,b=changes
    lines+=["","Entries are ranges of mean force in N over the two clocks,",
        "two motor models and two bus slots. The previous Early inverse",
        "uses a piecewise linear spring. Center uses nominal pin geometry,",
        "22.5 µm fitted clearance and zero friction. The high readings all",
        "occur with M1. All four low readings occur with M6 at 31.5 N.","",
        f'Only one of 208 clock pairs changes decision. `{a["id"]}` at 8 kHz',
        f'gives {a["seat_N"]:.4f} N against a 34.65 N upper edge.',
        f'At 48 kHz `{b["id"]}` gives {b["seat_N"]:.4f} N.',
        f'The 100 µm slide scale stays on code {a["codes_100um"]} in the first run and',
        f'code {b["codes_100um"]} in the second. The counts are individually stable.',
        "A stable count cannot establish accurate force.","",
        "## Transmission check","",
        "The two coils act on circular pins through unilateral contact.",
        "Each native step updates the fixed-tendon stiffness using the",
        "secant of pin displacement and the instantaneous moment arm.",
        "A separate virtual-work calculation includes sliding friction and",
        "the original relative damping. Compare its signed effort with",
        "the passive generalized forces of both slides and the rotor,",
        "removing their separate joint damping. The largest discrepancy",
        f'across {sum(r["observations"] for r in rows):,} steps was {high(rows,"passive_error_nN")*1.e-9:.2g} N.',
        "Sixteen matching control runs reproduce the original native",
        "motion, drive measurements and model hashes exactly.","",
        f'Peak stop reaction {high(rows,"peak_N"):.3f} N, spring load {high(rows,"peak_spring_N"):.3f} N,',
        f'travel {high(rows,"travel_mm"):.3f} mm and slide speed {high(rows,"slide_mm_s"):.3f} mm/s',
        "are within the modeled limits. The massless, memoryless contact",
        "has no follower impact, backlash history or static friction.",
        "The [fit study](seats.md) and [energy test](shaft_energy.md)",
        "remain separate. Do not infer safe loads or a hand ready for use.",
        "Test a narrower spring rate band on displaced stops next.","",
        "[416 runs](pinbench.csv) · [Protocol](../paper/experiments.md) ·",
        "[Model](../robot/pin_law.py). Run `python -m scripts.pin_report`.","",
        *sources({"pinbench":g["pinbench"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        write_table(E/"pinbench.csv",results(g))
        style()
        plot(g)
        (E/"pinbench.md").write_text(report(g))
