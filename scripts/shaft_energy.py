"""F39k and l. Keep conditional kinetic tests distinct from static torque windows."""
from collections import Counter
import json
import numpy as np
from robot.shaft_stop import ENERGY,settings
from robot.storage import Budget
from scripts import blocked_shaft as design
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import high

INPUTS="loadstop inertstop triplimit"
LABELS=("M1 coast","M1 damp","M1 brake","M6 coast","M6 damp","M6 brake","Free 10","Free 50")


def plate():
    parts=json.loads((E.parent/"hardware/cad/fit.json").read_text())["poses"][0]["parts"]
    mass=parts["drive_plate"]["mass_g"]+sum(parts["drive_pin_"+str(j)]["mass_g"] for j in range(4))
    assert mass<8.
    return mass,mass*25.37**2/1000.


def results(g):
    plate()
    rows,limits=[],[]
    def key(c):
        return c["kg"],c["load_N"],c["rate_mm_s"],c["lag_ms"]
    old={key(r["initial"]):r for r in g["loadstop"]}
    for r,c in zip(g["inertstop"],design.compressions(),strict=True):
        assert r["initial"]==c and r["mode"]=="M"
        m=r["metrics"]
        prior=old.get(key(c))
        if c["lag_ms"]:
            assert prior and m["max_at_delay_N"]==prior["metrics"]["elastic_plus_drag_N"]
        else:
            assert m["max_at_delay_N"]==m["trip_N"] and not prior
        assert m["corners"]==128 and 0<=m["corner"]<128
        assert m["changed"]==0 and m["peak_delta_N"]<=.02 and m["position_delta_um"]<=2. and m["error_uJ"]<=10.
        counts=[m[k] for k in ("stop_count","force_count","task_count")]
        assert 0<=counts[0]<=counts[1]<=counts[2]<=128
        assert r["events"]==[k for k,v in zip(("hard_contact","force","task"),counts,strict=True) if v]
        assert (m["bounded_peak_N"] is None)==bool(counts[0])
        assert m["peak_before_stop_N"]>=m["max_at_delay_N"]
        assert abs(sum(m["energy_mJ"].values())-m["start_mJ"])<m["error_uJ"]*.001+5.e-6
        assert m["maximum_impact_mJ"]==m["energy_mJ"]["impact"]
        code=design.MODES.index((c["plant"],c["method_stop"]))
        row=dict(id=r["id"],case=r["case"],prior=prior and prior["id"],group=code,
                 mechanism=LABELS[code],bar_kg=c["kg"],lag_ms=c["lag_ms"],load_N=c["load_N"],
                 speed=c["rate_mm_s"],passed=not r["events"],events=" ".join(r["events"]),
                 **{k:v for k,v in m.items() if k not in ("energy_mJ","forced","approach_room_Nm","variation")})
        for j,tol in enumerate(m["variation"]):
            row["sign"+str(j)]=tol
        for j in ENERGY:
            row[j+"_mJ"]=m["energy_mJ"][j]
        for p in ("m1","m6"):
            row[p+"_forced"]=m["forced"][p]
            row[p+"_room_Nm"]=m["approach_room_Nm"][p]
        row["forced"]=bool(c["lag_ms"] and code<6 and m["forced"][c["plant"]])
        rows.append(row)
    for r,c in zip(g["triplimit"],design.intervals(),strict=True):
        assert r["initial"]==c
        m,flags=settings(c)
        assert r["events"]==flags
        for k,v in r["metrics"].items():
            assert (v is None and m[k] is None) or abs(v-m[k])<1.e-6
        limits.append(dict(id=r["id"],case=r["case"],load_N=c["load_N"],eta=c["eta"],
                           error=c["error"],passed=not flags,**r["metrics"]))
    assert len(rows)==256 and len(limits)==45
    return rows,limits


def plot(g):
    from matplotlib.patches import Rectangle
    rows,limits=results(g)
    fig=plt.figure(figsize=(13.35,7.8))
    fig.subplots_adjust(left=.109,right=.982,bottom=.142,top=.815,wspace=.155,hspace=.43)
    grid=fig.add_gridspec(2,4,height_ratios=[1.35,1.])
    fig.text(.036,.943,"A blocked grip can keep tightening after the drive cuts out",weight="bold",fontsize=17)
    fig.text(.036,.892,"Conditional simulation    /    warm bar error case    /    numbers show peak N per side    /    HIT means the force cannot be bounded",color="#455d6b",fontsize=10.)
    for j,(load,delay) in enumerate(((2.3,0.),(2.3,5.125),(31.5,0.),(31.5,5.125))):
        ax=fig.add_subplot(grid[0,j])
        ax.set_title(f"{load:g} N at {delay:g} ms delay",loc="left",fontsize=10.1)
        ax.set(xlim=(-.5,3.5),ylim=(7.5,-.5),xticks=range(4),xticklabels=["4.5","15","24","36"],
               yticks=range(8),yticklabels=LABELS if not j else [""]*8)
        ax.grid(False)
        ax.tick_params(length=0,pad=5,labelsize=8.4)
        block=[r for r in rows if r["lag_ms"]==delay and r["load_N"]==load and r["bar_kg"]]
        assert len(block)==32
        for r in block:
            i=design.SPEEDS.index(r["speed"])
            y=r["group"]
            n=r["bounded_peak_N"]
            label="HIT" if n is None else f"{n:.2f}"
            hue=("#3e4156" if n is None else "#a03421" if n>36. else "#80501a" if not r["passed"] else "#147262")
            ax.add_patch(Rectangle((i-.481,y-.465),.962,.93,facecolor=hue))
            ax.text(i,y,label,ha="center",va="center",color="white",fontsize=8.1)
    fig.text(.111,.436,"Approach speed (mm/s)      /      Green meets both limits      /      Ochre exceeds task      /      Red exceeds 36 N      /      Blue reaches the travel stop",
             color="#455d6b",fontsize=9.)
    a=fig.add_subplot(grid[1,:2])
    b=fig.add_subplot(grid[1,2:])
    z=[r for r in rows if r["lag_ms"]==0 and r["bar_kg"]==0 and r["speed"]==15. and r["load_N"]==31.5]
    a.bar(np.arange(8),[r["bounded_peak_N"]-30. for r in z],bottom=30.,width=.72,color=[COLORS[i//3] for i in range(8)])
    a.set(xticks=range(8),xticklabels=[s.replace(" ","\n") for s in LABELS],ylim=(30.,42.2),ylabel="Reaction (N)")
    a.tick_params(axis="x",labelsize=8.4)
    a.axhline(36.,ls="--",color="#a03421",lw=1.)
    a.axhline(34.65,ls=":",color="#80501a",lw=1.)
    a.set_title("A   Perfect reading, 31.5 N at 15 mm/s, no delay",loc="left",fontsize=10.7)
    b.set_title("B   Static 31.5 N window at the input",loc="left",fontsize=10.7)
    for i,v in enumerate((1.,.91,.82)):
        z=[r for r in limits if r["eta"]==v and r["load_N"]==31.5]
        b.plot([r["error"]*100 for r in z],[1000.*r["width_Nm"] for r in z],marker="o",ms=4,lw=1.7,
               color=COLORS[i],label=f"{100*v:g}%")
    b.axhline(0.,c="#415365",ls="--",lw=.8)
    b.legend(ncol=3,loc="upper right",frameon=False,fontsize=8.3)
    b.set(xlabel="Breakaway tolerance per side (%)",ylim=(-220,118))
    b.text(.016,.038,"Width (mN m)",transform=b.transAxes,fontsize=8.6,color="#455d6b")
    fig.text(.047,.023,"Free 10 and 50 keep only the indicated inertia in 10⁻⁶ kg m². Input window width below zero rules out a static setting for that efficiency.",
             color="#455d6b",fontsize=9.25)
    save(fig,"shaft_energy")


def report(g):
    z,limits=results(g)
    mass,inertia=plate()
    flags=Counter(e for r in g["inertstop"] for e in r["events"])
    assert flags==dict(task=191,force=88,hard_contact=55)
    assert sum(r["passed"] for r in limits)==33
    assert sum(r["forced"] for r in z)==36
    lines=["# F39k and l · what happens after a shaft gets a stop signal","",
        "![Peak force and breakaway window](figures/shaft_energy.svg)","",
        "**65/256 conditional tests stay within both limits.**",
        "In 88 the model exceeds 36 N or reaches the mechanical stop.",
        "Of these, 55 touch the stop and have no bounded peak load.",
        "The remaining failures miss a tighter task limit. These counts",
        "compare chosen conditions. They are not failure probabilities.",
        "No setting here licenses powered motion.","",
        "## Where the energy goes","",
        "Start at the latest threshold in [the earlier monitor test](padsense.md).",
        "Use either an ideal sensor or the assumed warm 10 kg error with",
        "0.5% residual coupling. Prescribe speed until the threshold or",
        "for 5.125 ms longer. These are impact conditions. For 36 delayed",
        "motor entries at least one corner already needs more torque",
        "than the modeled drive has, even ignoring extra load friction.",
        "Keep them, flagged, to test what an imposed incoming motion",
        "could do. Other entries have no guarantee of tracking.","",
        "Each test covers the [128 cartridge corners](cell.md) to first",
        "zero velocity or first touch at 2.65 mm. The fixed jaw load is",
        "the nonlinear spring response plus an 18 N s/m damper per side.",
        "The two [motor fits](../design/pendulum.md) retain reflected inertia,",
        "friction and 0.82 transmission efficiency. Coast removes electrical",
        "effort. Damp retains the modeled speed term at zero command.",
        "Brake applies the full opposing 1.2 N m at once. It is an ideal limit.",
        "These accelerations and the motor response require bench checks.","",
        f'The [prior plate](../hardware/cad/fit.json) and four pins weigh {mass:.3f} g',
        f'in CAD. Concentrating that mass at 25.37 mm gives {inertia:.3f} × 10⁻⁶',
        "kg m². The free cases assume 10 or 50 × 10⁻⁶ kg m², including",
        "possible attachments, with neither motor drag nor mesh losses.",
        "The motor and its kinetic energy are assumed to be disconnected",
        "instantly at the end of the delay. Where the detached motor stops",
        "is unsolved. No tested part yet provides that action.","",
        "| Response | Clear / 32 | Stop hits | Failed 36 N gate incl. hits | Pre-delay motion conflicts | Largest impact (mJ) |",
        "|---|---:|---:|---:|---:|---:|"]
    for i,label in enumerate(LABELS):
        q=[r for r in z if r["group"]==i]
        forced=str(sum(r["forced"] for r in q)) if i<6 else "—"
        lines.append(f'| {label} | {sum(r["passed"] for r in q)} | {sum(bool(r["stop_count"]) for r in q)} | '+
          f'{sum(bool(r["force_count"]) for r in q)} | {forced} | {high(q,"maximum_impact_mJ"):.3f} |')
    lines+=["","The conflict column tests commanded speed through the delay",
        "using an upper bound on available torque. It applies only to",
        "the named attached motor. The CSV gives both motor bounds for",
        "the disconnected scenarios as well.","",
        "## At 15 mm/s on the high setting","",
        "All values are per side and keep the 31.5 N request,",
        "34.65 N task ceiling and 36 N machine ceiling. Compare the",
        "same starting speed with and without monitor error and lag.",
        "The maximum includes the force just before deceleration.","",
        "| Response | Incoming (mJ) | Perfect now (N) | Perfect late (N) | Warm now (N) | Warm late (N) |",
        "|---|---:|---:|---:|---:|---:|"]
    for i,label in enumerate(LABELS):
        q=[r for r in z if r["group"]==i and r["speed"]==15. and r["load_N"]==31.5]
        assert [(r["bar_kg"],r["lag_ms"]) for r in q]==[(0,0.),(0,5.125),(10,0.),(10,5.125)]
        peaks=["hit" if r["stop_count"] else f'{r["bounded_peak_N"]:.3f}' for r in q]
        lines.append(f'| {label} | {q[0]["start_mJ"]:.4f} | '+" | ".join(peaks)+" |")
    lines+=["","The ideal brake barely clears 36 N on M1 with no error or delay,",
        "and still misses the task limit. The delayed warm case already",
        f'reaches {q[-1]["max_at_delay_N"]:.3f} N before any brake can act. At the light',
        f'2.3 N threshold even an immediate warm reading can arrive at {z[128]["trip_N"]:.3f} N,',
        f'outside the {z[128]["task_N"]:.2f} N task ceiling. Disconnecting the mass',
        "cannot correct an inaccurate threshold.","",
        "### Numerical checks","",
        "A midpoint torque update resolves the first zero of angular",
        "speed or interpolates the remaining kinetic energy at first",
        "touch. Compare 100 and 50 µs on the motors, 2 and 1 µs after",
        "disconnection. All 32,768 corner decisions agree between grids.",
        f'Peak changes are {high(z,"peak_delta_N"):.6f} N and {high(z,"position_delta_um"):.6f} µm.',
        "The energy check integrates the exact loaded portion of each",
        "spring channel analytically, separating stored energy from its",
        "signed friction sensitivity. The maximum work imbalance is",
        f'{high(z,"error_uJ"):.4f} µJ. These are discretization checks, not calibration.',"",
        "## Can a passive release transmit the load?","",
        "Let η be the fraction of input torque delivered after the",
        "release location and e its fractional breakaway variation.",
        "A nominal setting T must be at least 2 RF / [η (1 − e)]",
        "and at most 2 R × 36 / (1 + e), where R = 10 mm and F is",
        "the required force on each pad. The model assumes equal",
        "loading and symmetric breakaway in either direction.","",
        "| Required (N) | Delivered | Required input (N m) | Max tolerance | Feasible tested errors |",
        "|---|---:|---:|---:|---|"]
    for j in range(0,len(limits),5):
        block=limits[j:j+5]
        r=block[0]
        accepted=", ".join(f'{100*x["error"]:.0f}%' for x in block if x["passed"]) or "none"
        tol=f'{100*r["best_error"]:.2f}%' if r["best_error"]>=0. else "no window"
        lines.append(f'| {r["load_N"]:.2f} | {100*r["eta"]:.0f}% | {r["required_Nm"]:.4f} | {tol} | {accepted} |')
    lines+=["","33/45 combinations have some static setting. If the full 18%",
        "loss is downstream the 31.5 N setting would need 0.7683 N m",
        "against a 0.7200 N m cap. Even accepting the 28.35 N low end",
        "leaves only about ±2.02%. Measure bidirectional transmission,",
        "breakaway variation and pad imbalance on a passive rig before",
        "adding an input clutch. Also investigate restricting elastic",
        "travel or decoupling closer to the slides. A release could",
        "drop a plate. Neither holding after power loss, re-engagement,",
        "recoil, clutch heating nor human contact is covered.","",
        "[256 compressions](inertstop.csv) include the F39j match where",
        "available, counts across all corners and the energy allocation",
        "for maximum impact or maximum bounded reaction.",
        "[45 static windows](triplimit.csv) include the required setting",
        "range. Rebuild with `python -m scripts.shaft_energy`.","",
        *sources({k:g[k] for k in ("inertstop","triplimit")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        g=groups(INPUTS)
        compressions,intervals=results(g)
        write_table(E/"inertstop.csv",compressions)
        write_table(E/"triplimit.csv",intervals)
        style()
        plot(g)
        (E/"shaft_energy.md").write_text(report(g))
