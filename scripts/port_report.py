"""F39r,s. Stop forces and solver behavior of the actual pin transmission."""
import numpy as np

from robot.ledger import canonical
from robot.storage import Budget
from scripts import pin_port,dry_trials
from scripts.cloth_report import groups,perf,sources,device_report,E,style,plt,COLORS,save,write_table

INPUTS="pinbench pinmatch pincpu pincuda dryaxis"
LOADS=(1.07,2.3,20.,31.5)
LABELS=("Hard","Slide","Rotor","Both")


def index(c):
    return canonical({k:v for k,v in c.items() if k not in ("model","device","backend","count_trace")})


def sample(r,c,prior=None):
    m=r["metrics"]
    a,b=m["native"],m["warp"]
    t=c["pulse"]
    assert r["initial"]==dict(pin_port.COMMON,seed=0,mode="M",**c)
    assert m["release_s"]==(2.85 if t==1.07 else 1.30)
    assert m["observations"]==round((m["release_s"]+.7)/c["dt"])
    assert max(m["peak_error_nN"],m["warp_error_nN"])<=1.e4
    assert r["events"]==list(dict.fromkeys(m["agreement_flags"]+m["native_flags"]+m["warp_flags"]))
    assert (r["outcome"]=="pass")==bool(not r["events"])
    if prior:
        assert r["assets_sha256"]==prior["assets_sha256"]
        assert all(m[k]==prior["metrics"][k] for k in ("native","native_drive","peak_error_nN"))
    row=dict(id=r["id"],case=r["case"],reference=prior and prior["id"],device=c["device"],
             motor=c["series"]["plant"].upper(),slot=c["jaw_tags"],khz=round(.001/c["dt"]),
             fit=c["series"].get("cartridge","ideal"),inverse="center" if c["series"].get("pin_inverse") else "early",
             N=t,law=c.get("friction_model","hard"),passed=not r["events"],events=" ".join(r["events"]),
             native_events=" ".join(m["native_flags"]),warp_events=" ".join(m["warp_flags"]),
             disagreement=" ".join(m["agreement_flags"]),n=m["observations"],peak_error_nN=m["peak_error_nN"],
             warp_error_nN=m["warp_error_nN"],position_mm=m["position_mm"],at_ms=m["at_ms"])
    limits=dict(touch_ms=10.,last_ms=10.,shaft_peak=2.,slide_peak=2.,seat_N=max(.25,.1*abs(a["seat_N"])))
    for k,v in limits.items():
        delta=b[k]-a[k]
        assert (k in m["agreement_flags"])==(abs(delta)>v)
        row["delta_"+k]=delta
    assert (m["position_mm"]>.5)==("position" in m["agreement_flags"])
    for key,tr in (("native",a),("warp",b)):
        flags=m[key+"_flags"]
        assert (abs(tr["seat_N"]/t-1.)>(.2 if t<10 else .1))==("regulation" in flags)
        assert (tr["max_N"]>36.)==("stop_load" in flags)
        assert (m[key+"_drive"]["deflection_mm"]>2.65)==("hard_stop" in flags)
        for k in ("seat_N","max_N","touch_ms","last_ms","final_mm"):
            row[key+"_"+k]=tr[k]
        row[key+"_spring_N"]=m[key+"_drive"]["peak_N"]
        row[key+"_codes"]=" ".join(map(str,m["seat"][key]["codes"]))
    return dict(row,native_s=r["performance"]["native_s"],**perf(r))


def ports(g):
    refs={index(r["initial"]):r for name in ("pinbench","pinmatch") for r in g[name]}
    result=[]
    for x,y,c in zip(g["pincpu"],g["pincuda"],pin_port.cases(),strict=True):
        ref=refs.get(index(x["initial"]))
        if not ref:
            assert (c["series"]["cartridge"] in ("opp_low","opp_high") and
                    c["dt"]==.000125 and c["jaw_tags"]=="b")
        a=sample(x,dict(c,device="cpu"),ref)
        b=sample(y,dict(c,device="cuda:0"),x)
        assert x["events"]==y["events"]
        for dest in (a,b):
            dest.update(cpu=x["id"],gpu=y["id"],original=ref and ref["id"],
                        board_seat_N=b["warp_seat_N"]-a["warp_seat_N"],
                        board_travel_mm=b["position_mm"]-a["position_mm"],
                        board_last_ms=b["warp_last_ms"]-a["warp_last_ms"],
                        board_peak_N=b["warp_spring_N"]-a["warp_spring_N"])
        result.extend([a,b])
    assert len(result)==324 and sum(bool(r["original"]) for r in result)==292
    return result


def dry(g):
    result=[]
    for r,c in zip(g["dryaxis"],dry_trials.cases(),strict=True):
        ref=g["pincpu"][c["port_case"]]
        row=sample(r,dict(c,device="cpu"),ref)
        m=r["metrics"]
        loss=m["friction"]
        law=c["friction_model"]
        assert loss["slide"]==(law in ("slide","both")) and loss["rotor"]==(law in ("rotor","both"))
        assert loss["impedance"]==[.9]*3 and max(loss["max_error_nN"])<=1.e4
        if law=="hard":
            assert {k:v for k,v in m.items() if k!="friction"}==ref["metrics"]
            assert r["events"]==ref["events"] and r["outcome"]==ref["outcome"]
        row.update(port=c["port_case"],prior=ref["id"],prior_events=" ".join(ref["events"]),
                   rotor_error_nN=loss["max_error_nN"][0],left_error_nN=loss["max_error_nN"][1],
                   right_error_nN=loss["max_error_nN"][2])
        for k in ("native","warp"):
            u=loss[k]
            assert u["seat_N"]==m[k]["seat_N"]
            assert abs(sum(u[p] for p in ("pin_N","seat_N","drag_N","damping_N"))-u["residual_N"])<3.e-6
            row.update({k+"_"+p:v for p,v in u.items()})
        result.append(row)
    assert len(result)==256
    return result


def series(g):
    cpu=ports(g)[::2]
    separate=dry(g)
    sets=[[cpu[i] for i in [r["port"] for r in separate[16:96]]]]
    sets.extend([separate[j:j+80] for j in (16,96,176)])
    for i in range(80):
        assert len(set((s[i]["native_seat_N"],s[i]["motor"],s[i]["khz"],s[i]["fit"],s[i]["N"])
                       for s in sets))==1
    return sets


def plot(g):
    z=series(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.,5.75),gridspec_kw=dict(width_ratios=(1.27,1.)))
    fig.subplots_adjust(left=.079,right=.969,top=.778,bottom=.229,wspace=.235)
    fig.text(.038,.925,"A stationary jaw can hide missing contact force",weight="bold",fontsize=16)
    fig.text(.038,.857,"Symmetric stop simulation   /   identical commands, spring law and dry limits   /   each group has 20 paired cases at 1.07 N",
             fontsize=9.6,color="#455d6b")
    a.axhspan(.856,1.284,color="#e5f1ec",zorder=0)
    a.axhline(1.07,color="#687884",lw=1,ls="--")
    for j,pool in enumerate(z):
        s=[r for r in pool if r["N"]==1.07]
        assert len(s)==20
        for i,r in enumerate(s):
            x=j+((i%4)-1.5)*.115
            u,v=r["native_seat_N"],r["warp_seat_N"]
            a.plot([x,x],[u,v],lw=.75,c="#b7bfc5")
            a.scatter(x,u,c=COLORS[2],marker="x",s=28,lw=1,label="Native" if i+j==0 else "",zorder=4)
            a.scatter(x,v,c=COLORS[0 if r["passed"] else 1],s=16,marker="o",
                      label=("Warp outside" if not j else "Warp inside") if i==0 and j<2 else "",zorder=3)
    a.set(xticks=range(4),xticklabels=LABELS,xlim=(-.51,3.51),ylim=(.625,1.325),ylabel="Mean stop force per jaw (N)")
    a.legend(loc="lower center",ncol=3,bbox_to_anchor=(.5,-.315),fontsize=8.8,frameon=False)
    a.set_title("A    Only a slide change restores light contact",loc="left",fontsize=11.)
    runs=[r for r in dry(g) if r["port"]==33]
    assert [r["law"] for r in runs]==list(dry_trials.RULES)
    rows=[(runs[0],"native")]+[(r,"warp") for r in runs]
    x=np.arange(5)
    y=np.array([r[k+"_seat_N"] for r,k in rows])
    drag=np.array([r[k+"_drag_N"] for r,k in rows])
    pin=np.array([-r[k+"_pin_N"] for r,k in rows])
    b.bar(x,y,.62,color=COLORS[0],label="Contact")
    b.bar(x,drag,.62,bottom=y,color=COLORS[1],label="Slide friction")
    b.scatter(x,pin,c="#142d41",marker="_",s=470,lw=2,zorder=3,label="Pin pull")
    b.set(xticks=x,xticklabels=["Native",*LABELS],ylabel="Closing load per jaw (N)",ylim=(0.,1.23))
    b.legend(loc="lower center",ncol=3,bbox_to_anchor=(.5,-.315),fontsize=8.45,frameon=False)
    b.set_title("B    Centered pins, M1 at 8 kHz, slot A",loc="left",fontsize=11.)
    fig.text(.062,.032,"Green band shows the allowed range. Slide and Rotor apply the finite-impedance law to one coordinate. Native uses it on all three.",fontsize=9,color="#455d6b")
    save(fig,"pinport")

def peak(z,key):
    return max(abs(r[key]) for r in z)


def report(g):
    rows=ports(g)
    cpu=rows[::2]
    gpu=rows[1::2]
    d=dry(g)
    batches=series(g)
    controls=[r for r in d if r["port"]==33]
    assert [r["case"] for r in cpu if r["native_events"]]==[161]
    bad=[r for r in cpu if r["warp_events"]]
    assert len(bad)==40 and all(r["N"]==1.07 and r["warp_events"]=="regulation" for r in bad)
    assert sum(r["disagreement"]=="seat_N" for r in cpu)==16
    assert [sum(r["passed"] for r in z) for z in batches]==[60,80,60,80]
    def rate(z,key):
        return sum(r["n"] for r in z)/sum(r[key] for r in z)
    total=sum(r["n"] for r in d)
    light=[r for r in batches[0] if r["N"]==1.07]
    budget=max(peak(d,k+"_error_nN") for k in ("rotor","left","right"))
    weak=controls[0]
    lines=["# F39r–s · light grip and dry friction","",
        "![Two implementations of static friction](figures/pinport.svg)","",
        "## What failed on the stop","",
        "At 1.07 N, a dry force supported by a slide at rest can",
        "use much of the intended pinch. The original reduced jaw",
        "misses the 20% mean force band on 40/40 light requests",
        "on both CPU and GPU. This includes all eight ideal drives.",
        "Native MuJoCo clears all 40. Keep both slide assumptions",
        "for cloth contact. A fit to one solver cannot determine",
        "physical breakaway or creep.","",
        "121/162 joint decisions pass on each device. Sixteen of",
        "the forty light misses also exceed the allowed difference",
        "between solvers. The remaining miss is the original native",
        f'high-load case [413](pinbench.md) at 48 kHz. The native mean',
        f'is {cpu[-1]["native_seat_N"]:.4f} N against the 34.65 N upper limit.',
        f'The reduced result is {cpu[-1]["warp_seat_N"]:.4f} N. At 8 kHz these means',
        f'are {cpu[-2]["native_seat_N"]:.4f} and {cpu[-2]["warp_seat_N"]:.4f} N. This remains a failure',
        "even where the reduced drive passes. Neither solver trips",
        "the 36 N peak spring or contact gate or the 2.65 mm limit.","",
        f'From native to CPU Warp, peak trajectory error is {peak(cpu,"position_mm"):.4f} mm.',
        f'First and last touch differ by up to {peak(cpu,"delta_touch_ms"):.3f} and {peak(cpu,"delta_last_ms"):.3f} ms.',
        "146/162 cases reproduce earlier native assets, motion,",
        "loads and transmission errors exactly. The other sixteen",
        "are the matched pin extremes in slot B at 8 kHz, which",
        "were absent from that comparison. All 162 paired native",
        "checks agree across device jobs. Passive transmission",
        "and Warp peak checks both clear 0.00001 N.","",
        "## Separate the two sources of friction","",
        "For slot A use identical pulses and stops on 80 paired",
        "settings (five transmissions × two motors × two clocks ×",
        "four forces). The first row reuses the CPU controls. Repeat",
        "16 of them with new observers. Every original metric and",
        "event matches. The other 240 runs change only the selected",
        "friction equation. The controller reads no contact forces.",
        "All error columns use maximum absolute difference from",
        "native. Position is the worst discrepancy at any step.","",
        "| Coordinate with finite impedance | Pass /80 | Mean force error (N) | First touch (ms) | Last touch (ms) | Position (mm) |",
        "|---|---:|---:|---:|---:|---:|"]
    for label,pool in zip(("Neither","Slide","Rotor","Both"),batches,strict=True):
        vals=" | ".join(f"{peak(pool,k):.6f}" for k in ("delta_seat_N","delta_touch_ms","delta_last_ms","position_mm"))
        lines.append(f'| {label} | {sum(r["passed"] for r in pool)} | {vals} |')
    lines+=["",
        f'The original slot A reduced forces range from {min(r["warp_seat_N"] for r in light):.4f} to',
        f'{max(r["warp_seat_N"] for r in light):.4f} N at the 1.07 N request. The original slide rule',
        "can cancel velocity in one step subject to the dry limit.",
        "The alternate slide relaxes velocity with finite impedance.",
        "On this symmetric three-coordinate test the signed",
        "prediction is −0.9 (F + m b v), clipped to the configured",
        "limit, with smooth generalized force F including damping,",
        "inertia m and b equal to 2 divided by 0.95 times the",
        "reciprocal time constant (20 ms slides, 2 ms rotor).",
        f'Across {total:,} steps on 256 stops the largest error over',
        f'all three coordinates is {budget:.3f} nN equivalent per jaw.',
        "This check is specific to the diagonal free-axis model.",
        "A wrist, asymmetric contact or closed chain requires another check.","",
        "## Where the light load goes","",
        "CPU case 33, center pins, M1, 8 kHz, 100 µm slide scale.",
        "Signed forces in N on one slide over the last 200 ms before",
        "opening. Positive means opening. Sum is mean inertial force.",
        "Display precision hides some nonzero motion. The fixed fraction",
        "counts exact zero velocity at integration samples.","",
        "| Law | Pin | Stop | Dry | Damping | Sum | Fixed (%) |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for label,(r,k) in zip(("Native",*LABELS),[(weak,"native")]+[(r,"warp") for r in controls],strict=True):
        vals=" | ".join(f"{r[k+'_'+term+'_N']:+.6f}" for term in ("pin","seat","drag","damping","residual"))
        lines.append(f'| {label} | {vals} | {100*r[k+"_fixed_fraction"]:.2f} |')
    lines+=["",
        f'Both read only count {weak["native_codes"]} while the hard slide carries',
        f'{weak["warp_drag_N"]:.4f} N in friction. Rotor changes alone leave this shortfall.',
        "Measure the unloaded slide force during a slow reversal, then",
        "hold a known small force and record displacement and stop force",
        "through opening. A single final encoder reading cannot separate",
        "these cases. Keep the two slide laws for [the 64 mm hand](../design/gripper.md).","",
        "## A serial recurrence on two devices","",
        "No outcome changes on transfer. Across all 162 pairs the",
        f'largest absolute changes between rounded records are {peak(gpu,"board_seat_N"):.6f} N',
        f'in mean force, {peak(gpu,"board_peak_N"):.6f} N in peak spring force, {peak(gpu,"board_last_ms"):.6f} ms',
        f'in final touch and {peak(gpu,"board_travel_mm"):.6f} mm in maximum position error.',
        "The native simulation is timed separately. Aggregate rates",
        "divide all steps by total measured time for each implementation.","",
        "| Host for the paired job | Native (steps/s) | Warp (steps/s) | Warp elapsed (s) | CUDA events (s) |",
        "|---|---:|---:|---:|---:|"]
    for host,pool in (("CPU",cpu),("GPU",gpu)):
        event=f'{.001*sum(r["cuda_interval_ms"] for r in pool):.3f}' if host=="GPU" else "—"
        lines.append(f'| {host} | {rate(pool,"native_s"):,.0f} | {rate(pool,"wall_s"):,.0f} | '+
                     f'{sum(r["wall_s"] for r in pool):.3f} | {event} |')
    lines+=["",
        "One thread advances each entire trace. Keep these scalar",
        "audits on CPU. Parallel cloth workloads have different",
        "scaling. Native includes model and observer work. Warp uses",
        "a prepared state and excludes compilation and host readback.",
        "None of the rates measures physical robot control latency.","",
        "[Paired devices](pinport.csv) · [Friction interventions](dryaxis.csv) ·",
        "[Protocol](../paper/experiments.md). Run `python -m scripts.port_report`.","",
        *device_report(g["pincuda"]),*sources({k:g[k] for k in ("pincpu","pincuda","dryaxis")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        data=groups(INPUTS)
        write_table(E/"pinport.csv",ports(data))
        write_table(E/"dryaxis.csv",dry(data))
        style()
        plot(data)
        (E/"pinport.md").write_text(report(data))
