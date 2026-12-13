"""F37c,d,f. Compare local and global brush contact changes across soaked-dish routes."""
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import data,write_table,E,style,save,sources,plt,COLORS
from scripts.wash_report import pair,SLIDES,scenario

NEW="wetclassic wetlib wetray railrim wetsingle raillocal wetlocal wetfine"
INPUTS="loadedhand "+NEW
LABELS=("3.3.7 multi","4.1.0 multi","4.1.0 single","4.1.0 rail only")
METHOD={"wetclassic":0,"wetlib":1,"wetray":1,"wetsingle":2,"wetlocal":3,"wetfine":3}


def groups(names):
    # Original 0–7 stay under wetlib. Only 8–23 were run with the camera fix.
    return {n:sorted(data(n),key=lambda r:r["case"]) for n in names.split()}


def observation(r,prior):
    m=r["metrics"]
    c=r["initial"]
    base=prior["initial"]
    i=c["matched_case"]
    tag=METHOD[r["batch"]]
    args=dict(base,direction_check=True,matched_case=i)
    if tag==2:
        args["narrowphase"]="single_tight"
    if tag==3:
        args.update(rail_only=True,signed_center=True)
    if r["batch"]=="wetfine":
        args.update(dt=(.000125 if r["case"]<4 else .0000625))
    assert args==c and prior["case"]==i
    assert ("3.3.7" if tag==0 else "4.1.0") in r["environment"]
    if tag==0:
        assert r["assets_sha256"]==prior["assets_sha256"]
        assert {k:v for k,v in m.items() if k not in ("directions","recontact")}==prior["metrics"]
        assert [e for e in r["events"] if e!="wrong_normal"]==prior["events"]
        assert all(r["event_s"][k]==v for k,v in prior["event_s"].items())
    abort="grip_abort" in r["events"]
    b,p=(m["directions"][k] for k in ("brush","pad"))
    z=m["support"]
    clear=m["recontact"]
    j=m["jaw_drive"]["b"]
    prior_flags=m.get("prior_flags",{})
    assert ("wrong_normal" in set(r["events"]).union(prior_flags))==bool(b["oblique"]+p["oblique"])
    assert clear["first_ms"]==z["first_clear_ms"]
    if tag==3 and not abort:
        assert min(m["rail_calls"])>0
        np.testing.assert_allclose(np.abs(m["signed_mm"]),m["final_mm"],atol=1.e-6,rtol=0.)
    signed=m.get("signed_mm",[None]*3)
    return dict(id=r["id"],control=prior["id"],solver=LABELS[tag],case=SLIDES[scenario(r)],
        mode=r["mode"],seed=r["seed"],matched_case=i,dt_us=1.e6*c["dt"],duration_s=m["duration_s"],
        events=" ".join(r["events"]),prior_flags=" ".join(sorted(prior_flags)),abort=abort,passed=not r["events"],
        brush_hits=b["samples"],brush_rim=b["uncertain"],brush_min=b["minimum"],
        brush_wrong=b["oblique"],brush_reversed=b["reversed"],brush_wrong_N=b["maximum_bad_N"],
        pad_hits=p["samples"],pad_rim=p["uncertain"],pad_wrong=p["oblique"],pad_min=p["minimum"],
        pad_reversed=p["reversed"],pad_wrong_N=p["maximum_bad_N"],
        pressure_peak_N=max(m["brush_peak_N"]) if "brush_peak_N" in m else None,
        pressure_5ms_N=max(m["brush_window_N"]) if "brush_window_N" in m else None,
        mean_left_N=z.get("pad_mean_N",[None]*2)[0],mean_right_N=z.get("pad_mean_N",[None]*2)[1],
        peak_seat_N=z.get("peak_seat_N"),p05=z.get("ratio_p05"),shaft_mm_s=j["speed_mm_s"],
        slider_mm_s=j["slider_mm_s"],slip_mm=m.get("slip_mm"),clear_ms=clear["first_ms"],
        sustained_ms=clear["clear_ms"],last_ms=clear["last_sample_ms"],returns=clear["returns"],
        later_peak_N=clear["maximum_N"],loaded_ms=clear["loaded_ms"],verified="signed_mm" in m,
        x=signed[0],y=signed[1],z=signed[2],rail_a=m.get("rail_calls",[None]*2)[0],
        rail_b=m.get("rail_calls",[None]*2)[1],wall_s=r["wall_s"],worker_mib=r["worker_peak_kib"]/1024)


def results(g):
    assert [len(g[n]) for n in NEW.split()]==[12,8,16,4,24,2,24,8]
    assert [r["case"] for r in g["wetlib"]+g["wetray"]]==list(range(24))
    for a,b in zip(g["raillocal"],g["railrim"][1::2],strict=True):
        assert a["metrics"]["poses"]==b["metrics"]["poses"]
        assert min(a["metrics"]["rail_calls"])>0 and not a["events"]
    rows=[]
    for name in METHOD:
        for r in g[name]:
            i=r["initial"]["matched_case"]
            rows.append(observation(r,g["loadedhand"][i]))
    lookup={(r["solver"],r["matched_case"],r["dt_us"]):r for r in rows}
    assert len(rows)==len(lookup)==92
    for j,label in enumerate(LABELS):
        assert all((label,i,250.) in lookup for i in range(168 if j==0 else 156,180))
    pairs=[]
    for i in range(156,160):
        for dt in (250.,125.):
            a=lookup[LABELS[3],i,dt]
            b=lookup[LABELS[3],i,dt/2.]
            d=pair(a,b,"step")
            x,y=(r["sustained_ms"] for r in (a,b))
            d["delta_sustained_ms"]=None if x is None or y is None else y-x
            pairs.append(d)
    return rows,pairs


def plot(g):
    rows,pairs=results(g)
    fig,axs=plt.subplots(2,3,figsize=(14.0,8.1))
    fig.subplots_adjust(left=.074,right=.968,top=.805,bottom=.153,wspace=.31,hspace=.52)
    fig.suptitle("Localize the contact change to preserve the plate grip",size=18,weight="bold",x=.031,y=.965,ha="left")
    fig.text(.034,.885,"Same 24 paths   /   Native MuJoCo 4.1.0, 4 kHz    /    A single contact at the brushes leaves the multiple finger contacts active.")
    for ax,(key,title,label,limit) in zip(axs.ravel()[:4],[
        ("brush_wrong","Oblique brush contacts","Count",None),
        ("pressure_peak_N","Instantaneous peak","Rail force (N)",15.),
        ("pressure_5ms_N","5 ms mean peak","Rail force (N)",15.),
        ("slider_mm_s","Right-hand slide peak","Speed (mm/s)",40.)],strict=True):
        for j,method in enumerate(LABELS[1:]):
            chosen=[r for r in rows if r["solver"]==method and r["dt_us"]==250. and r[key] is not None]
            ax.scatter([j+.014*(r["matched_case"]-167.5) for r in chosen],[r[key] for r in chosen],
                       s=18,color=COLORS[(2,1,0)[j]],alpha=.8,edgecolors="white",linewidths=.35)
        ax.set(title=title,xticks=range(3),xticklabels=("Multi","Single","Rail only"),ylabel=label,xlim=(-.48,2.48))
        if limit:
            ax.axhline(limit,color=COLORS[1],ls="--",lw=1.)
        if key!="brush_wrong":
            ax.set_yscale("symlog",linthresh=5.)
            from matplotlib.ticker import FuncFormatter
            ax.yaxis.set_major_formatter(FuncFormatter(lambda x,pos:f"{x:g}"))
            ax.set_ylim(0.,610. if key!="pressure_5ms_N" else 310.)
            ax.set_yticks([z for z in [0,2,4,10,20,50,100,200,500] if z<ax.get_ylim()[1]])
    sel=[r for r in rows if r["solver"]==LABELS[3] and r["dt_us"]==250.]
    a,b=axs[1,1:]
    for r in sel:
        color=COLORS[int(r["seed"]==42001)*2]
        censored=r["sustained_ms"] is None
        when=r["last_ms"] if censored else r["sustained_ms"]
        a.plot([r["clear_ms"],when],[r["matched_case"]]*2,c=color,lw=1.2)
        a.plot(r["clear_ms"],r["matched_case"],"o",c=color,mfc="white",ms=4)
        a.plot(when,r["matched_case"],">" if censored else "o",c=color,ms=5 if censored else 4)
    a.set(title="First to sustained clearance",xlabel="Time from open (ms)",ylabel="F34j wash case")
    a.set_yticks([156,162,168,174,179])
    for j,method in enumerate(LABELS[1:]):
        q=[r for r in rows if r["solver"]==method and r["dt_us"]==250. and r["slip_mm"] is not None]
        b.scatter([j+.014*(r["matched_case"]-167.5) for r in q],[r["slip_mm"] for r in q],
                  c=COLORS[(2,1,0)[j]],s=18,edgecolors="white",linewidths=.35)
    b.axhline(10.,c=COLORS[1],ls="--",lw=1.)
    b.set_yscale("log")
    b.set(title="Peak grip motion",ylabel="Slip (mm, log)",xticks=range(3),xticklabels=("Multi","Single","Rail only"),xlim=(-.48,2.48))
    fig.text(.035,.062,"Single aborted 16 times. Missing final peaks and slip stay empty. Extreme single-contact results include invalid collisions. Use the CSV for each outcome.",fontsize=9.3)
    fig.text(.035,.028,"Clearance with local rail change. Circles mark first clearance (open) and uninterrupted clearance to 200 ms (filled). A triangle means loaded at 200 ms.",fontsize=9.3)
    save(fig,"wet")


def report(g):
    rows,pairs=results(g)
    write_table(E/"wet.csv",rows)
    write_table(E/"wet_pairs.csv",pairs)
    plot(g)
    paths=[[r for r in rows if r["solver"]==name and r["dt_us"]==250.] for name in LABELS]
    legacy,multi,single,rail=paths
    assert all(r["last_ms"]==200. for r in rail)
    assert all(r["returns"] for r in rail)
    assert sum(r["abort"] for r in single)==16
    def span(z,key):
        a=[r[key] for r in z if r[key] is not None]
        return f"{min(a):.2f}–{max(a):.2f}" if a else "–"
    def maxima(z,key):
        return max(r[key] for r in z if r[key] is not None)
    lines=["# A collision at the rim can change the verdict","",
           "![Grip and release by collision method](figures/wet.svg)","",
           "## F37c, F37d and F37f · assisted washing","",
           "A single contact per brush and plate removes all flagged",
           "brush directions in these motions while keeping the gripper",
           "patches. All 24 paths pass the existing gates with this",
           "change. Every release has at least one later touch.",
           "These development cases use one synthetic disc, two trays",
           "and a fixed brush insert. They cannot qualify a handheld",
           "implement, an ordinary sink or actual cleaning.","",
           "[Every scored motion](wet.csv) · [Paired time steps](wet_pairs.csv).",
           "Passes count all required gates for each path, including any",
           "observed direction below 0.99. Counts of contacts include",
           "repeated solver samples and are correlated. Fields for later",
           "events stay empty on early termination. The first row covers",
           "only seed 42001. Other rows include both seeds.","",
           "| Solver | Pass | Aborts | Bad brush / pad | Raw peak N | 5 ms peak N | Slip mm | Slide peak mm/s |",
           "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for name,z in zip(LABELS,paths,strict=True):
        lines.append(f"| {name} | {sum(r['passed'] for r in z)}/{len(z)} | {sum(r['abort'] for r in z)} | "
                     f"{sum(r['brush_wrong'] for r in z):,} / {sum(r['pad_wrong'] for r in z)} | "
                     f"{span(z,'pressure_peak_N')} | {span(z,'pressure_5ms_N')} | {span(z,'slip_mm')} | "
                     f"{span(z,'slider_mm_s')} |")
    lines+=["","Ranges use every available observation, including invalid runs.",
           "The eight globally single-contact paths to reach evaluation",
           "show catastrophic slip. The other sixteen abort during grasp.",
           "Any prior flags survive in the raw record and the CSV.","",
           "### Check both the direction and the force","",
           "All 12 original 3.3.7 repeats preserve the previous assets,",
           "scores and event times. Case 173 reproduces one reversed",
           f"contact carrying {maxima(legacy,'brush_wrong_N'):.2f} N.",
           "The native 4.1.0 multi-contact paths include",
           f"{sum(bool(r['brush_wrong']) for r in multi)} with oblique rail contacts,",
           f"minimum cosine {min(r['brush_min'] for r in multi):.6f}, maximum offending",
           f"contact {maxima(multi,'brush_wrong_N'):.3f} N. No negative projections",
           "occur there. Eight cases completed before a camera API mismatch.",
           "The vision call stopped the ninth, which was recorded.",
           "Only cases 8–23 continued in wetray with the corrected API.","",
           "The brush check uses the radial direction of the capsule. The",
           "plate check also requires a normal to the flat disc at verified",
           "interior contacts. The rim lacks that second independent test.",
           f"The local change leaves {sum(r['brush_rim'] for r in rail):,} brush and",
           f"{sum(r['pad_rim'] for r in rail):,} pad observations outside this test.","",
           "### Static repeats on 4.1.0","",
           "75 perturbations × two rails per row. Reproducing the two",
           "recorded starting manifolds recovers their direction error.",
           "The API distance check alone misses these errors.","",
           "| Attempt | Setting | Direction faults | Depth faults | API faults | Missing | Spurious |",
           "|---|---|---:|---:|---:|---:|---:|"]
    for i,r in enumerate(g["railrim"]+g["raillocal"]):
        m=r["metrics"]
        assert len(m["poses"])==150 and (i>=4 or i%2 or m["matched"])
        label="local" if i>=4 else ("single" if i%2 else "multi")
        lines.append(f"| {r['id']} | {label} | {m['angle']} | {m['depth']} | "
                     f"{m['distance']} | {m['missing']} | {m['spurious']} |")
    lines+=["","The [MuJoCo collision table](https://mujoco.readthedocs.io/en/latest/APIreference/APIglobals.html#mjcollisionfunc)",
            "is process global. A scoped serial worker routes only the",
            "two named capsule and cylinder pairs through single contact,",
            "then restores the previous function. Each rail has 151 calls",
            "per grid. Both local grids match the single-contact poses",
            "exactly. Treat this as a contact model sensitivity test.","",
            "### Clearance after the first light sample","",
            "The original timing gate uses the first sample with both sides",
            "below 0.05 N. The second observation measures uninterrupted",
            "clearance through 200 ms. A return means crossing back to",
            "at least 0.05 N on either side. The observation window begins",
            "50 ms before opening. A value of −50 ms on a lost plate has",
            "no meaning as an intentional release.","",
            "| Setting | First ms | Sustained ms | Loaded at end / observed | Returns | Later peak N | Pad support P05 |",
            "|---|---:|---:|---:|---:|---:|---:|"]
    for name,z in zip(LABELS,paths,strict=True):
        seen=[r for r in z if r["last_ms"] is not None]
        lines.append(f"| {name} | {span(seen,'clear_ms')} | {span(seen,'sustained_ms')} | "
                     f"{sum(r['sustained_ms'] is None for r in seen)}/{len(seen)} | "
                     f"{min(r['returns'] for r in seen)}–{max(r['returns'] for r in seen)} | "
                     f"{span(seen,'later_peak_N')} | {span(z,'p05')} |")
    lines+=["","Case 173 remains loaded at 200 ms with the local change.",
            "Treat its sustained time as unknown. A repeatable last contact",
            "also needs stability in the approach, separation and retreat.",
            "The test measures the simulated normal load, which can include",
            "contact chatter. It cannot count physical bounces.","",
            "### Refinement at seed 42000, known scene and command","",
            "Each finer step retains the same controller and dish. Use",
            "the coarser step as reference. The F34f gate compares flags,",
            "signed endpoints, slider and shaft rates, slip, mean pad forces,",
            "peak seat force and first clearance. The last column flags",
            "disagreements. Sustained clearance is diagnostic only.","",
            "| Hand | From kHz | To kHz | Center mm | Δ first ms | Δ sustained ms | Disagreements |",
            "|---|---:|---:|---:|---:|---:|---|"]
    for p in pairs:
        dt=p["delta_sustained_ms"]
        text="unknown" if dt is None else f"{dt:+.3f}"
        lines.append(f"| {p['case']} | {1000/p['a_us']:g} | {1000/p['b_us']:g} | "
                     f"{p['signed_shift_mm']:.4f} | {p['delta_clear_ms']:+.3f} | {text} | {p['issues'] or '—'} |")
    lines+=["",f"{sum(p['agreement'] for p in pairs)}/8 adjacent comparisons agree.",
            "Keep the local brush change for a sensitivity control. Measure",
            "the full release until the hands withdraw. Check loaded slide",
            "play, elastic recoil and pad damping before increasing grip",
            "force or claiming that the solver predicts safe release.","",
            "Regenerate with `python -m scripts.wet_report`.","",*sources({k:g[k] for k in NEW.split()})]
    (E/"wet.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
