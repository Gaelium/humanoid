"""F34k Reproduce signed plate endpoints and compare whole-motion wash releases."""
from collections import Counter
import numpy as np

from robot.endcheck import fingerprint
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources

SOURCES="seriesface washrelease contactstep contactlib"
NEW="endclassic endlib libstep"
INPUTS=SOURCES+" "+NEW
LABELS=("3.3.7 default","3.3.7 1 nm","4.1.0 default","4.1.0 1 nm")
SLIDES=("Full M1","Full M6","Step M1","Step M6")
TIMES=(250.,125.,62.5)


def solver(r):
    version="4.1.0" if "4.1.0" in r["environment"] else "3.3.7"
    method={"original":"default","tight":"1 nm","strict":"10 pm"}[r["initial"].get("narrowphase","original")]
    return version+" "+method


def scenario(r):
    c=r["initial"]
    return 2*int(c.get("cutback")==.014)+int(c["series"]["plant"]=="m6")


def unsigned_input(r):
    return {k:v for k,v in r["initial"].items() if k not in
            ("dt","narrowphase","depth_check","check_brush","signed_center","release_speed")}


def entry(source,record):
    """A rerun adds a coordinate only when the entire earlier score matches."""
    r=source
    m=r["metrics"]
    s=record["metrics"]
    original=r["id"]==record["id"]
    if not original:
        c=record["initial"]
        assert r["id"]==c["repeat_of"] and c["scenario"]==r["initial"]
        assert c["original_sha256"]==fingerprint(r)
    usable=original or (s["matched"] and s["measured_sha256"]==fingerprint(r)
                        and r["assets_sha256"]==record["assets_sha256"] and r["events"]==record["events"])
    pos=s["signed_mm"] if usable else [None]*3
    if usable:
        np.testing.assert_allclose(abs(np.array(pos)),m["final_mm"],atol=1.e-6,rtol=0.)
    j=m["jaw_drive"]["b"]
    p=m["support"]
    h=m["separation"]
    w=m.get("window")
    assert len(p["release"])==251
    sign=h["peak"]
    return dict(id=record["id"],source_id=r["id"],verified=usable,original=original,outcome=r["outcome"],
                events=" ".join(r["events"]),solver=solver(r),dt_us=r["initial"]["dt"]*1.e6,
                case=SLIDES[scenario(r)],slip_mm=m["slip_mm"],peak_pad_N=p["peak_pad_N"],
                peak_seat_N=p["peak_seat_N"],p05=p["ratio_p05"],mean_left_N=p["pad_mean_N"][0],
                mean_right_N=p["pad_mean_N"][1],clear_ms=p["first_clear_ms"],first_seat_ms=p["first_seat_ms"],
                shaft_mm_s=j["speed_mm_s"],slider_mm_s=j["slider_mm_s"],slider_at_s=j["slider_at_s"],
                release_peak_ms=sign[0],release_left_mm_s=sign[6],release_right_mm_s=sign[7],
                mean_speed_mm_s=h["mean_mm_s"],relative_mm_s=h["differential_mm_s"],
                release_left_mm=sign[4],release_right_mm=sign[5],
                open1=max(w["open_mm_s"][0]) if w else None,open5=max(w["open_mm_s"][1]) if w else None,
                close1=max(w["close_mm_s"][0]) if w else None,close5=max(w["close_mm_s"][1]) if w else None,
                pressure_peak_N=max(m["brush_peak_N"]),start_s=m["jaw_schedule"]["wash"]["open_s"],
                end_s=s["signed_s"],x=pos[0],y=pos[1],z=pos[2])


def pair(a,b,kind):
    """Use the first row as reference for relative tolerances."""
    assert a["case"]==b["case"]
    err=[]
    if set(a["events"].split())!=set(b["events"].split()):
        err.append("gates")
    if not (a["verified"] and b["verified"]):
        err.append("unresolved")
        shift=None
    else:
        shift=float(np.linalg.norm([a[k]-b[k] for k in ("x","y","z")]))
        if shift>1.:
            err.append("endpoint")
    changes={}
    for k,limit,key in (("slider_mm_s",2.,"slide"),("shaft_mm_s",2.,"shaft"),
                        ("slip_mm",1.,"slip"),("mean_left_N",None,"left"),("mean_right_N",None,"right"),
                        ("peak_seat_N",None,"seat"),("clear_ms",5.,"clear")):
        tol=max(1.,.2*abs(a[k])) if limit is None else limit
        delta=None if a[k] is None or b[k] is None else b[k]-a[k]
        if delta is None or abs(delta)>tol+1.e-9:
            err.append(key)
        changes["delta_"+k]=delta
    return dict(first=a["id"],second=b["id"],comparison=kind,case=a["case"],a_solver=a["solver"],
                b_solver=b["solver"],a_us=a["dt_us"],b_us=b["dt_us"],both_pass=not(a["events"] or b["events"]),
                agreement=not err,issues=" ".join(err),signed_shift_mm=shift,**changes)


def collect(g):
    old={r["id"]:r for name in SOURCES.split() for r in g[name]}
    assert [len(g[n]) for n in INPUTS.split()]==[18,12,16,8,30,8,16]
    refs=[g["seriesface"][i] for i in (0,3)]+g["washrelease"]+g["contactstep"]+g["contactlib"]
    repeats=g["endclassic"]+g["endlib"]
    assert [r["id"] for r in refs]==[r["initial"]["repeat_of"] for r in repeats]
    rs=refs+g["libstep"]
    rows=[entry(a,b) for a,b in zip(rs,repeats+g["libstep"],strict=True)]
    assert all(unsigned_input(r)==unsigned_input(g["washrelease"][scenario(r)]) for r in rs)
    assert len(old)==54
    table={(x["solver"],x["dt_us"],SLIDES.index(x["case"])):x for x in rows}
    assert len(table)==len(rows)
    pairs=[]
    for i in range(4):
        if i in (0,2):
            pairs.append(pair(table[LABELS[0],500.,i],table[LABELS[0],250.,i],"early"))
        for key in LABELS:
            for a,b in zip(TIMES,TIMES[1:]):
                pairs.append(pair(table[key,a,i],table[key,b,i],"step"))
        for dt in TIMES:
            for u,v in ((0,1),(2,3),(0,2),(1,3)):
                pairs.append(pair(table[LABELS[u],dt,i],table[LABELS[v],dt,i],
                                  "stack" if v-u==2 else "tolerance"))
        pairs.append(pair(table[LABELS[1],250.,i],table["3.3.7 10 pm",250.,i],"strict"))
    assert len(pairs)==86
    return rows,table,pairs


def plot(g):
    _,table,pairs=collect(g)
    fig,(a,b,d)=plt.subplots(1,3,figsize=(13.6,5.8),width_ratios=[1.,.85,1.16])
    fig.subplots_adjust(left=.067,right=.967,bottom=.24,top=.77,wspace=.36)
    fig.text(.04,.915,"The dish can land correctly while contact timing changes",weight="bold",fontsize=17)
    fig.text(.04,.85,"Identical wash approach   /   M1 drive   /   14 mm shoulder   /   signed tray coordinates recovered from paired replays")
    for k,color,marker in zip(LABELS,COLORS[:4],("o","s","^","D"),strict=True):
        rows=[table[k,t,2] for t in TIMES]
        for ax,name in ((a,"slider_mm_s"),(b,"slip_mm")):
            ax.plot(range(3),[r[name] for r in rows],color=color,marker=marker,markersize=5,lw=1.7,
                    label=k,markerfacecolor="white" if k.endswith("1 nm") else color)
    for ax,title,lab,threshold in ((a,"Peak slider speed","Speed (mm/s)",40.),(b,"Rim slip","Motion (mm)",10.)):
        ax.axhline(threshold,ls="--",color="#8b3844",lw=1.)
        ax.set(title=title,ylabel=lab,xlabel="Integration (kHz)",xlim=(-.2,2.2))
        ax.set_xticks([0,1,2],["4","8","16"])
    a.set_ylim(0,137)
    b.set_ylim(0,11)
    a.legend(frameon=False,fontsize=8,loc="upper right")
    d.axvspan(0.,5.,color="#e5f3ed")
    d.axvline(5.,color="#426a60",ls="--",lw=1.)
    for i,k in enumerate(LABELS):
        x=[p for p in pairs if p["comparison"]=="step" and p["a_solver"]==k]
        for j,p in enumerate(x):
            d.plot(abs(p["delta_clear_ms"]),i+.14*(j%2*2-1),("o","s")[j%2],
                   mfc=COLORS[i] if p["agreement"] else "white",mec=COLORS[i],ms=5,mew=1.3)
    d.set(title="Change in first clear time",xlabel="Absolute difference (ms)",xlim=(-.6,17.5),ylim=(3.65,-.65))
    d.set_yticks(range(4),LABELS,fontsize=9)
    d.text(5.4,-.42,"5 ms limit",fontsize=8,color="#426a60")
    fig.text(.04,.07,"Right panel   •   Both faces and both motor models. Circles compare 4 with 8 kHz. Squares compare 8 with 16 kHz. Filled marks agree on all metrics.",fontsize=9.5)
    save(fig,"wash")


def fraction(items,positive):
    return f"{sum(bool(positive(i)) for i in items)}/{len(items)}"


def group_counts(pairs,kind):
    rows=[r for r in pairs if r["comparison"]==kind]
    combinations=list(dict.fromkeys((r["a_solver"],r["b_solver"],r["a_us"],r["b_us"]) for r in rows))
    for first,second,ta,tb in combinations:
        v=[p for p in rows if (p["a_solver"],p["b_solver"],p["a_us"],p["b_us"])==(first,second,ta,tb)]
        label=first if first==second else first+" → "+second
        t=f"{ta:g} → {tb:g}" if ta!=tb else f"{ta:g}"
        flags=Counter(k for p in v for k in p["issues"].split())
        problems=", ".join(f"{k} ×{count}" for k,count in sorted(flags.items())) or "—"
        yield (f"| {label} | {t} | {fraction(v,lambda x:x['both_pass'])} | "
               f"{fraction(v,lambda x:x['agreement'])} | {max(p['signed_shift_mm'] for p in v):.3f} | "
               f"{max(abs(p['delta_clear_ms']) for p in v):.2f} | {problems} |")


def report(g):
    rows,table,pairs=collect(g)
    assert all(x["verified"] for x in rows),"At least one unresolved coordinate"
    write_table(E/"wash.csv",rows)
    write_table(E/"wash_pairs.csv",pairs)
    plot(g)
    steps=[p for p in pairs if p["comparison"]=="step"]
    old=[p for p in steps if p["a_solver"].startswith("3.")]
    new=[p for p in steps if p["a_solver"].startswith("4.")]
    tol=[p for p in pairs if p["comparison"]=="tolerance" and p["a_solver"].startswith("4.")]
    info=["# Does the plate release converge?","",
        "[54 signed trials](wash.csv) · [86 paired differences](wash_pairs.csv) · [Contact checks](contact.md)","",
        "![Speed, slip and release times](figures/wash.svg)","",
        "## F34f, i and k · replay guard","",
        "All 38 diagnostic repeats reproduced the original model digest,",
        "measurements, flags, event times, interventions and score after",
        "removing the extra coordinate reading. An earlier failure keeps",
        "its original outcome. Sixteen additional fine steps recorded signed",
        "positions directly. Each comparison uses the Euclidean distance",
        "between the signed center errors. Inputs match exactly except for",
        "the declared solver settings, recorder paths and step. All tests",
        "used the CPU in the two locked environments.","",
        f"The 4.1.0 CPU trials passed {sum(not r['events'] for r in rows if r['solver'].startswith('4.'))}/24",
        "task screens in the selected four physical contexts with two",
        "tolerances and three steps. Between successive steps, agreement",
        f"was {fraction(new,lambda x:x['agreement'])} on 4.1.0 and {fraction(old,lambda x:x['agreement'])} on 3.3.7.",
        "At fixed step the newer library agreed across contact tolerances",
        f"in {fraction(tol,lambda x:x['agreement'])} comparisons. These reuse the same starts.",
        "There is no independent reliability denominator here.","",
        "A clock change can alter the moment both pad reactions drop",
        "below 0.05 N even with nearly equal signed final positions.",
        "The first clear sample can precede renewed contact. Keep the 5 ms",
        "gate. F37c records the last contiguous cleared interval separately.",
        "Use the registered 40 mm/s instantaneous speed gate. Secants cannot",
        "waive a brief overrun.","",
        "## Paired checks","",
        "Both pass counts attempts with no events in either motion. Agreement",
        "also requires identical event sets, at most 2 mm/s change at slider",
        "and shaft, 1 mm slip and signed center differences, 5 ms change",
        "to first clear and 20% or 1 N, whichever is larger, for either",
        "mean pad load and the peak tray reaction. Relative bounds use the",
        "first run. Identical failures may agree. Flags can overlap.",""]
    for title,kinds in [("Change the step",("early","step")),("Change tolerance",("tolerance","strict")),
                        ("Change CPU stack",("stack",))]:
        info+=["### "+title,"",
            "| CPU and setting | Step µs | Both pass | Agree | Max center Δ mm | Max clear Δ ms | Disagreements |",
            "|---|---:|---:|---:|---:|---:|---|"]
        for kind in kinds:
            info.extend(group_counts(pairs,kind))
        info+=[""]
    info+=["## Complete release paths","",
        "Full and step use a 104 mm working width, with a 44 mm end",
        "section projecting 14 mm on the stepped hand. Positive speed",
        "opens each jaw. The slide columns are the signed values at the",
        "largest instantaneous speed in the separation trace. Seat is peak",
        "tray reaction. The source ID holds the",
        "1 ms position and force trace. Its signed endpoint partner is",
        "identified by the first column of the CSV. Time to first clear",
        "is relative to the command. The tray was already supporting the",
        "plate at the beginning of the observed release window.","",
        "| Source ID | Solver | Step µs | Hand | Left mm/s | Right mm/s | Slip mm | Seat N | Clear ms | Events |",
        "|---|---|---:|---|---:|---:|---:|---:|---:|---|"]
    for x in rows:
        info.append(f"| {x['source_id']} | {x['solver']} | {x['dt_us']:g} | {x['case']} | "
                    f"{x['release_left_mm_s']:.2f} | {x['release_right_mm_s']:.2f} | {x['slip_mm']:.2f} | "
                    f"{x['peak_seat_N']:.2f} | {x['clear_ms']:.3f} | {x['events'] or 'pass'} |")
    info+=["","The 3.3.7 default 0.25 ms M1 stepped release is the",
        "[reconstructed impossible contact](contact.md). Differences",
        "from this run are shown for completeness and cannot set",
        "hardware loads. The full jaw speed, timing, pressure, clearance",
        "and relative motion results are in the CSV, including 1 and 5 ms",
        "opening and closing maxima where recorded. Original rows without",
        "the window observer have empty secant columns.","",
        "## Record inventory","",
        "The two reused 0.5 ms results are seriesface 0 and 3.",
        "The source table below counts the three new batches only.",
        "For the prior runs use [series](series.md) and [contact](contact.md).",
        "Rebuild with `python -m scripts.wash_report`.","",
        *sources({n:g[n] for n in NEW.split()})]
    (E/"wash.md").write_text("\n".join(info)+"\n")


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        style()
        report(groups(INPUTS))
