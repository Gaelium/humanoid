"""Measure output dynamics, including the inner coupling during release."""
from collections import Counter
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,write_table,E,COLORS,save,plt,style
from scripts.bridge_report import trial
from scripts.motor_report import rate
from scripts.series_refine import select
from scripts.series_arm import confirmed
from scripts.series_release import PICKS
from scripts.release_step import select as selected
from scripts.rack_report import fmt

INPUTS="seriesprobe seriesrate seriesstep seriesarm seriesopen openstep seriesface"
OUTPUTS=("peak_N","rms_Nm","peak_Nm","peak_W","limited_ms","deflection_mm","asymmetry_mm","curve",
         "max_mm","speed_mm_s","slider_mm_s","slider_at_s","face_mm_s","extension_mm",
         "compression_mm","face_stop_ms","face_at_s","probe_N","mean_probe_N","over_ms")
SENSE=("early_fast_mm","onset_s","onset_speed_mm_s","late_fast_mm","preload_gap_mm","button_mm",
       "full_gap_mm","probe_contacts","compress_mm","slip_mm","duration_s","grip_ratio","peak_tilt_deg")


def entry(r):
    m,c=r["metrics"],r["initial"]
    spec=c["series"]
    x=dict(id=r["id"],batch=r["batch"],case=r["case"],seed=r["seed"],mode=r["mode"],
           route=trial(r)["route"],dt=c["dt"],outcome=r["outcome"],events=" ".join(r["events"]),
           prior=" ".join(m.get("prior_flags",{})),motor_flags=" ".join(m.get("motor_flags",[])),
           plant=spec["plant"],coupling=spec["spring"],force_N_per_side=spec.get("force",31.5),
           close_mm_s=1000*spec.get("speed",.029),open_mm_s=1000*spec.get("opening",spec.get("speed",.029)),
           face_N_mm=.001*spec.get("face",0.),lip_mm=1000*c.get("cutback",0.),
           lower_bound_mm=m.get("rim",{}).get("bound_mm"))
    x.update({k:m.get(k) for k in SENSE})
    for tag in "ab":
        x.update({tag+"_"+k:m["jaw_drive"][tag].get(k) for k in OUTPUTS})
    for group,keys in (("support",("peak_pad_N","ratio_p05","ratio_min","low_ms","peak_seat_N","first_seat_ms","first_clear_ms")),
                       ("separation",("command_ms","slider_mm_s","mean_mm_s","differential_mm_s","shaft_mm_s","guide_mm_s"))):
        x.update({group+"_"+k:m.get(group,{}).get(k) for k in keys})
    return x


def maxi(rows,key):
    return max(z[key] for r in rows for z in r["metrics"]["jaw_drive"].values() if key in z)


def compare(x,y):
    a,b=x["metrics"],y["metrics"]
    assert x["initial"]|dict(dt=.00025)==y["initial"]
    delta=lambda k:abs(a[k]-b[k]) if k in a and k in b else None
    peak=lambda k:max(abs(a["jaw_drive"][tag][k]-b["jaw_drive"][tag][k]) for tag in "ab")
    flags=["events"] if x["events"]!=y["events"] else []
    data=[delta("early_fast_mm"),delta("late_fast_mm"),delta("slip_mm"),peak("speed_mm_s"),peak("slider_mm_s")]
    keys=("early","late","slip","shaft","slide")
    for k,d,tol in zip(keys,data,(.1,.1,1.,2.,2.),strict=True):
        if d is not None and d>tol:
            flags.append(k)
    return data,flags


def audit(g):
    assert confirmed()==(31.5,.015)
    assert len(g["seriesarm"])==40 and len(g["seriesface"])==18
    for i,r in zip(PICKS,g["seriesopen"][:4],strict=True):
        x=g["seriesarm"][i]
        assert x["events"]==r["events"] and x["assets_sha256"]==r["assets_sha256"]
        assert x["metrics"]=={k:v for k,v in r["metrics"].items() if k!="separation"}
    for rows in (g["seriesopen"],g["seriesface"]):
        assert all(len(r["metrics"]["separation"]["series"])==101 for r in rows)
    for r in g["seriesface"][::3]:
        assert len(r["metrics"]["support"]["release"])==251
    for i,r in zip((4,6),g["seriesface"][:2],strict=True):
        x=g["seriesopen"][i]
        assert x["assets_sha256"]==r["assets_sha256"]
        assert x["metrics"]=={k:v for k,v in r["metrics"].items() if k!="support"}


def plot(g):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.3,5.5),width_ratios=[1.,1.22])
    fig.subplots_adjust(left=.078,right=.98,wspace=.28,bottom=.226,top=.748)
    fig.text(.04,.914,"Release can be faster than the motor",weight="bold",fontsize=18)
    fig.text(.04,.841,"Left, worst of twelve staged approaches at each setting. Right, full-face release on wash 42000 with motor estimate M1.")
    rows=g["seriesprobe"][-12:]+g["seriesrate"]
    for j,f in enumerate((28.,31.5)):
        x=[r for r in rows if r["initial"]["series"].get("force",31.5)==f]
        steps=[15,21,29]
        peaks=[maxi([r for r in x if entry(r)["close_mm_s"]==v],"peak_N") for v in steps]
        a.plot(steps,peaks,c=COLORS[j],lw=1.85,marker=["o","s"][j],label=f"{f:g} N demand")
    a.axhline(36.,ls="--",color="#566b7a",lw=1.)
    a.set(xlabel="Command slew (mm/s per jaw)",ylabel="Transmitted peak per jaw (N)",xticks=steps,ylim=(30.,42.))
    a.legend(loc="upper left",frameon=False,fontsize=9)
    for k,key,color,label in ((0,3,2,"Shaft"),(0,6,1,"Left jaw"),(12,6,0,"Faster opening and more damping")):
        m=g["seriesopen"][k]["metrics"]["separation"]
        q=np.asarray(sorted([*m["series"],m["peak"]]),dtype=float)
        b.plot(q[:,0],q[:,key],lw=1.65,c=COLORS[color],label=label)
    b.axhline(0.,color="#637083",lw=.7)
    b.axhline(-40.,color="#637083",lw=1.,ls="--")
    b.set(xlim=(42,145),ylim=(-82,57),xlabel="Time after release command (ms)",ylabel="Opening velocity (mm/s)")
    b.legend(loc="upper center",ncol=2,frameon=False,fontsize=8)
    for ax in (a,b):
        ax.set_axisbelow(True)
        ax.grid(alpha=.17)
    fig.text(.04,.05,"MuJoCo at 0.50 ms. Negative velocity closes the hand. Dashed lines mark the force and closing-speed gates. Traces include peak samples.",fontsize=9)
    save(fig,"series")


def results(g):
    audit(g)
    plot(g)
    data=[entry(r) for rows in g.values() for r in rows]
    write_table(E/"series.csv",data)
    notes="""# Can the same drive tap a switch and hold a dish?

The two-stage spring distinguished first touch from full compression.
The complete motions exposed two release problems. Faster opening
helped the switch. The wet jaw speed depends strongly on integration
step. These are simulations of the packaged arms with assumed motor
control, spring properties and an assisted wash station.

![Series coupling and release velocity](figures/series.svg)

## F34a–b · probe without an early press

A single shaft drives the linked jaw slides through a spring.
The M1 and M6 estimates come from [third-party pendulum data](pendulum.md).
Use 1.07 N per finger on the upper hand, then full grip. Each
row includes both plants and six starts including two camera
commands. All twelve must pass including the other hand and
the drive limits. The first two couplings could barely move the
upper jaws against modeled breakaway friction.

| Coupling | Closing mm/s | Limit N | Seated | Passed | Max early mm | Max transmitted N | Max slider mm/s | Worst RMS N m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|""".splitlines()
    rows=g["seriesprobe"]+g["seriesrate"]
    for j in range(0,len(rows),12):
        block=rows[j:j+12]
        first=entry(block[0])
        early=max(r["metrics"]["early_fast_mm"] for r in block)
        seated=sum(r["metrics"].get("seated",False) for r in block)
        notes.append(f"| {first['coupling']} | {first['close_mm_s']:g} | {first['force_N_per_side']:g} | "
                     f"{seated}/{len(block)} | {rate(block)} | {early:.3f} | {maxi(block,'peak_N'):.2f} | "
                     f"{maxi(block,'slider_mm_s'):.2f} | {maxi(block,'rms_Nm'):.3f} |")
    coarse=select()[-1]
    fine=g["seriesstep"]
    def change(k):
        return max(abs(x["metrics"][k]-y["metrics"][k]) for x,y in zip(coarse,fine,strict=True))
    speed=max(compare(x,y)[0][3] for x,y in zip(coarse,fine,strict=True))
    notes+=["","The staged spring starts at 1.5 N/mm and rises to 30 N/mm",
            "after 1.1 mm. It seated all twelve on the first test, but",
            "the lower hand exceeded 36 N. Selecting the highest working",
            "force then speed gives 31.5 N at 15 mm/s. All twelve repeated",
            "at 0.25 ms. Maximum changes in early travel, aperture change",
            f"and shaft speed were {change('early_fast_mm'):.4f} mm, {change('compress_mm'):.4f} mm and {speed:.3f} mm/s.","",
            "## F34c · hold through the complete return","",
            "The shoe changes from full 104 mm support to a 44 mm wide",
            "working end extending 14 mm from that backing. Each row below",
            "compares the two inertia and friction estimates. M uses the",
            "privileged reference, E the delayed instrumented command and",
            "A the camera pipeline. These ten selected starts are development",
            "cases. F34 uses the floor rail, heel and switch when applicable,",
            "an assisted scrub pickup, one lower rack, and a brush insert.","",
            "| Route | Mode | Seed | Lip mm | M1 first flag | M6 first flag | Drift mm | Peak N | Slider mm/s | Late switch mm |",
            "|---|---|---:|---:|---|---|---:|---:|---:|---:|"]
    whole=g["seriesarm"]
    for i in range(0,len(whole),2):
        x,y=pair=whole[i:i+2]
        a=entry(x)
        flags=" | ".join((r["events"] or ["pass"])[0] for r in pair)
        late=max((r["metrics"]["late_fast_mm"] for r in pair if "late_fast_mm" in r["metrics"]),default=None)
        notes.append(f"| {a['route']} | {a['mode']} | {a['seed']} | {a['lip_mm']:g} | {flags} | "
                     f"{max(r['metrics']['slip_mm'] for r in pair):.2f} | {maxi(pair,'peak_N'):.2f} | "
                     f"{maxi(pair,'slider_mm_s'):.2f} | {fmt(late)} |")
    low=min(r["metrics"]["rim"]["bound_mm"] for r in whole if "rim" in r["metrics"])
    notes+=["",f"Full {rate(whole[:20])}, stepped {rate(whole[20:])}. Entries report the worse of",
            "the two plants per metric. All wet rack motions completed with",
            f"at least {low:.2f} mm certified guide separation at sampled instants.",
            "The wash failed the slider speed gate, and the late switch",
            "check failed 170 ms after commanded opening on six camera",
            "motions. Perception was not the scored cause. The most",
            "marginal full-face M6 return cleared the 1.8 mm switch",
            "threshold by less than a micrometer. This provides no useful",
            "hardware margin. Check release before scoring qualification.",""]
    release(g,notes)
    mounts(g,notes)
    notes+=["[Per-attempt results](series.csv) · [Design](../design/transmission.md) ·",
            "[Protocols](../paper/experiments.md). Run `python -m scripts.series_report`.",
            "Sources include six interrupted starts separate from completed trials.","",*sources(g)]
    (E/"series.md").write_text("\n".join(notes)+"\n")


def release(g,notes):
    notes+=["## F34d · which link moves too quickly?","",
            "Diagnostic repeats of the first four failures matched the",
            "original MJCF digest, scores and events exactly. The assembly",
            "separates into a rotating output, the two opposed slides and",
            "an independent transverse guide. The following release-window",
            "maxima can occur at different times. Differential means half",
            "the difference in signed jaw speeds, each positive on opening.",
            "Delay measures the time until the first opening effort.","",
            "| Case | Route | Seed | Motor | Damping N s/m | Open mm/s | Delay ms | Shaft mm/s | Jaw mm/s | Differential mm/s | Late mm | First flag |",
            "|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    for r in g["seriesopen"]:
        x=entry(r)
        s=r["metrics"]["separation"]
        notes.append(f"| {x['case']} | {x['route']} | {x['seed']} | {x['plant'].upper()} | "
                     f"{18 if x['coupling']=='staged' else 64} | {x['open_mm_s']:g} | {s['command_ms']:g} | "
                     f"{s['shaft_mm_s']:.2f} | {s['slider_mm_s']:.2f} | {s['differential_mm_s']:.2f} | "
                     f"{fmt(x['late_fast_mm'])} | {(r['events'] or ['pass'])[0]} |")
    p=g["seriesopen"][0]["metrics"]["separation"]["peak"]
    notes+=["",f"At {p[0]:.1f} ms on the first wash release, the shaft opened",
            f"at {p[3]:.2f} mm/s while the jaws **closed** at {abs(p[6]):.2f} and",
            f"{abs(p[7]):.2f} mm/s. The spring was still exerting {abs(p[8]):.2f} N",
            "inward at the start of that step. The direction excludes a",
            "simple explanation by the commanded shaft speed alone. Adding",
            "damping and increasing opening speed passed the two vacuum",
            "returns but left both wash releases above the speed limit.","",
            "### F34d refinement","",
            "Absolute changes, 0.50 to 0.25 ms. Within tolerance requires",
            "unchanged events and at most 0.1 mm change on switches, 1 mm on",
            "slip and 2 mm/s on each speed. Agreement can retain a failure.","",
            "| Original | Repeat | Finer result | Early mm | Late mm | Slip mm | Shaft mm/s | Slider mm/s | Outside tolerance |",
            "|---:|---:|---|---:|---:|---:|---:|---:|---|"]
    for a,b in zip(selected(),g["openstep"],strict=True):
        data,flags=compare(a,b)
        notes.append(f"| {a['case']} | {b['case']} | {b['outcome']} | "+" | ".join(fmt(x) for x in data)+
                     " | "+(", ".join(flags) or "none")+" |")
    notes+=["","At the finer step all four wash releases met speed limits.",
            "The failed returns on the slower vacuum setting still failed.",
            "A nominal 25 ms delay consumed part of the 170 ms budget on",
            "these camera commands. The wet speed limit is a numerical",
            "sensitivity question pending finer checks.",""]


def mounts(g,notes):
    notes+=["## F34e · allow the contact shoe to compress","",
            "Keep 65 g in the pad and 44 g in the carrier. At 0.50 ms",
            "and a 21 mm/s opening demand, adding 40 or 80 N/mm axial",
            "compliance lets the working face move faster than the rack.",
            "The speed check applies to both. A dash indicates an absent",
            "sensor or an inapplicable measurement.","",
            "| Case | Route | Seed | Lip mm | Mount N/mm | Compression mm | Back mm/s | Face mm/s | Late mm | Grip p05 | Flags |",
            "|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
    for r in g["seriesface"]:
        x=entry(r)
        notes.append(f"| {x['case']} | {x['route']} | {x['seed']} | {x['lip_mm']:g} | {x['face_N_mm']:g} | "
                     +" | ".join(fmt(x[k]) for k in ("b_compression_mm","b_slider_mm_s","b_face_mm_s",
                                                        "late_fast_mm","support_ratio_p05"))+
                     " | "+(", ".join(r["events"]) or "pass")+" |")
    loads=[r["metrics"]["support"] for r in g["seriesface"][::3]]
    notes+=["","The speeds in this table are on the upper hand, relative",
            "to the sled. The lower hand remains subject to all gates.",
            f"The lowest 5th percentile static grip proxy was {min(z['ratio_p05'] for z in loads):.2f}",
            "times the plate weight. This uses pad normal reactions at",
            "200 Hz during the unsupported wash and rinse. It omits",
            "moments, acceleration and brush drag. The older grip_ratio",
            "field in the CSV uses nominal capacity and cannot substitute",
            "for measured force. Keep rigid backing for the numerical",
            "investigation. Test the actual pad compliance on the bench.",""]


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        style()
        results(groups(INPUTS))
