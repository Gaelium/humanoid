"""F37h. Differentiate a brief low reading, force clearance and actual geometry."""
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.withdraw_trials import STARTS,choose,screening,hardware,controls,refine
from scripts.wash_report import SLIDES,scenario,pair

INPUTS="reachsink letgo letgostep"
FLAGS={"withdraw_load","load_dwell","withdraw_margin"}
HANDS=("Rigid 18","Rigid 64","Spring 18","Spring 64")


def entry(r,prior):
    m=r["metrics"]
    c=r["initial"]
    i=c["matched_case"]
    j=m["jaw_drive"]["b"]
    p=m["support"]
    w=m["withdrawal"]
    index=hardware(c)
    assert "4.1.0" in r["environment"] and min(m["rail_calls"])>0 and c["rail_only"]
    assert w["first_ms"]==p["first_clear_ms"]==m["recontact"]["first_ms"]
    assert w["samples"]==round((w["last_sample_ms"]+50.)*.001/c["dt"])+1
    assert abs(w["withdraw_ms"]-2360.)<1.e-5
    assert (w["withdraw_peak_N"]>=.05)==("withdraw_load" in r["events"])
    assert (w["quiet20_ms"] is None)==("load_dwell" in r["events"])
    if not index:
        assert prior["assets_sha256"]==r["assets_sha256"]
        assert c==dict(prior["initial"],withdrawal=True)
        assert {k:v for k,v in m.items() if k!="withdrawal"}==prior["metrics"]
        assert [k for k in r["events"] if k not in FLAGS]==prior["events"]
        assert {k:v for k,v in r["event_s"].items() if k not in FLAGS}==prior["event_s"]
        assert all(prior[k]==r[k] for k in ("interventions","retries","seed","mode"))
    np.testing.assert_allclose(np.abs(m["signed_mm"]),m["final_mm"],atol=1.e-6,rtol=0.)
    return dict(id=r["id"],source=prior["id"],solver="4.1.0 rail only",case=SLIDES[scenario(r)],
                matched_case=i,seed=r["seed"],mode=r["mode"],hand=HANDS[index],dt_us=c["dt"]*1e6,
                damping_Ns_m=64 if index%2 else 18,shoe_N_mm=c["series"].get("face",0.)/1000 or None,
                verified=True,passed=r["outcome"]=="pass",withdraw_pass=not FLAGS.intersection(r["events"]),
                events=" ".join(r["events"]),duration_s=m["duration_s"],shaft_mm_s=j["speed_mm_s"],
                slider_mm_s=j["slider_mm_s"],face_mm_s=j.get("face_mm_s",j["slider_mm_s"]),
                face_at_s=j.get("face_at_s",j["slider_at_s"]),compression_mm=j.get("compression_mm"),
                mean_left_N=p["pad_mean_N"][0],mean_right_N=p["pad_mean_N"][1],peak_seat_N=p["peak_seat_N"],
                slip_mm=m["slip_mm"],p05=p["ratio_p05"],x=m["signed_mm"][0],y=m["signed_mm"][1],z=m["signed_mm"][2],
                clear_ms=w["first_ms"],quiet5_ms=w["quiet5_ms"],quiet20_ms=w["quiet20_ms"],sustained_ms=w["clear_ms"],
                clearance_ms=w["clearance_ms"],permanent_gap_ms=w["continuous_gap_ms"],returns=w["returns"],
                later_peak_N=w["maximum_N"],later_impulse_Ns=w["later_impulse_Ns"],loaded_ms=w["loaded_ms"],
                withdraw_ms=w["withdraw_ms"],withdraw_peak_N=w["withdraw_peak_N"],withdraw_min_mm=w["withdraw_min_mm"],
                end_ms=w["last_sample_ms"],samples=w["samples"],wall_s=r["wall_s"])


def compare(a,b):
    z=pair(a,b,"step")
    assert a["hand"]==b["hand"] and a["matched_case"]==b["matched_case"]
    issues=z["issues"].split()
    z.update(matched_case=a["matched_case"],original_agreement=z["agreement"])
    for key,limit,label in (("sustained_ms",5.,"sustained"),("later_peak_N",max(1.,.2*a["later_peak_N"]),"return")):
        delta=None if None in (a[key],b[key]) else b[key]-a[key]
        z["delta_"+key]=delta
        if delta is None or abs(delta)>limit+1.e-9:
            issues.append(label)
    z.update(issues=" ".join(issues),agreement=not issues)
    z["delta_impulse_Ns"]=b["later_impulse_Ns"]-a["later_impulse_Ns"]
    z["delta_gap_ms"]=b["clearance_ms"]-a["clearance_ms"] if None not in (a["clearance_ms"],b["clearance_ms"]) else None
    return z


def primary(g):
    prior={r["initial"]["matched_case"]:r for r in g["reachsink"]}
    assert [r["initial"] for r in g["letgo"]]==list(controls())
    return [entry(r,prior[r["initial"]["matched_case"]]) for r in g["letgo"]]


def results(g):
    rows=primary(g)
    prior={r["initial"]["matched_case"]:r for r in g["reachsink"]}
    assert [r["initial"] for r in g["letgostep"]]==list(refine(g["letgo"]))
    more=[entry(r,prior[r["initial"]["matched_case"]]) for r in g["letgostep"]]
    hand=HANDS[choose(screening(g["letgo"]))]
    index={(r["matched_case"],r["dt_us"]):r for r in rows+more if r["hand"]==hand}
    assert len(index)==18
    pairs=[compare(index[r["matched_case"],2*r["dt_us"]],r) for r in more]
    return rows+more,pairs


def plot(g):
    rows=primary(g)
    fig,axes=plt.subplots(2,2,figsize=(12.4,8.))
    fig.subplots_adjust(left=.088,right=.97,bottom=.173,top=.807,hspace=.47,wspace=.265)
    fig.suptitle("A softer plate grip moves faster on release",weight="bold",size=18,x=.037,y=.96,ha="left")
    fig.text(.04,.89,"Assisted sink wash    /    4 kHz simulation    /    155 mm hands    /    Eight matched motions per design")
    fields=(("later_peak_N","Peak after first unload","Force (N)"),("later_impulse_Ns","Later load integrated over time","Impulse (N s)"),
            ("clearance_ms","Time to a sustained 2 mm gap","Time after opening (ms)"),("face_mm_s","Fastest moving pad","Speed (mm/s)"))
    for ax,(key,title,y) in zip(axes.ravel(),fields,strict=True):
        for j,trial in enumerate(STARTS):
            z=[r for r in rows if r["matched_case"]==trial]
            assert [r["hand"] for r in z]==list(HANDS)
            x=np.arange(4)+.055*(j-3.5)
            c=COLORS[2 if j>=4 else 0]
            marker="o" if j%4<2 else "s"
            for k,r in enumerate(z):
                ax.plot(x[k],r[key],marker,mfc=c if j%2==0 else "white",mec=c,ms=5,mew=1.2)
                if not r["passed"]:
                    ax.plot(x[k],r[key],"x",c=COLORS[1],ms=10,mew=1.35)
        ax.set(title=title,ylabel=y,xticks=np.arange(4),xticklabels=HANDS,xlim=(-.47,3.47))
        if key=="face_mm_s":
            ax.axhline(40.,c=COLORS[1],lw=1.,ls="--")
    fig.text(.039,.088,"Green   M, seed 42000",color=COLORS[0],weight="bold",fontsize=9.2)
    fig.text(.225,.088,"Purple   E, seed 42001",color=COLORS[2],weight="bold",fontsize=9.2)
    fig.text(.42,.088,"Circle   Full     /     Square   Step     /     Filled   M1     /     Open   M6     /     Cross   Failure",fontsize=9.2)
    fig.text(.039,.042,"Rigid or 80 N/mm shoe. Numbers give spring damping in N s/m. Each mark is a whole motion. A face above the 40 mm/s line fails.",fontsize=9.2)
    save(fig,"withdraw")


def report(g):
    rows,pairs=results(g)
    write_table(E/"withdraw.csv",rows)
    write_table(E/"withdraw_pairs.csv",pairs)
    plot(g)
    core=rows[:32]
    table=screening(g["letgo"])
    chosen=HANDS[choose(table)]
    def subset(label):
        return [r for r in core if r["hand"]==label]
    def val(z,key,f=max):
        return f(r[key] for r in z)
    def count(z,key="passed"):
        return f"{sum(r[key] for r in z)}/{len(z)}"
    failed=[r for r in core if not r["passed"]]
    assert all(r["events"]=="face_speed" for r in failed)
    def over(r):
        m=g["letgo"][next(i for i,d in enumerate(core) if d==r)]["metrics"]
        return 1000*(r["face_at_s"]-m["jaw_schedule"]["wash"]["open_s"])
    old=subset(HANDS[0])
    new=subset(chosen)
    peak=max(new,key=lambda r:r["later_peak_N"])
    later=[r for r in rows if r["matched_case"]==peak["matched_case"] and r["hand"]==chosen]
    lines=["# Plate release and retreat","",
        "![Recontact, clearance and pad speed](figures/withdraw.svg)","",
        "## F37h · the pad can move faster than the finger","",
        "The same eight assisted sink motions each use four passive",
        "configurations. Two jaw profiles and two motor fits are crossed",
        "with two starts. Mode M uses a reference on 42000. E uses",
        "delayed commands and sensing on 42001. Mode and seed are",
        "confounded. No unassisted sink claim follows. Each of the eight",
        "unchanged repeats exactly reproduces the F37g XML digest,",
        "previous measurements, events and times. The first 250 ms",
        "of contact history were also checked independently during each",
        "motion against the original observer, including 50 ms before",
        "the open command. The CPU solver is MuJoCo 4.1.0 with",
        "[single-contact brush rails](wet.md).","",
        "Solid and spring-supported shoe bodies each carry the same",
        "65 g allocation. The movable shoe sits on an 80 N/mm stage.",
        "The numbers refer to the 18 or 64 N s/m per-side damping of",
        "the staged shaft coupling. The table shows worst samples",
        "across the eight matched starts for each configuration.","",
        "| Pads and damping | Pass | Returns N | Later N s | Slip mm | Slider mm/s | Face mm/s |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for h in table:
        lines.append(f"| {HANDS[h['index']]} | {h['passed']}/8 | {h['peak']:.3f} | {h['impulse']:.6f} | "
                     f"{h['slip']:.3f} | {h['slide']:.2f} | {h['face']:.2f} |")
    lines+=["",f"All {len(failed)} failures occurred on the moving shoe. It reached",
        f"{val(failed,'face_mm_s'):.2f} mm/s despite the slider staying below 40 mm/s.",
        f"The peak occurred {min(map(over,failed)):.2f}–{max(map(over,failed)):.2f} ms after the opening",
        "command. The damped movable face reduced later force most",
        "at this step but failed the speed and peak-slip change rules.",
        f"The registered selection is {chosen}. Its maximum later",
        f"impulse fell {100*(1-val(new,'later_impulse_Ns')/val(old,'later_impulse_Ns')):.1f}%",
        f"and maximum peak fell {100*(1-val(new,'later_peak_N')/val(old,'later_peak_N')):.1f}%.",
        f"The peak increased in {sum(a['later_peak_N']<b['later_peak_N'] for a,b in zip(old,new))}/8 individual pairs.",
        "The ranking applies at 4 kHz. These transient loads have not",
        "been verified on a physical plate.","",
        "## Separate unload from clearance","",
        "The first low reading requires both pads below 0.05 N. A",
        "subsequent return counts the larger pad force at each later",
        "loaded sample. Its integral is a force impulse. No stiffness,",
        "damage, net external force or impact energy can be inferred.",
        "Quiet 5 and 20 are the first windows lasting that many ms.",
        "Sustained means the load stays below threshold to the end of",
        "retreat. The 2 mm gap uses opposite-side projections of all",
        "pad, strip and nose shapes along the moving plate axis.",
        "A negative bound alone cannot demonstrate a collision.","",
        "| Pads | Withdrawal | Max returns | First ms | Quiet 5 ms | Quiet 20 ms | Sustained ms | 2 mm by ms | Min later gap mm |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for h in HANDS:
        z=subset(h)
        vals=" | ".join(f"{val(z,k):.2f}" for k in ("clear_ms","quiet5_ms","quiet20_ms","sustained_ms","clearance_ms"))
        lines.append(f"| {h} | {count(z,'withdraw_pass')} | {val(z,'returns')} | {vals} | {val(z,'withdraw_min_mm',min):.3f} |")
    lines+=["","Each timing column is its own maximum. Withdrawal began",
        f"{val(rows,'withdraw_ms'):.0f} ms after opening. Across all 42 trials the peak",
        f"load during withdrawal was {val(rows,'withdraw_peak_N'):.4f} N. The final",
        f"interval of at least 2 mm gap began by {val(rows,'permanent_gap_ms'):.2f} ms.",
        "This result uses the long stationary dwell. Cutting that",
        "dwell requires a new test.","",
        "## Repeat the selected setup at finer steps","",
        f"[All 42 attempts](withdraw.csv) · [Ten paired differences](withdraw_pairs.csv)","",
        f"At 8 and 16 kHz the chosen configuration passed {count(rows[32:])}.",
        f"The earlier F34f comparisons agreed {count(pairs,'original_agreement')}. Adding",
        "5 ms on uninterrupted unloading and the larger of 1 N or",
        f"20% on peak return force gives {count(pairs,'agreement')} agreements.",
        f"Signed endpoint error changes by up to {val(pairs,'signed_shift_mm'):.4f} mm.",
        "Case "+str(peak["matched_case"])+" has later peak loads of "+
        ", ".join(f"{r['later_peak_N']:.3f}" for r in later)+" N",
        "at 4, 8 and 16 kHz. The movement screen and load estimation",
        "have different precision requirements. Keep the rigid backing",
        "for development. Compare joint load, release velocity and",
        "support force on a retained test disc before buying dampers.","",
        "| Matched case | Step µs | First clear Δ ms | Sustained Δ ms | Peak Δ N | Agreement issues |",
        "|---|---|---:|---:|---:|---|"]
    for r in pairs:
        lines.append(f"| {r['matched_case']} | {r['a_us']:g} → {r['b_us']:g} | {r['delta_clear_ms']:.3f} | "
            f"{r['delta_sustained_ms']:.3f} | {r['delta_later_peak_N']:.3f} | {r['issues'] or 'agree'} |")
    lines+=["","Rebuild with `python -m scripts.withdraw_report`.","",
            *sources({n:g[n] for n in ("letgo","letgostep")})]
    (E/"withdraw.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
