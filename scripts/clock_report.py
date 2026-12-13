"""F38k. Cross wrist feedback and jaw delays around a slipping wet rim."""
import numpy as np

from robot.storage import Budget
from scripts import serial_report
from scripts.creep_report import inspect
from scripts.drive_sample import traffic,reading
from scripts.cloth_report import E,groups,plt,save,style,write_table,sources,COLORS
from scripts.rim_clocks import cases,CLOCKS,PICKS
from scripts.wire_trials import clean,modify

INPUTS=serial_report.INPUTS+" rimdrift rimclocks"
TAGS=("No delay","Wrist","Jaw pair","Both")


def results(g):
    coarse,fine=serial_report.sets(g)
    native={r["initial"]["matched_case"]:r for r in g["driverack"]}
    sequence=g["rimclocks"]
    assert [r["initial"] for r in sequence]==list(cases())
    matches=[]
    for r in sequence:
        c,m=r["initial"],r["metrics"]
        i=c["matched_case"]
        k=round(.001/c["dt"])
        links=[]
        motion={a:b for a,b in m.items() if a!="creep"}
        tag=c["wrist_clock"]["wire"]
        if tag=="three":
            old=(coarse if k==4 else fine)[i]
            assert old["initial"]=={a:b for a,b in c.items() if a!="carry_ratio"}
            assert old["metrics"]==motion
            links.append(old)
        if tag=="loop":
            if k==4:
                old=native[i]
                assert dict(modify(old["initial"],"loop"),carry_ratio=8)==c
                assert clean(motion)==old["metrics"]
                links.append(old)
            for old in g["rimdrift"]:
                if modify(old["initial"],"loop")==c:
                    assert clean(m)==old["metrics"]
                    links.append(old)
        for old in links:
            assert all(old[v]==r[v] for v in ("outcome","events","assets_sha256"))
        a=reading(r)
        a.update(traffic(r))
        a.update(inspect(r))
        a.update(index=i,rate_khz=k,controls=" ".join(p["id"] for p in links))
        matches.append(a)
    assert sum(len(r["controls"].split()) for r in matches)==8
    assert all(u["index"]==i and u["rate_khz"]==k and u["schedule"]==s
               for k in (4,8) for s in CLOCKS for i in PICKS
               for u in (matches[(k//4-1)*8+2*CLOCKS.index(s)+PICKS.index(i)],))
    interactions=[]
    for i in PICKS:
        for k in (4,8):
            z=[r for r in matches if r["index"]==i and r["rate_khz"]==k]
            assert [u["schedule"] for u in z]==list(CLOCKS)
            baseline,wrist,jaw,both=z
            a,b,c,d=[r["slip_mm"] for r in z]
            interactions.append(dict(index=i,rate_khz=k,task=baseline["task"],ids=" ".join(r["id"] for r in z),
                                     no_delay=a,wrist=b,jaw_pair=c,both=d,wrist_delta=b-a,jaw_delta=c-a,
                                     both_delta=d-a,interaction_mm=d-b-c+a))
    return matches,interactions


def plot(g):
    rows,terms=results(g)
    fig,axes=plt.subplots(2,2,figsize=(11.8,7.6))
    fig.subplots_adjust(left=.085,right=.902,top=.82,bottom=.10,hspace=.55,wspace=.45)
    fig.text(.04,.949,"A small timing change alters the wet grip",fontsize=17.,weight="bold")
    fig.text(.04,.897,"MuJoCo simulation    /    220 mm plate    /    M6 drive",
             color="#455d6b",fontsize=10.)
    for j,(a,t) in enumerate(zip(axes.flat,terms,strict=True)):
        a.set_ylim(-.5,12.7)
        a.set_xlim(-.38,1.38)
        a.axhspan(-.5,8.,color="#eaf5f1")
        a.axhline(10.,ls="--",color="#ac4621",lw=.95)
        lines=(("no_delay","jaw_pair"),("wrist","both"))
        for k,keys in enumerate(lines):
            x=np.array([0,1])+.07*(k-.5)
            y=[t[z] for z in keys]
            a.plot(x,y,"o-",lw=1.7,ms=6.4,label=("Wrist immediate","Wrist delayed")[k],color=COLORS[k])
            for h,(u,v) in enumerate(zip(x,y,strict=True)):
                offset=-11 if abs(v-10.)<.55 else -3
                if abs(v-t[lines[1-k][h]])<1.3:
                    offset=5 if k else -11
                a.annotate(f"{v:.2f}",(u,v),textcoords="offset points",
                           xytext=(-7 if h==0 else 7,offset),
                           ha="right" if h==0 else "left",fontsize=8.6,color=COLORS[k])
        a.set_xticks([0,1],["Jaw immediate","Jaw delayed"])
        a.set_ylabel("Peak drift (mm)")
        a.set_title(f'{chr(65+j)}    {t["task"]} {t["index"]}     /     {t["rate_khz"]} kHz',loc="left")
    axes[0,0].legend(loc="upper center",bbox_to_anchor=(2.28,1.37),ncol=2,fontsize=9,frameon=False)
    fig.text(.09,.024,"Shading up to 8 mm shows the development target. Dashed line at 10 mm is the trial limit.",fontsize=9.)
    save(fig,"clock")

def report(g):
    rows,terms=results(g)
    successful=[s for s in CLOCKS[1:] if all(not r["events"] and r["slip_mm"]<=8.
                and r["slip_mm"]<terms[2*PICKS.index(r["index"])+int(r["rate_khz"]==8)]["no_delay"]
                for r in rows if r["schedule"]==s)]
    assert not successful
    lines=["# F38k · the plate is sensitive to the timing of the grip","",
        "![Matched wet load and unload under four timing combinations](figures/clock.svg)","",
        "No timing change improves both motions at both rates while keeping",
        "drift at or below 8 mm. Both individual delays clear 8 mm in these",
        "four comparisons. Each increases drift on at least one start. Keep",
        "the selected bus schedule and investigate contact support. This",
        "experiment cannot validate mechanical grip or measured device latency.","",
        "Use the stepped M6 hand with its original Staged spring, 220 mm wet",
        "disc, 28 mm target and reference commands. No delay retains the",
        "existing sampled motor loops. Wrist delay separates reads by 250 µs",
        "and applies after 2 ms. The shared jaw pair reads at 0 and 250 µs",
        "and applies after 750 µs. Both is the [three-bus schedule](serial.md).",
        "All other commands, contact settings and the carry observer stay fixed.","",
        "| Task | kHz | No delay | Wrist only | Jaw only | Both | Interaction (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for v in terms:
        lines.append(f'| {v["task"]} {v["index"]} | {v["rate_khz"]} | '+
                     " | ".join(f'{v[k]:.3f}' for k in ("no_delay","wrist","jaw_pair","both","interaction_mm"))+" |")
    lines+=["","Each displacement is in mm. The final column subtracts the two",
        "single-delay changes from the change with both delays.",
        "The 17.14 mm interaction at the finer load results from two large",
        "reductions individually and almost no change with both delays.",
        "Read this as a difference of differences across the four runs.",
        "See [all four matched sets](clock_pairs.csv).","",
        "## Contact at the drift maximum","",
        "Use signed tangential displacement in plate coordinates. The normal",
        "and saturated fraction use accumulated impulse up to peak drift.",
        "Span measures separation within the pad support. The reported clearance",
        "is the lower bound from the full guide sweep.","",
        "| Case | Bus | Peak (mm) | Tangent Z (mm) | Normal (N) | Span (mm) | Limit share | Guide (mm) | Flags |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---|"]
    for r in rows:
        lines.append(f'| {r["ordinal"]} | {TAGS[CLOCKS.index(r["schedule"])]} | {r["slip_mm"]:.2f} | '
            f'{r["tangent_z_mm"]:.2f} | {r["mean_normal_N"]:.2f} | {r["peak_span_mm"]:.2f} | '
            f'{r["limit_share"]:.1%} | {r["lower_mm"]:.2f} | {r["events"] or "Pass"} |')
    fail=[r for r in rows if r["events"]]
    assert all(r["events"]=="slip" for r in fail) and len(fail)==3
    lines+=["",f'The three losses occur at 8 kHz with support spans of {min(r["peak_span_mm"] for r in fail):.1f}–'
        f'{max(r["peak_span_mm"] for r in fail):.1f} mm.',
        "Support and motion evolve together. A narrow contact at peak drift can",
        "be a consequence of slip. Verify the support earlier, test changed heel",
        "geometry and retain matched timing and step controls before inferring cause.","",
        "[All rows](clock.csv) include jaw and wrist data and control IDs.",
        "Eight comparisons match the available earlier records in all common",
        "measurements, flags and assets. They cover the two original immediate",
        "commands at 4 kHz, both rates for the immediate unload with the",
        "observer and both three-bus runs at both rates. The 16 new records",
        "include 13 passes. Keep the six interrupted attempts in the source.",
        "These are assisted contacts. The only changed inputs are the numerical",
        "step and timing. No reference is a new household or a physical test.","",
        *sources({"rimclocks":g["rimclocks"]}),"",
        "Regenerate with `python -m scripts.clock_report`.",""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        g=groups(INPUTS)
        a,b=results(g)
        write_table(E/"clock.csv",a)
        write_table(E/"clock_pairs.csv",b)
        style()
        plot(g)
        (E/"clock.md").write_text(report(g))
