"""F36j,l,m. Compare stop tests across CPU, GPU and passive spring pickups."""
import numpy as np

from robot.storage import Budget
from scripts import release_return,spring_transfer
from scripts.knee_report import evaluate,option,slot_rows,METHOD
from scripts.shaft_report import contrast
from scripts.cloth_report import groups,style,plt,COLORS,E,save,write_table,device_report,sources

INPUTS="slotscpu slotsgpu kneeprobe kneefine kneegear earlystop"


def baseline(g):
    return [r for n in ("kneeprobe","kneefine") for r in g[n]
            if option(r["initial"])==spring_transfer.CHOICE]


def results(g):
    slots=slot_rows(g["slotsgpu"])
    cpu=baseline(g)
    observed,pairs=[],[]
    for name,expected,controls in (("slotsgpu",None,g["slotscpu"]),
                                   ("kneegear",spring_transfer.stops(),cpu),
                                   ("earlystop",release_return.stops(),cpu)):
        trials=g[name]
        values=slots if expected is None else [evaluate(r,c) for r,c in zip(trials,expected,strict=True)]
        for a,r,old in zip(values,trials,controls,strict=True):
            c=r["initial"]
            changed=name=="earlystop"
            if changed:
                assert c==dict(old["initial"],series=dict(old["initial"]["series"],spring="early"))
                assert r["assets_sha256"]!=old["assets_sha256"]
            else:
                assert c==dict(old["initial"],device="cuda:0")
                assert r["assets_sha256"]==old["assets_sha256"]
                assert r["events"]==old["events"]
                for method in METHOD:
                    q=contrast(old,r,method)
                    assert not q["issues"]
                    pairs.append(q)
            if name!="slotsgpu":
                for method in METHOD:
                    h=r["metrics"]["seat"][method]
                    assert h["lo_N"]-1.e-6<=a[method+"_seat_N"]<=h["hi_N"]+1.e-6
                    assert (h["changes"]==0)==(len(h["registers"])==1)
                    assert h["changes"]<40 and 0.<=h["beyond"]<=1.
            for method in METHOD:
                left=old["metrics"][method]
                right=r["metrics"][method]
                for k in ("seat_N","max_N","close_mm","final_mm","touch_ms","last_ms","shaft_peak","slide_peak"):
                    a["abs_"+method+"_"+k]=abs(right[k]-left[k])
            a.update(batch=name,paired=old["id"],spring=c["series"]["spring"],
                     shift_um=c.get("shift_um",0),clock_control=a.get("loop_id"))
            observed.append({k:v for k,v in a.items() if "_clock_" not in k and k!="loop_id"})
    assert all(r.keys()==observed[0].keys() for r in observed)
    return observed,pairs


def plot(g):
    rows,pairs=results(g)
    fig,axes=plt.subplots(1,3,figsize=(12.,4.25))
    fig.subplots_adjust(left=.079,right=.98,top=.73,bottom=.18,wspace=.29)
    fig.text(.035,.925,"Same seat problems on both processors",fontsize=17,weight="bold")
    fig.text(.035,.835,"Simulated stop   /   shaded bands show allowed load error   /   48 kHz offset tests use both bus slots",
             color="#455d6b",fontsize=10.)
    a=axes[0]
    for j,(kind,label) in enumerate((("native","Native CPU"),("warp","Warp CUDA"))):
        z=[r for r in rows if r["batch"]=="slotsgpu" and r["pulse_N"]==2.3]
        y=[r[kind+"_seat_N"] for r in z]
        x=np.arange(len(y))
        if not j:
            a.vlines(x,y,[r["warp_seat_N"] for r in z],lw=1.,color="#78909a")
        a.scatter(x,y,color=COLORS[j],label=label,s=22)
    a.axhspan(1.84,2.76,color="#e2f3ed",zorder=-2)
    for x in (5.5,11.5):
        a.axvline(x,color="#b4c4c9",lw=.65)
    a.set_xticks([2.5,8.5,14.5],["Loop","Slot A","Slot B"])
    a.set(xlabel="Original spring · 2.3 N",ylabel="Seated reaction (N)",ylim=(0.,5.8))
    a.legend(fontsize=7.9,frameon=False,ncol=2,loc="upper left")
    a.set_title("A    Staged at 4, 8 and 48 kHz",loc="left",fontsize=10.)
    for j,(ax,pulse,tol) in enumerate(zip(axes[1:],(2.3,20.),(.2,.1),strict=True)):
        ax.axhspan(pulse*(1-tol),pulse*(1+tol),color="#e2f3ed",zorder=-2)
        ax.axhline(pulse,color="#455d6b",ls=":",lw=.95)
        for i,(name,label) in enumerate((("kneegear","Middle CUDA"),("earlystop","Early CPU"))):
            z=[r for r in rows if r["batch"]==name and r["pulse_N"]==pulse and r["hz"]==48000]
            for shift in sorted({r["shift_um"] for r in z}):
                y=[r[k+"_seat_N"] for r in z for k in METHOD if r["shift_um"]==shift]
                x=shift+(-2.3 if i==0 else 2.3)
                ax.plot([x,x],[min(y),max(y)],color=COLORS[i],lw=2.1)
                ax.scatter([x]*len(y),y,s=12,color=COLORS[i],label=label if shift==-50 else None)
        ax.set(xlim=(-62,62),ylim=(pulse*(1-tol*1.23),pulse*(1+tol*1.69)),xlabel="Stop displacement (µm)")
        ax.set_title(("B" if j==0 else "C")+f"    Requested {pulse:g} N",loc="left",fontsize=10.)
        ax.legend(fontsize=7.9,frameon=False,ncol=2,loc="upper center")
    save(fig,"seat")

def report(g):
    rows,pairs=results(g)
    lines=["# F36j, l and m · agreement and grip load are different tests","",
        "![Stop reactions under the sampled drive](figures/seat.svg)","",
        "Each trial compares two seconds of native MuJoCo on the CPU with",
        "a one-axis Warp implementation. The three-bus schedule samples at",
        "0 or 250 µs into a 1 ms window and applies at 750 µs. Loop uses",
        "zero wire delay. The [original stop tests](knee.md) define the",
        "mechanism, sample clocks and control tolerances. No cloth touches",
        "the fingers here. The agreement check asks whether the two solvers",
        "behave alike. The regulation check asks whether the load is usable.","",
        "## Tests against native MuJoCo","",
        "| Batch | Warp | Spring | kHz | N | Passed / starts | In band in both | Max force difference (N) | Max stroke difference (mm) |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|"]
    for name in ("slotsgpu","kneegear","earlystop"):
        z=[r for r in rows if r["batch"]==name]
        for hz in sorted({r["hz"] for r in z}):
            for pulse in (2.3,20.):
                h=[r for r in z if r["hz"]==hz and r["pulse_N"]==pulse]
                count=sum(r["passed"] for r in h)
                load=sum(r["error"]<=(.20 if pulse==2.3 else .10) for r in h)
                lines.append(f'| {name} | {h[0]["device"]} | {h[0]["spring"]} | {hz//1000} | {pulse:g} | '
                             f'{count}/{len(h)} | {load} | {max(abs(r["diff_seat_N"]) for r in h):.4f} | '
                             f'{max(r["position_mm"] for r in h):.4f} |')
    lines+=["","The original comparison gives 27/36 passes on each device, with three",
        "light-load disagreements at each frequency. All 18 light requests are",
        "outside ±20% on at least one solver. The original gate checked native",
        "versus Warp. It did not require regulation. Retain all failures in those",
        "records. The replacement tests require both, plus drive limits.","",
        "Middle on CUDA passes all eight nominal and 40 shifted trials. Early",
        "on Warp CPU also passes all 48 under the same commands. Both include",
        "M1 and M6, both bus slots and a 100 µm jaw scale. The 48 kHz trials",
        "use shifts −50, −25, 0, 25 and 50 µm. The relative seated load error",
        "peaks at 8.68% for light load on each spring. At 20 N the worst cases",
        "are 3.68% for Middle and 2.63% for Early, rounded up. Early has no",
        "device equivalence result yet. A shift of the stop tests encoder",
        "phase. It does not model spring production tolerance or backlash.","",
        "## Same inputs on CPU and CUDA","",
        "Each CUDA comparison has a [matched CPU control](seat_pairs.csv)",
        "and an identical asset hash, outcome and flag set. Isolate device",
        "effects with two separate comparisons per start. Compare native to",
        "native and Warp to Warp across the CPU and GPU batches. CUDA runs",
        "the Warp calculation only. The maximum 10 ms sampled position",
        "difference is 0.000001 mm at saved precision. The [speed enclosure](../scripts/shaft_report.py)",
        f'between samples is at most {max(r["enclosure_mm"] for r in pairs):.4f} mm.',
        "All 168 comparisons meet the force, touch, release, speed and",
        "position limits. Across the 84 Warp comparisons the largest absolute",
        "seated-force change is 0.000001 N at saved precision. Force regulation",
        "is therefore a problem with the modeled response even with matching",
        "compute backends.","",
        "See [the observations](seat.csv) for all clocks, absolute changes",
        "and peak loads. For Early the paired source is the corresponding",
        "Middle CPU start, so the change measures a different spring. Across",
        "those springs Warp changes final position by up to 0.323 mm and last",
        "touch by 15.8125 ms. Test the real release on the button and the wet",
        "rim before choosing hardware. See also [the physical force envelope](cell.md).","",
        *device_report(g["slotsgpu"]+g["kneegear"]),"",
        "This is a single-axis check. Short runs include few device samples.",
        "Utilization includes other activity. No throughput extrapolation to cloth.","",
        *sources(g),"","Regenerate with `python -m scripts.seat_report`.",""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        g=groups(INPUTS)
        observed,pairs=results(g)
        write_table(E/"seat.csv",observed)
        write_table(E/"seat_pairs.csv",pairs)
        style()
        plot(g)
        (E/"seat.md").write_text(report(g))
