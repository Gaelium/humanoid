"""F35a. Keep numerical reproduction separate from mechanical task success."""
from itertools import combinations
from collections import Counter
import numpy as np

from robot.ledger import canonical
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources,perf,device_report
from scripts.fold_views import compare
from scripts.reduction_trials import STARTS,cases

INPUTS="sumrepeat spreadfilm"
SCHEMES=("float","fixed")
START_LABELS=("R8   /   2","R8   /   3","Locked   /   10","Locked   /   4")


def comparison(a,b):
    return compare(dict(a,batch="spreadfilm"),b)


def complete(m):
    return (m["trace_samples"]==1478 and len(m["state_sha256"])==64 and
            m["duration_s"]==14.78 and "stop_s" not in m)


def results(g):
    rows=g["sumrepeat"]
    films=g["spreadfilm"]
    assert len(rows)==24 and len(films)==4
    assert list(cases())==[r["initial"] for r in rows]
    table=[]
    totals=[]
    for i,start in enumerate(STARTS):
        film=films[i]
        assert film["initial"]["repeat_of"].startswith(f"spreadgrip-{start:04d}-")
        for j,scheme in enumerate(SCHEMES):
            k=2*i+j
            sample=[rows[n] for n in (k,8+(k^1),16+k)]
            assert all(r["initial"]==sample[0]["initial"] and r["initial"]["accumulation"]==scheme
                       and r["assets_sha256"]==film["assets_sha256"] for r in sample)
            ms=[r["metrics"] for r in sample]
            outcomes=len({(r["outcome"],tuple(r["events"])) for r in sample})
            hashes=len({m["state_sha256"] for m in ms})
            scores=len({canonical({k:v for k,v in m.items() if k!="state_sha256"}) for m in ms})
            done=all(complete(m) for m in ms)
            match=[comparison(a,b)["within"] for a,b in combinations(sample,2)]
            totals.append(dict(start=start,scheme=scheme,traces=hashes,outcomes=outcomes,scores=scores,
                          complete=done,exact=done and hashes==scores==outcomes==1,within=sum(match),
                          task_pass=sum(not r["events"] for r in sample)))
            for n,r in enumerate(sample):
                m=r["metrics"]
                ref=comparison(r,film)
                table.append(dict(id=r["id"],source_case=start,scheme=scheme,repeat=n+1,complete=complete(m),
                    state_sha256=m["state_sha256"],trace_samples=m["trace_samples"],events=" ".join(r["events"]),
                    max_drift_mm=max(m["tracking_mm"]),jaw_indent_mm=m["jaw_indent_mm"],peak_jaw_N=m["peak_jaw_N"],
                    contact_N=m["resultant_N"],plane_mm=m["plane_indent_mm"],pressure_kPa=m["pressure_kPa"],
                    self_mm=max(m["vf_indent_mm"],m["ee_indent_mm"]),travel_mm=m["travel_mm"],
                    strain=m["strain"],pair_mm_s=max(m["peak_pair_mm_s"]),projection=m["projection"],
                    recorded=film["id"],**{"film_"+key:val for key,val in ref.items()},**perf(r)))
    return table,totals


def plot(g):
    rows,stats=results(g)
    fig,(a,b,c)=plt.subplots(1,3,figsize=(13.5,5.4),gridspec_kw=dict(width_ratios=[1,1.42,1.1]))
    fig.subplots_adjust(left=.105,right=.968,bottom=.22,top=.745,wspace=.42)
    fig.suptitle("Repeatability on the same cloth and GPU",x=.034,y=.956,size=18,weight="bold",ha="left")
    fig.text(.036,.847,"Three runs per condition    /    RTX 4070 Laptop    /    10 mm mesh at 48 kHz    /    Every run lasted 14.78 simulated seconds")
    for i,ax in enumerate((a,b,c)):
        ax.set_yticks(range(4),START_LABELS if i==0 else [""]*4)
        ax.set_ylim(3.55,-.55)
        ax.set_axisbelow(True)
        ax.grid(axis="x",color="#dce4ea",lw=.65)
    for i,start in enumerate(STARTS):
        for j,scheme in enumerate(SCHEMES):
            color=(COLORS[1],COLORS[0])[j]
            y=i+(j-.5)*.40
            a.barh(y,stats[2*i+j]["traces"],color=color,height=.25)
            group=[r for r in rows if r["source_case"]==start and r["scheme"]==scheme]
            for ax,key in ((b,"max_drift_mm"),(c,"jaw_indent_mm")):
                vals=[r[key] for r in group]
                ax.plot([min(vals),max(vals)],[y]*2,lw=1.15,c=color)
                ax.scatter(vals,[y]*len(vals),marker="os"[j],s=35,color=color,zorder=4)
    a.set(title="Distinct sampled paths",xticks=(0,1,2,3),xlabel="SHA-256 count")
    b.set(title="Largest patch drift",xlabel="Material displacement (mm)",xlim=(-2,89))
    b.axvline(12,ls="--",c=COLORS[2],lw=1.25)
    c.set(title="Peak pad indentation",xlabel="Penetration at samples (mm)",xlim=(0,2.25))
    c.axvline(2,ls="--",c=COLORS[2],lw=1.25)
    fig.text(.036,.067,"●  FP32 sums",color=COLORS[1],weight="bold")
    fig.text(.155,.067,"■  Fixed-point sums",color=COLORS[0],weight="bold")
    fig.text(.316,.067,"Equal values coincide. Lines mark the 12 mm and 2 mm limits. A crossed face fails even below 2 mm.")
    save(fig,"repeat")


def report(g):
    rows,stats=results(g)
    write_table(E/"repeat.csv",rows)
    write_table(E/"repeat_sets.csv",stats)
    plot(g)
    text=["# The same spread can fail the same way three times","",
        "[24 scored runs](repeat.csv) · [Eight triples](repeat_sets.csv) · [Earlier films](spread.md)","",
        "![Three repetitions per setting](figures/repeat.svg)","",
        "## F35a · four starts from the spread protocol","",
        "Three attempts per sum and start. All 24 reached the original",
        "clock. We hashed 1,478 snapshots of material positions and",
        "jaw poses at 100 Hz. The score comparison separately includes",
        "all logged task measurements except the hash itself. Flags",
        "include both event order and the pass or fail judgement.",
        "Unobserved steps, driver versions and other devices remain",
        "outside this check. The four starts were selected because",
        "the previous recorded repeats disagreed.","",
        "| F27 case | Sum | Paths | Distinct flags | Distinct scores | Exact triple | Pair tolerance | Task passes |",
        "|---|---|---:|---:|---:|---|---:|---:|"]
    for k in stats:
        text.append(f"| {k['start']} | {k['scheme']} | {k['traces']} | {k['outcomes']} | {k['scores']} | "
                    f"{'yes' if k['exact'] else 'no'} | {k['within']}/3 | {k['task_pass']}/3 |")
    text+=["","Exact means identical hashes, scores and flags for all three.",
        "The pair tolerance uses the earlier [F27d protocol](../paper/experiments.md)",
        "on every pair of repeats of that condition, including the",
        "second against the third. Keep starts 2 and 3 on the R8 pad",
        "separate. The other two use the locked cylinder.","",
        "## Physical and computational cost","",
        "Ranges include all outcomes. Device load, cooling and other",
        "workers differ across runs. Memory is sampled peak process",
        "allocation. Power is the maximum sampled board draw.","",
        "| Sum | Steps/s median | MiB | W | Max drift mm | Opposed effort N | Pad depth mm | Self depth mm |",
        "|---|---:|---:|---:|---|---|---|---|"]
    for scheme in SCHEMES:
        sel=[r for r in rows if r["scheme"]==scheme]
        def span(k):
            vals=[r[k] for r in sel]
            return f"{min(vals):.2f}–{max(vals):.2f}"
        text+=[f"| {scheme} | {np.median([r['steps_s'] for r in sel]):,.0f} | "
               f"{max(r['peak_process_mib'] for r in sel):.0f} | {max(r['peak_power_w'] for r in sel):.1f} | "
               f"{span('max_drift_mm')} | {span('peak_jaw_N')} | {span('jaw_indent_mm')} | {span('self_mm')} |"]
    text+=["","The fixed-point path accumulates signed contributions in",
        "units of 2⁻³² N or N m. Both use the same tie rule, FP32",
        "local forces, double positions, original guided hand and",
        "surface checks. The one clean FP32 task result did not",
        "repeat. None of the four repeatable trajectories cleared",
        "the task. Keep the fixed accumulator for diagnostics.","",
        "## Where the four deterministic trajectories fail","",
        "| Start | Drift mm | Contact N | Pair mm/s | Travel mm | Flags on all three |",
        "|---|---:|---:|---:|---:|---|"]
    for r in rows:
        if r["scheme"]=="fixed" and r["repeat"]==1:
            text+=[f"| {r['source_case']} | {r['max_drift_mm']:.3f} | {r['contact_N']:.3f} | "
                   f"{r['pair_mm_s']:.3f} | {r['travel_mm']:.3f} | {r['events']} |"]
    text+=["","Travel measures motion between neighbor updates. The 0.916 mm",
        "reading exceeds half the 1.8 mm search padding. A face crossing",
        "also fails at subthreshold pressure-sample depth. Inspect the",
        "first crossing separately from indentation. Shorten the search",
        "interval, refine contact sampling and separate those events",
        "before changing grip force. Do not change the rejection gates.","",
        "## Comparisons with the four earlier films","",
        "Compare each new run only with the previous filmed trial of",
        "its own start. The code revision and tie rule can differ. These",
        "cross-version pairs do not enter the repeatability count.",
        "See the CSV for all differences and source IDs.","",
        "| Film | FP32 within | Fixed within | Max drift change mm |",
        "|---|---:|---:|---:|"]
    for film in g["spreadfilm"]:
        sel=[r for r in rows if r["recorded"]==film["id"]]
        cnt=Counter(r["scheme"] for r in sel if r["film_within"])
        text+=[f"| {film['id']} | {cnt['float']}/3 | {cnt['fixed']}/3 | {max(r['film_drift_mm'] for r in sel):.3f} |"]
    text+=["",*device_report(g["sumrepeat"]),"","Two process interruptions are retained. The previous films",
          "have their own ledger. Rebuild with `python -m scripts.repeat_report`.","",
          *sources(dict(sumrepeat=g["sumrepeat"]))]
    (E/"repeat.md").write_text("\n".join(text)+"\n")


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        style()
        report(groups(INPUTS))
