"""F18 cross-check by XML digest. Performance counters never enter replayed physics."""
import argparse
import itertools
import json

import numpy as np

from robot.ledger import ROOT,records,atomic
from robot.storage import Budget
from scripts.floor_report import data,E,style,plt

LABEL={"flexlegacy":"CPU 3.3.7","flexhost":"CPU 4.1","flexgpu1":"Warp ×1",
       "flexgpu32":"Warp ×32","flexgpu128":"Warp ×128","flexorder":"Warp ×1 ordered"}


def distance(a,b):
    return np.linalg.norm(np.asarray(a["endpoint_mm"])-b["endpoint_mm"],axis=1).max()


def replay_index():
    out=[]
    for name in ("flexgpu1","flexgpu128","flexorder"):
        ref=data(name)[0]
        candidates=[r for r in records(ROOT/".local/replays") if r["parent"]==ref["id"] and r["metrics"]]
        new=min(candidates,key=lambda r:r["utc"])
        keep=("id","utc","parent","assets_sha256","code_sha256","config_sha256","metrics","outcome","events")
        out.append({k:new[k] for k in keep})
    atomic(E/"compute-replay.json",json.dumps(out,indent=2)+"\n")


def panel():
    groups={}
    for batch in LABEL:
        for r in data(batch):
            c=r["initial"]
            key=(batch,c["integrator"],c["slot"])
            groups.setdefault(key,[]).append(r)
    assert len(groups)==21
    for k,g in groups.items():
        assert sorted(r["initial"]["repeat"] for r in g)==[1,2,3]
        assert len({r["assets_sha256"] for r in g})==1
        assert not any(r["metrics"]["warning"] for r in g)
    return groups


def speed(g):
    return np.median([r["performance"]["world_steps_s"] for r in g])


def compare(groups):
    rows=[]
    for slot in (True,False):
        for integrator in ("implicitfast","Euler","discrete"):
            for name,label in LABEL.items():
                g=groups.get((name,integrator,slot))
                if not g:
                    continue
                perf=[r["performance"] for r in g]
                metrics=[r["metrics"] for r in g]
                cpu=groups.get(("flexhost",integrator,slot))
                agreement=None
                if cpu:
                    assert g[0]["assets_sha256"]==cpu[0]["assets_sha256"]
                    agreement=max(distance(r["metrics"],s["metrics"]) for r,s in zip(g,cpu))
                spread=max([distance(a,b) for a,b in itertools.combinations(metrics,2)]
                          +[m["spread_mm"] for m in metrics])
                gpu="cuda_interval_ms" in perf[0]
                if gpu:
                    assert min(p["cuda_interval_ms"] for p in perf)>0
                    assert min(p["peak_process_mib"] for p in perf)>0
                    assert max(p["peak_temperature_c"] for p in perf)<85
                    assert min(p["min_free_mib"] for p in perf)>=1280
                values=[p["world_steps_s"] for p in perf]
                rows.append(dict(slot=slot,label=label,integrator=integrator,rate=speed(g),
                    lo=min(values),hi=max(values),match=agreement,worlds=metrics[0]["worlds"],
                    spread=spread,gpu=gpu,perf=perf,metrics=metrics,
                    passes=sum(r["outcome"]=="pass" for r in g),
                    peak_rss=max(r["worker_peak_kib"] for r in g)/1024,
                    warning=sum(m["warning"] for m in metrics)))
    return rows


def report(groups):
    results=compare(groups)
    lines=["# F18 · when the GPU helps","",
           "Simulation only. Two boards, a free towel, one 133-velocity",
           "machine with fixed setpoints. The grip has yet to move. Euler",
           "uses identical XML across versions. The discrete integrator",
           "requires v4. Dense implicitfast stays in v3. The GPU uses v4",
           "single precision. Each row contains three runs of 200 steps at",
           "2.5 ms. Replicas increase computational load, never sample size.","",
           "![Throughput and sag](figures/compute.svg)","",
           "## Physics and throughput","",
           "The ordinary Warp path orders contacts and constraints. The",
           "ordered control also orders atomics. CPU steps use one thread.",
           "Steady rates exclude compilation, model setup and final transfer.",
           "GPU timings include in-graph diagnostics, periodic synchronization",
           "and pacing. CPU uses timed direct integration with a separate",
           "monitored copy checked for exactly the same final coordinates.",
           "Concurrent CPU experiments and power sharing affect rates.","",
           "The delta column compares every final vertex with the corresponding",
           "CPU 4.1 run in millimeters. Coordinates at the last dynamics evaluation",
           "are rounded to 0.0001 mm. Spread is the larger of worst variation",
           "between repeats on world zero and deviation from world zero within",
           "a batch. Each rest check requires at most 3 mm displacement and",
           "25% strain, finite states, all steps and no overflow or warnings.",""]
    for slot in (True,False):
        lines+=["### "+("Open finger slots" if slot else "Solid control"),"",
            "| Engine | Integrator | Median world steps/s [range] | One world steps/s¹ | Pass | Motion mm | Peak strain % | Δ mm | Spread mm |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
        for a in results:
            if a["slot"]!=slot:
                continue
            m=a["metrics"]
            diff="—" if a["match"] is None else f"{a['match']:.4f}"
            lines.append(f"| {a['label']} | {a['integrator']} | {a['rate']:.0f} [{a['lo']:.0f}, {a['hi']:.0f}] | "
                         f"{a['rate']/a['worlds']:.0f} | {a['passes']}/3 | {max(p['displacement_mm'] for p in m):.3f} | "
                         f"{100*max(p['strain'] for p in m):.4f} | {diff} | {a['spread']:.6f} |")
        lines+=[""]
    slotted=[a for a in results if a["slot"] and a["integrator"]=="Euler"]
    by_name={a["label"]:a for a in slotted}
    ratio=by_name["Warp ×128"]["rate"]/by_name["CPU 4.1"]["rate"]
    max_delta=max(a["match"] for a in results if a["gpu"])
    assert max_delta<1 and max(a["spread"] for a in results)<1
    lines+=["¹ Aggregate rate divided by world count. This measures progress",
            "per world in a batch. Closed-loop latency was not tested here.","",
            f"The median ×128 slotted Euler batch ran at {ratio:.1f} times",
            "the aggregate rate of the v4 CPU thread. Single-world discrete",
            "was slower on the GPU. Both v4 backends failed every slotted",
            f"start. They agreed to {max_delta:.3f} mm across both integrators",
            "and both supports. Agreement on endpoint position does not imply",
            "the contact solver implements the same contact manifold. On the",
            "slotted Euler case the host and GPU reported different contact",
            "counts. Only v3 predicted the old pickup height within tolerance.","",
            "## Cost of a batch","",
            "Each row pools six runs including both supports, except ordered",
            "Euler with three. Mean utilization uses all 10 Hz device samples.",
            "The device also runs the display. Short intervals can inherit an",
            "earlier sample. CUDA timing spans the measured stream interval.",
            "Memory and temperature are sampled peaks. Host RSS is the worker",
            "process high-water mark. Device memory is specific to this PID.","",
            "| Engine | Method | RSS MiB | VRAM MiB | GPU mean / peak % | Samples | Peak °C | Peak W | CUDA median ms | Wait s | Max setup s |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for label in LABEL.values():
        for integ in ("implicitfast","Euler","discrete"):
            row=[a for a in results if a["label"]==label and a["integrator"]==integ]
            if not row:
                continue
            base=f"| {label} | {integ} | {max(a['peak_rss'] for a in row):.1f} |"
            if not row[0]["gpu"]:
                lines.append(base+" — | — | — | — | — | — | — | — |")
                continue
            p=sum([a["perf"] for a in row],[])
            high=lambda k:max(v[k] for v in p)
            count=sum(v["samples"] for v in p)
            mean=sum(v["samples"]*v["mean_gpu_pct"] for v in p)/count
            lines.append(base+f" {high('peak_process_mib'):.0f} | {mean:.1f} / {high('peak_gpu_pct')} | {count} | "
                         f"{high('peak_temperature_c')} | {high('peak_power_w'):.1f} | "
                         f"{np.median([v['cuda_interval_ms'] for v in p]):.1f} | "
                         f"{sum(v['guard_wait_s'] for v in p):.2f} | {high('setup_s'):.2f} |")
    all_gpu=[v for a in results if a["gpu"] for v in a["perf"]]
    lines+=["",f"Minimum free VRAM {min(p['min_free_mib'] for p in all_gpu):.0f} MiB. Software thermal",
            f"flags on {sum(p['software_thermal_samples'] for p in all_gpu)} samples, hardware thermal flags",
            f"on {sum(p['hardware_thermal_samples'] for p in all_gpu)}. JIT cache was populated. A development",
            "cold discrete launch took 521 s to compile and step. The first",
            "128-candidate test overflowed. Published runs use 1,024 candidates",
            "and 1,024 constraint rows per world. With ordered atomics 32",
            "copies requested a 13.1 GB temporary buffer and failed int32 indexing.",
            "The interactive GPU script serializes device work.","",
            "## Exact replay audit","",
            "| Original | Replay | Equal physics fields | Max Δ mm | Differing metrics |",
            "|---|---|---|---:|---|"]
    for r in json.loads((E/"compute-replay.json").read_text()):
        a=next(x for x in data(r["parent"].split("-")[0]) if x["id"]==r["parent"])
        assert all(a[k]==r[k] for k in ("assets_sha256","code_sha256","config_sha256","events","outcome"))
        diff=[k for k,v in a["metrics"].items() if v!=r["metrics"].get(k)]
        lines.append(f"| {a['id']} | {r['id']} | {'No' if diff else 'Yes'} | "
                     f"{distance(a['metrics'],r['metrics']):.6f} | {', '.join(diff) or '—'} |")
    lines+=["","The faster GPU setting can fail strict replay. The original",
            "state summaries remain authoritative. Timing and telemetry are",
            "excluded from equality checks. Small differences at rest cannot",
            "bound how much real grasps or sharp folds may diverge.","",
            "[Setup](../accelerated/README.md) · [Replay measurements](compute-replay.json) · "
            "[Analysis](../scripts/compute_report.py) · [Solver](../robot/compute.py)","",
            *[f"- [{label}](runs/{b}.0000.jsonl) and [inputs](configs/{b}.json)" for b,label in LABEL.items()]]
    (E/"compute.md").write_text("\n".join(lines)+"\n")


def plot(groups):
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(11,4.65),layout="constrained")
    labels=["CPU 3.3.7","CPU 4.1","Warp ×1","Warp ×32","Warp ×128"]
    for integ,c,off in [("Euler","#017568",-.15),("discrete","#49689b",.15)]:
        rows=[r for r in compare(groups) if r["slot"] and r["label"] in labels and r["integrator"]==integ]
        pos=np.array([labels.index(r["label"]) for r in rows])+off
        med=np.array([r["rate"] for r in rows])
        a.bar(pos,med,width=.27,color=c,label=integ)
        a.errorbar(pos,med,[med-[r["lo"] for r in rows],[r["hi"] for r in rows]-med],fmt="none",ecolor="#122431",capsize=2)
    a.set(yscale="log",ylim=(100,160000),ylabel="World steps per second · log scale",
          xticks=range(len(labels)),xticklabels=labels,title="A   Parallel throughput with slots")
    a.tick_params(axis="x",labelsize=8.5)
    a.legend(loc="upper left",frameon=False)
    for name,c,m in [("flexlegacy","#a64c27","o"),("flexhost","#017568","o"),("flexgpu128","#49689b","x")]:
        q=groups[name,"Euler",True][0]["metrics"]
        b.plot(np.linspace(-180,180,5),np.array(q["endpoint_mm"])[:5,2],marker=m,ms=7,color=c,label=LABEL[name])
    b.axhline(-3,color="#8795a2",ls="--",lw=1)
    for center in (-108,108):
        b.axvspan(center-60,center+60,color="#eef1f5",zorder=-1)
    b.set(xlabel="Leading edge across towel (mm)",ylabel="Vertical motion (mm)",
          title="B   The unsupported edge drops",ylim=(-22,6))
    b.legend(ncol=3,loc="upper center",frameon=False,fontsize=8.8)
    fig.supxlabel("A shows medians with full ranges. B shows first Euler runs. Gray bands mark the two slots. v4 curves overlap.",fontsize=9)
    path=E/"figures/compute.svg"
    fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--index-local",action="store_true")
    args=p.parse_args()
    with Budget().reserve(20_000_000):
        if args.index_local:
            replay_index()
        g=panel()
        report(g)
        plot(g)
