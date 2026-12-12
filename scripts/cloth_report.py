"""Compact records, figures, and summaries for cloth model verification."""
import csv
import numpy as np

from robot.ledger import records
from scripts.floor_report import data,E,style,plt

COLORS=["#10786d","#b44d29","#5058a7","#ad7820","#3d6d91","#904a72"]
NUMERICAL={"solver","nonfinite","strain","overflow","support_penetration","clock","corner",
           "finger_penetration","face_penetration","self_penetration","face_into_hand",
           "rigid_overlap","contact_solver","stale","carriage"}


def groups(names):
    batches={}
    for name in names.split():
        a=sorted(data(name),key=lambda r:r["case"])
        assert a and [r["case"] for r in a]==list(range(len(a))),name
        batches[name]=a
    return batches


def sources(batches):
    notes=["## Source attempts","",
           "| Input | Records | Scored | Passed | Numerical flags | Interrupted |",
           "|---|---|---:|---:|---:|---:|"]
    for name,rows in batches.items():
        links=" · ".join(f"[{i+1}](runs/{p.name})" for i,p in enumerate(sorted((E/"runs").glob(name+".*.jsonl"))))
        interrupted=sum(r["outcome"]=="interrupted" for r in records(batch=name))
        notes.append(f"| [{name}](configs/{name}.json) | {links} | {len(rows)} | "
                     f"{sum(r['outcome']=='pass' for r in rows)} | "
                     f"{sum(bool(NUMERICAL.intersection(r['events'])) for r in rows)} | {interrupted} |")
    return notes


def write_table(path,rows):
    with path.open("w") as f:
        output=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        output.writeheader()
        output.writerows(rows)


def save(fig,stem):
    path=E/f"figures/{stem}.svg"
    fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)


def perf(r):
    p=r["performance"]
    return {k:p.get(k) for k in ("steps_s","sim_s_per_s","wall_s","setup_s","cuda_interval_ms",
           "mean_gpu_pct","peak_gpu_pct","peak_process_mib","peak_used_mib","peak_power_w",
           "peak_temperature_c","guard_wait_s","hardware_thermal_samples","software_thermal_samples")}


def device_report(rows):
    gpu=[r for r in rows if r["initial"]["device"]=="cuda:0"]
    p=[r["performance"] for r in gpu]
    assert all(x["cuda_interval_ms"]>0 and x["peak_process_mib"]>0 for x in p)
    def peak(s):
        return max(x[s] for x in p)
    weights=[x["samples"] for x in p]
    return ["## Device measurements","",
            f"{len(p)} CUDA trials on {p[0]['device']}, each with device-resident",
            "states, nonzero compute-process allocation and CUDA event timing.",
            f"Across {sum(weights):,} readings the device averaged "
            f"{np.average([x['mean_gpu_pct'] for x in p],weights=weights):.1f}% utilization.",
            f"Maxima were {peak('peak_gpu_pct')}%, {peak('peak_temperature_c')} °C, "
            f"{peak('peak_power_w'):.1f} W and {peak('peak_process_mib'):.0f} MiB for the process.",
            f"The whole device used up to {peak('peak_used_mib'):.0f} MiB. Host worker peak was",
            f"{max(r['worker_peak_kib'] for r in gpu)/1024:.1f} MiB. The driver reported",
            f"{sum(x['software_thermal_samples'] for x in p)} software and "
            f"{sum(x['hardware_thermal_samples'] for x in p)} hardware thermal samples.",
            f"Recorded guard waits totaled {sum(x['guard_wait_s'] for x in p):.1f} s.",
            "Process and board peaks are sampled. Utilization includes other clients.",
            "Timing excludes setup and includes synchronization and pacing.",
            "CPU evaluations ran concurrently on this laptop. Rates are",
            "indicative of this workload. [Environment and limits](../accelerated/README.md).",""]
