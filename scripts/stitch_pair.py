"""F43a. Direct comparisons of the identical tensile seam cases on CPU and CUDA."""
import numpy as np
from robot.storage import Budget
from scripts import stitch_report as stitch
from scripts.cloth_report import E,groups,write_table,device_report,sources

INPUTS="stitchcpu stitchcuda"


def compare(g):
    a,b=g["stitchcpu"],g["stitchcuda"]
    x=stitch.forces(a)[0]
    y=stitch.forces(b)[0]
    assert len(x)==len(y)==768
    rows=[]
    for i,(s,t) in enumerate(zip(a,b,strict=True)):
        assert s["initial"]==dict(t["initial"],device="cpu") and t["initial"]["device"]=="cuda:0"
        assert s["assets_sha256"]==t["assets_sha256"]
        assert s["outcome"]==t["outcome"]=="pass"
        assert t["performance"]["cuda_interval_ms"]>0. and t["performance"]["peak_process_mib"]>0.
        p,q=x[96*i:96*i+96],y[96*i:96*i+96]
        for j,(left,right) in enumerate(zip(p,q,strict=True)):
            for k in ("item","mm","phase","probe","k_kN_m2","extension_mm","velocity_m_s","oblique",
                      "target_N_m","beyond"):
                assert left[k]==right[k]
            assert left["probe"]==j and left["id"]==s["id"] and right["id"]==t["id"]
        errors=[abs(l["computed_N_m"]-r["computed_N_m"]) for l,r in zip(p,q,strict=True)]
        j=int(np.argmax(errors))
        rows.append(dict(cpu=s["id"],gpu=t["id"],item=p[0]["item"],mm=p[0]["mm"],diagonal=p[0]["phase"],
                    n=len(errors),max_delta_N_m=round(max(errors),8),at_probe=j,
                    cpu_N_m=p[j]["computed_N_m"],gpu_N_m=q[j]["computed_N_m"],
                    cpu_ppm=max(k["relative_ppm"] for k in p),gpu_ppm=max(k["relative_ppm"] for k in q),
                    gpu_residual_uNm=max(k["residual_uNm"] for k in q),
                    gpu_residual_uN=max(k["residual_uN"] for k in q),cpu_s=s["performance"]["wall_s"],
                    gpu_s=t["performance"]["wall_s"],cuda_ms=t["performance"]["cuda_interval_ms"],
                    gpu_mib=t["performance"]["peak_process_mib"],nvml=t["performance"]["samples"]))
    return rows


def report(g):
    rows=compare(g)
    count=sum(q["n"] for q in rows)
    total=lambda k:sum(q[k] for q in rows)
    high=lambda k:max(q[k] for q in rows)
    lines=["# F43a · transferring seam forces to CUDA","",
        f'All {count} prescribed cases pass on each device.',
        f'Maximum CPU–GPU difference is {high("max_delta_N_m"):.6f} N/m',
        f'on the logged responses. Worst CUDA error relative to',
        f'the analytical target is {high("gpu_ppm"):.3f} ppm against',
        "100 ppm. The unbalanced force rounds to zero and the",
        f'peak moment residual is {high("gpu_residual_uNm"):.4f} µN·m.',
        "The CPU and GPU use the same pattern and force-case hashes.",
        "These checks use [two cut patterns](stitch.md) with",
        "known extensions. They verify the force calculation.",
        "The physical textile, contact model, seam stiffness,",
        "grasp and free motion need separate checks.","",
        "| Item | Grid (mm) | Diagonal | Max difference (N/m) | CPU (ms) | CUDA run (ms) | Device event (ms) |",
        "|---|---:|---|---:|---:|---:|---:|"]
    for r in rows:
        lines.append(f'| {stitch.NAMES[r["item"]]} | {r["mm"]} | {r["diagonal"]} | '
                     f'{r["max_delta_N_m"]:.6f} | {r["cpu_s"]*1000:.1f} | {r["gpu_s"]*1000:.1f} | {r["cuda_ms"]:.1f} |')
    lines+=["",f'The small 96-load checks take {1000*total("cpu_s"):.1f} ms combined',
        f'on CPU and {1000*total("gpu_s"):.1f} ms on the GPU including',
        "synchronization and monitoring within each measurement.",
        "Both omit startup. The CPU is faster here. These are short",
        "kernel checks run at different times under concurrent",
        "system load. Throughput of whole cloth motions is a",
        "different comparison. Reported GPU events span the",
        "device timeline and can include idle intervals.","",
        "## Reproduce the pairs","",
        "Use the [accelerated environment](../accelerated/README.md)",
        "for both backends. Examples from the last pair follow.","",
        "```bash",g["stitchcpu"][-1]["replay"],g["stitchcuda"][-1]["replay"],"```","",
        "Rebuild the [matched table](stitchcuda.csv) and this",
        "text from the original logs using `python -m scripts.stitch_pair`.","",
        *device_report(g["stitchcuda"]),*sources(g)]
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    with Budget().reserve(4_000_000):
        data=groups(INPUTS)
        write_table(E/"stitchcuda.csv",compare(data))
        (E/"stitchcuda.md").write_text(report(data))
