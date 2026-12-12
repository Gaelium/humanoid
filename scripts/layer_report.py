"""F23b/c layer friction, limited support and motion of the lower layer."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,save,write_table,perf,device_report,E,style,plt,COLORS


def scenario(c):
    if c["layer_mu"]:
        return "traction"
    if c.get("long"):
        return "supported"
    return "no table friction" if not c["friction"] else "overhang"


def summary(r):
    c,m=r["initial"],r["metrics"]
    fields=("target_mm motion_mm error_mm bottom_mm closest_mm vf_max ee_max vf_N ee_N "
            "strain plane_indent_mm upper_clearance_mm speed_m_s travel_mm")
    return dict(id=r["id"],outcome=r["outcome"],events=" ".join(r["events"]),device=c["device"],
                test=scenario(c),width_mm=1000*c["size"][0],offset_mm=1000*c["shift"][0],
                mesh="x".join(map(str,c["mesh"])),Hz=round(1/c["dt"]),layer_mu=c["layer_mu"],table_mu=c["friction"],
                **{k:m.get(k) for k in fields.split()},**perf(r))


def figure(g):
    fig,(a,b)=plt.subplots(1,2,figsize=(11,4.8),layout="constrained")
    for j,tag in enumerate(("traction","overhang","supported","no table friction")):
        for k,r in enumerate([r for r in (g["layergrid"]+g["layerdrag"])
                                  if scenario(r["initial"])==tag]):
            trace=np.array(r["metrics"]["trace"])
            a.plot(trace[:,0],trace[:,1]*1000,lw=1.4,alpha=.65,color=COLORS[j],label=None if k else tag)
            b.scatter(j+.018*(k-3.5),r["metrics"]["motion_mm"]-r["metrics"]["target_mm"],color=COLORS[j],s=23)
    a.set(title="A    Upper-layer motion",xlabel="Ramp and hold (s)",ylabel="Translation (mm)")
    a.legend(frameon=False,fontsize=9)
    b.axhspan(-1.,1.,color="#e5efe8")
    b.set(title="B    Departure from ideal slide",ylabel="Final error (mm)",xticks=range(4),
          xticklabels=["Fabric\nμ 0.35","Equal\nlength","Longer\nunderlay","Table\nμ 0"])
    for ax in a,b:
        ax.grid(axis="y",alpha=.16)
    fig.suptitle("Layer friction    /    Calibration force applied to the upper sheet only",fontsize=14)
    save(fig,"layer")


def main():
    g=groups("layerretry layergrid layerdrag")
    rows=[r for bucket in g.values() for r in bucket]
    write_table(E/"layer.csv",list(map(summary,rows)))
    style()
    figure(g)
    a,b=g["layerretry"][0],g["layergrid"][0]
    assert dict(a["initial"],device="cuda:0")==b["initial"]
    notes=["# Does a free upper layer slide at the right rate?","",
        "With interlayer friction 0.35 the upper sheet moved 13.31–13.36 mm,",
        "against 13.284 mm from integrating the excess acceleration. Without",
        "interlayer friction the target was 99.179 mm. The leading edge ran",
        "off the lower piece and contacted the table on every equal-size run.",
        "Adding 120 mm of material under the travel path resolved all eight",
        "disagreements. This isolates a boundary condition in the metrology.",
        "The household scenes have no added support.","",
        "![Free-layer travel](figures/layer.svg)","",
        "Use [all recorded outputs](layer.csv), [F23b and F23c](../paper/experiments.md)",
        "and `python -m scripts.layer_report`. The distributed acceleration is",
        "a numerical test. It is never applied to a grasped article.","",
        "| Configuration | Passed | Worst travel error mm | Lower drift mm | Min separation mm | Min upper gap to table mm |",
        "|---|---:|---:|---:|---:|---:|"]
    for group,tag in [("layergrid","traction"),("layergrid","overhang"),("layerdrag","overhang"),
                      ("layerdrag","no table friction"),("layerdrag","supported")]:
        records=[r for r in g[group] if scenario(r["initial"])==tag]
        m=[r["metrics"] for r in records]
        gap=min((p["upper_clearance_mm"] for p in m if "upper_clearance_mm" in p),default=None)
        low="unmeasured" if gap is None else f"{gap:.4f}"
        notes.append(f"| {group} · {tag} | {sum(r['outcome']=='pass' for r in records)}/{len(m)} | "
                     f"{max(p['error_mm'] for p in m):.4f} | {max(p['bottom_mm'] for p in m):.4f} | "
                     f"{min(p['closest_mm'] for p in m):.3f} | {low} |")
    delta=abs(a["metrics"]["motion_mm"]-b["metrics"]["motion_mm"])
    notes+=["","The extended-support control preserves the frictionless interface,",
        "gravity, 0.8 table coefficient and 0.29 s schedule. The upper sheet",
        "stayed at least 2.99 mm clear. The two shorter controls show small",
        "negative clearances inside the plane penalty band. With the table",
        "coefficient also set to zero the lower sheet can recoil and the",
        "upper piece overshoots. Edge reactions can transfer horizontal",
        "momentum even without tangential friction. Every drift and travel",
        "failure remains in the denominator. Refinement and offset variants",
        "are deterministic comparisons, not population reliability estimates.","",
        "The CPU reference uses two 60 × 40 mm sheets at 10 mm pitch with the",
        "same initial offset and settings as layergrid case 0. Their travel",
        f"differed by {delta:.6f} mm at recorded precision. The measured loop took",
        f"{a['performance']['wall_s']:.3f} s on CPU and {b['performance']['wall_s']:.3f} s on CUDA.",
        "The first CPU dispatch selected the single-sheet reader and stopped.",
        "The [interruption](runs/layercpu.0000.jsonl) and [original inputs](configs/layercpu.json)",
        "are preserved. The repeated case changed only the routing. Both",
        "devices passed after correction. No lost candidates or a continuous",
        "collision guarantee can be inferred from the pass count alone.",""]
    (E/"layer.md").write_text("\n".join(notes+device_report(rows)+sources(g))+"\n")


if __name__=="__main__":
    with Budget().reserve(8_000_000):
        main()
