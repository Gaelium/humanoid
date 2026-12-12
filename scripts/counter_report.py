"""F5. Aggregate pressure bands and spatial coverage, including failed grasps."""
import zlib

import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from scripts.floor_report import E, data, plt, style
from scripts.drive_report import score
from robot.storage import Budget


def mask(r):
    m = r["metrics"]
    stream = np.frombuffer(zlib.decompress(bytes.fromhex(m["map_bits"])),np.uint8)
    cells = np.unpackbits(stream)[:np.prod(m["map_shape"])].reshape(m["map_shape"])
    assert abs(cells.mean()-m["area"])<1e-6
    return cells


def rows(name,**where):
    return [r for r in data(name) if all(r["initial"].get(k)==v for k,v in where.items())]


def describe(label,group):
    assert group
    vals = [r["metrics"] for r in group]
    for r in group:
        mask(r)
    band,area,edge = [min(m[k] for m in vals) for k in ("pressure_band","area","edge")]
    corner = min(min(m["corners"]) for m in vals)
    peak,moved,duty = [max(m[k] for m in vals) for k in ("force_max_N","mug_mm","duty_ratio")]
    name = group[0]["batch"]
    return (f"| [{label}](runs/{name}.0000.jsonl) | {score(group)} | {band:.1%} | {area:.1%} | "
           f"{edge:.1%} | {corner:.1%} | {peak:.2f} | {moved:.2f} | {duty:.3f} |")


def table(groups):
    return ["| Group | Pass | In band | Area | Edge | Corner | Peak N | Cup mm | Duty |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|"] + [describe(title,g) for title,g in groups]


def maps(panels):
    style()
    cmap = LinearSegmentedColormap.from_list("passing",["#f2dfb6","#76c2bc","#175470"])
    fig,axs = plt.subplots(2,2,figsize=(10.4,6.8))
    fig.subplots_adjust(left=.078,right=.91,top=.83,bottom=.135,wspace=.22,hspace=.46)
    fig.text(.054,.94,"Countertop     /     Where did the pad scrub under load?",weight="bold",fontsize=14)
    fig.text(.054,.895,"Fraction of attempts with ≥20 mm loaded travel at each 5 mm cell. All trials shown, including collisions.",fontsize=10)
    for ax,(title,g) in zip(axs.flat,panels,strict=True):
        field = np.mean([mask(r) for r in g],axis=0)
        xoff = .29
        width = field.shape[1]*.005
        im = ax.imshow(field,extent=[xoff,xoff+width,.02,.34],origin="lower",cmap=cmap,
                       vmin=0,vmax=1,interpolation="nearest",rasterized=True)
        if "cup" in g[0]["initial"]:
            ax.add_patch(plt.Circle(g[0]["initial"]["cup"],.034,color="#ba4a28",fill=False,lw=2))
        ax.set_title(f"{title}   ·   {score(g)} passed",loc="left",fontsize=11)
        ax.set_yticks([.05,.15,.25])
    for ax in axs[1]:
        ax.set_xlabel("Depth from base (m)")
    for ax in axs[:,0]:
        ax.set_ylabel("Lateral (m)")
    cb = fig.colorbar(im,cax=fig.add_axes([.93,.175,.014,.62]))
    cb.set_ticks([0,.5,1],labels=["0%", "50%", "100%"])
    fig.text(.063,.03,"Red circle marks initial cup footprint. A covered cell can belong to a trial that spilled or exceeded a limit.",fontsize=9)
    dest = E/"figures"/"counter.svg"
    fig.savefig(dest,metadata={"Date":None})
    dest.write_text("\n".join(line.rstrip() for line in dest.read_text().splitlines())+"\n")
    plt.close(fig)


def main():
    nominal = [("Fixed height",rows("counter",feedback=False)),("Wrist trim",rows("counter",feedback=True))]
    stress = [(f"{k} N/m",rows("stiffpad",spring=k)) for k in (220,480)]
    obstacles = [(name+", "+kind,rows("vessel",feedback=fb,route=route))
                 for fb,name in [(False,"Fixed"),(True,"Feedback")]
                 for kind,route in [("straight","straight"),("detour","detour")]]
    lines = ["# F5 · pressure, contact travel and object avoidance", "",
             "Development trials with an initially free counter implement and an upright",
             "free cylinder. Counts require all registered gates from acquisition to",
             "retreat. Fractions show group minima. Last three columns are maxima.",
             "Peak load uses 25 ms means. Duty divides RMS effort by the design limit.",
             "Cup displacement includes any fall. A tipped vessel is a failure even if",
             "the pad still sweeps the work area.", "", "## Surface and approach", "",
             *table(nominal+stress), "", "## Obstructed path", "", *table(obstacles),""]
    maps(nominal+obstacles[-2:])
    lines += ["The [spatial comparison](figures/counter.svg) uses the binary",
              "coverage array stored in each eligible row. Decode the packed bits with",
              "[the report generator](../scripts/counter_report.py). Mechanics only.",
              "No claim of actual dirt removal or a fluid calculation.", ""]
    (E/"counter.md").write_text("\n".join(lines))


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        main()
