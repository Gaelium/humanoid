"""F1c–i. Count every planned cell, with assistance labeled explicitly."""
from collections import Counter

import numpy as np
from scripts.floor_report import E, data, plt, style
from robot.storage import Budget


def count(rows):
    return sum(r["outcome"] == "pass" for r in rows)


def generate():
    names = ("preload","styles","swiffer","edge","bias","slow","bevel","steer","mirror",
             "advance","steercheck","geometry")
    out = ["# F1c–i · adapting the stroke", "",
           "Prepared starts, development simulation. Every run starts with the tool between open fingers.",
           "Variants of the same maneuver are correlated. These grids do not estimate household reliability.",
           "", "| Input | Pass / total | Failure flags (overlap) |","|---|---|---|"]
    for name in names:
        rows = data(name)
        flags = Counter(e for r in rows for e in r["events"])
        out.append(f"| [{name}](../scenes/{name}.json) | {count(rows)} / {len(rows)} | "+
                   ", ".join(f"{key} {n}" for key,n in flags.most_common())+" |")
    out += ["","## Sensitivity and grip geometry","",
            "All stick rows below use a 420 mm grip spread. Each bias cell combines two timesteps,",
            "three contact times and three load settings (2, 10, 15 N). Each geometry cell",
            "combines those three loads and three pad friction estimates at 2 mm bias and 10.05 s.", "",
            "| Stroke | 0 mm down | 2 mm down | 5 mm down |","|---|---|---|---|"]
    for name, speed in (("bias", "6.70"),("slow","10.05")):
        out.append(f"| {speed} s | "+" | ".join(str(count([r for r in data(name)
                   if r["initial"]["down"]==d]))+"/18" for d in (0,.002,.005))+" |")
    out += ["","| Upper station | 18 mm | 23 mm | 32 mm | 38 mm | 46 mm |","|---|---|---|---|---|---|"]
    grid = np.zeros((3,5))
    for i,g in enumerate([.85,.97,1.02]):
        for j,d in enumerate([.018,.023,.032,.038,.046]):
            rows = [r for r in data("geometry") if r["initial"]["grip"]==g and r["initial"]["diameter"]==d]
            assert len(rows)==9
            grid[i,j] = count(rows)
        out.append(f"| {g:g} m | " + " | ".join(f"{int(x)}/9" for x in grid[i])+" |")
    out += ["", "## Mop assistance", "",
            "F1e uses the ordinary turn. F1i uses extra shaft yaw, reversed hand order, slower motion and",
            "160 mm extra base travel, with stricter speed and stop-clearance criteria. Compare only",
            "within a protocol. A flat trial still has a friction transition.", "",
            "| Protocol | Surface | Steering | Pass / total |","|---|---|---|---|"]
    for group in ("bevel","steercheck"):
        rows = data(group)
        categories = {}
        for r in rows:
            c = r["initial"]
            desc = ("flat" if c["rise"]==0 else "bevel" if c.get("ramp") else "4 mm square",
                    "return spring" if c.get("swivel") else "free swivel")
            categories.setdefault(desc,[]).append(r)
        for (surf, assist), subset in sorted(categories.items()):
            out.append(f"| {group} | {surf} | {assist} | {count(subset)} / {len(subset)} |")
    out += ["", "All [records](runs) and [inputs](configs) are grouped by batch name. The 135-case",
            "geometry output uses two shards. [Script](../scripts/extension_report.py).", ""]
    (E/"extension.md").write_text("\n".join(out))
    style()
    fig, (a,b) = plt.subplots(1, 2, figsize=(10.8,4.2),gridspec_kw={"width_ratios":[1.1,1]})
    fig.subplots_adjust(left=.08,right=.965,bottom=.18,top=.78,wspace=.35)
    a.imshow(grid, vmin=0, vmax=9, cmap="GnBu",aspect="auto")
    a.set_xticks(range(5), [18,23,32,38,46])
    a.set_yticks(range(3), [850,970,1020])
    a.set_xlabel("Shaft diameter (mm)")
    a.set_ylabel("Upper station (mm)")
    for (i,j), val in np.ndenumerate(grid):
        a.text(j,i,f"{val:.0f}/9",ha="center",va="center",color="white" if val>6 else "#162c36")
    a.set_title("A    Stick   /   passes at 10.05 s",loc="left",pad=12)
    b.set_title("B    Swiffer   /   stock swivel, 5 N",loc="left",pad=12)
    for rise, label, color in ((0,"Level","#14796a"),(.004,"4 mm bevel","#a34b27")):
        subset=[r for r in data("steercheck") if r["initial"]["rise"]==rise
                and r["initial"]["resistance"]==5 and r["initial"]["dt"]==.001]
        x = [r["initial"]["lead"] for r in subset]
        y = [r["metrics"]["turn_deg"] for r in subset]
        b.plot(x,y,c=color,label=label,lw=2)
        for xx,yy,r in zip(x,y,subset):
            b.scatter(xx,yy,c=color,s=60,marker="o" if r["outcome"]=="pass" else "x")
    b.axhline(10, ls="--", lw=1.2, c="#7b8187")
    b.set_ylabel("Maximum head turn (degrees)")
    b.set_xlabel("Added shaft yaw (rad)")
    b.legend(frameon=False,loc="upper left")
    fig.text(.06,.94, "Prepared starts    /    Each point is a simulated case. Crosses flag a failed gate, including swivel clearance.",fontsize=11)
    path = E/"figures"/"extension.svg"
    fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__ == "__main__":
    with Budget().reserve(10_000_000):
        generate()
