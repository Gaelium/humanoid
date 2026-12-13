"""F39m. Present the failed shoe shapes and the new passive fit check."""
from collections import Counter
from matplotlib.patches import Rectangle
from robot.storage import Budget
from robot import follower_fit as f
from scripts import follower_trials as trials
from scripts.cloth_report import groups,sources,write_table,style,save,E,plt,COLORS

INPUTS="follower"


def results(g):
    data=g[INPUTS]
    pair=trials.selected(data)
    assert [r["case"] for r in pair]==[81,171]
    out=[]
    for r in data:
        c=r["initial"]
        m=r["metrics"]
        k=c["track"]
        row=dict(id=r["id"],case=r["case"],track=("primary","secondary")[k],
                 thickness_mm=c["thickness"],length_mm=c["length"],inner_mm=c["inner"],
                 allowance_um=c["error_um"],selected=int(r in pair),
                 passed=int(not r["events"]),failed_corners=m["failed"],
                 issues=" ".join(r["events"]),critical=m["limiting"],
                 head_mm=m["head"],end_mm=m["end"])
        for name,(low,high) in m["limits"].items():
            unit="deg" if name.endswith("_angle") else "mm"
            row[name+"_low_"+unit]=low
            row[name+"_high_"+unit]=high
        row.update({name+"_margin_mm":v for name,v in m["margins"].items()})
        out.append(row)
    return out


def plot(g):
    data=results(g)
    fig,axs=plt.subplots(1,2,figsize=(10.6,5.15),sharey=True)
    fig.subplots_adjust(left=.17,right=.973,bottom=.222,top=.72,wspace=.12)
    fig.text(.039,.912,"Only the longest, thickest shoe retains a shared allowance",size=16,weight="bold")
    fig.text(.04,.843,"Maximum passing dimensional error, ±µm     /     2,048 pin and part sign assignments per cell and error level",size=10)
    names={0:"nominal",15:"15",25:"25",None:"×"}
    fill={0:"#c8dbe7",15:"#147969",25:"#0a524c",None:"#f5ece7"}
    order=[(t,l) for l in f.LENGTHS for t in f.SIZES]
    for k,ax in enumerate(axs):
        ax.set_title(["Primary track","Secondary track"][k],loc="left",pad=9)
        ax.set_xlim(0,3)
        ax.set_ylim(6,0)
        ax.set_xticks([.5,1.5,2.5],[f"{i:.2f}" for i in f.NECKS[k]])
        ax.set_xlabel("Inner shoulder offset (mm)")
        ax.set_yticks([j+.5 for j in range(6)],[f"{t:.2f} × {l:.2f}" for t,l in order])
        if k==0:
            ax.set_ylabel("Thickness × length (mm)")
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0)
        for j in range(6):
            for i in range(3):
                subset=data[90*k+30*(j%3)+15*(j//3)+5*i:][:5]
                assert all((r["thickness_mm"],r["length_mm"])==order[j]
                           and r["inner_mm"]==f.NECKS[k][i] for r in subset)
                best=max([r["allowance_um"] for r in subset if r["passed"]],default=None)
                take=any(r["selected"] for r in subset)
                ax.add_patch(Rectangle((i+.02,j+.04),.96,.92,facecolor=fill[best],
                              edgecolor="#efaf41" if take else "none",linewidth=3))
                label=names[best]
                ax.text(i+.5,j+.5,label,ha="center",va="center",weight="bold",
                        color="white" if best else "#9d4324" if best is None else "#294a60")
    fig.text(.04,.041,"×   Fails even at zero part error       •       Fixed pin errors still apply       •       Gold outlines share the selected ±15 µm limit",size=9)
    save(fig,"follower")


def report(g):
    d=g[INPUTS]
    pairs=list(trials.combinations(d))
    good=Counter(r["initial"]["error_um"] for r in d if not r["events"])
    shared=Counter(a["initial"]["error_um"] for a,b in pairs)
    x,y=trials.selected(d)
    rows=[
        "# Can a loose follower turn over?","","The original shoe can rotate through a right angle in the",
        "5.30 mm closed channel, even at nominal dimensions. The",
        "4.88 × 1.00 mm diagonal is 0.319 mm too short to block it.",
        "Across the 4.90 mm slot the excess is just 0.003 mm.",
        "A ±15 µm allowance permits rotation there as well. This",
        "geometric freedom could let an unloaded part tip during",
        "assembly or a reversal. We have no observation of tipping.","",
        "![Maximum retained error for each shoe and neck](figures/follower.svg)","",
        "| Part allowance (±µm) | Passing single tracks / 36 | Compatible pairs / 54 |",
        "|---:|---:|---:|",*(f"| {e} | {good[e]} | {shared[e]} |" for e in f.ERRORS),"",
        "In each cell we assign signs to 11 independent errors. The pin",
        "radius and orbit retain their ±5 and ±50 µm allowances even at",
        "zero part error. These counts include duplicated corners at zero.",
        "They measure design coverage, with no process yield implied.","",
        "## What the longer shoe changes","",
        "A common 1.50 × 4.80 × 5.18 mm block with inner offsets",
        "1.80 and 2.15 mm retains ±15 µm on both tracks. The end",
        "wall moves out by 0.50 mm. At the least favorable dimensions",
        "the total sliding gaps are 0.070 mm across and 0.090 mm in",
        "depth. In a straight section first contact from centered",
        "rotation occurs at 2.88–6.06° and 3.85–7.53° respectively.",
        "The simple planar checks allow skew and wedging before contact.",
        "They omit combined rotations, shaft play, bending, surface",
        "finish, spring end geometry and running friction.","",
        "| Selected record | Pin gap min (mm) | Inner lip min (mm) | Wall min (mm) | Solid reserve (mm) | Engagement range (mm) |",
        "|---|---:|---:|---:|---:|---:|"]
    for r in (x,y):
        m=r["metrics"]
        a=m["margins"]
        low,high=m["limits"]["trigger"]
        pin=min(v for k,v in a.items() if k.startswith("pin_"))+.05
        rows.append(f'| {r["id"]} | {pin:.4f} | {a["lip_inner"]+.1:.4f} | {a["wall"]+1:.4f} | {a["solid"]:.4f} | {low:.5f}–{high:.5f} |')
    rows.extend(["","The primary contact timing clears its ±15 µm target by only",
        "1.10 µm of equivalent rack travel. The seat can still be",
        "45 µm short or long along the track before any error in coil",
        "length. Positive space can delay force onset. A short seat can",
        "preload the shoe. Measure those effects before committing to",
        "a drum. No load capacity, release or endurance is established.","",
        "## Lowest-cost discriminating check","",
        "Use the [unpowered strip](../hardware/cad/strip.md) to compare",
        "both shoe shapes in the same process. Check fit controls first.",
        "The [CAD record](../hardware/cad/strip.json) contains eight",
        "solid and mesh checks, four pairs of left and right slot checks,",
        "36 sampled pin poses and deliberate depth and width interference.",
        "Parts are local. No physical coupon has been made or measured.","",
        "[All 180 comparisons](follower.csv) include margins relative to",
        "the [registered thresholds](../paper/experiments.md). A 90° entry",
        "means no rotational obstruction in the plane. A zero angle",
        "means the initial projection fills or exceeds the gap.","",
        "```sh",x["replay"],y["replay"],"python -m scripts.follower_report","```","",
        *sources(g),""])
    return "\n".join(rows)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        write_table(E/"follower.csv",results(g))
        style()
        plot(g)
        (E/"follower.md").write_text(report(g))
