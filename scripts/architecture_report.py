"""F2 public matrix and paired outcomes."""
from collections import Counter

from matplotlib.colors import ListedColormap
import numpy as np

from scripts.floor_report import E, data, plt, style
from robot.storage import Budget


def main():
    style()
    variants = ["architecture","fixture","structure","retimed"]
    designs = ["aha","twin","boom","serial"]
    names = ["Aha estimate","Twin","Boom","Serial"]
    tasks = ["vacuum","swiffer","counter","load","unload","door","rack","sink","fold"]
    lines = ["# F2 · analytical screen", "",
             "Each cell counts feasible paths out of nine. Left of the slash is nominal, right is stress.",
             "All paths use assumed actuator budgets. These are necessary conditions only.", "",
             "| Package | Aha estimate | Twin | Boom | Serial |","|---|---|---|---|---|"]
    fig,axs = plt.subplots(1,2,figsize=(10.5,5))
    fig.subplots_adjust(left=.13,right=.96,top=.81,bottom=.12,wspace=.44)
    for variant in variants:
        rows = data(variant)
        results = {(r["design"],r["initial"]["task"],r["initial"]["stress"]):r for r in rows}
        assert len(results)==72
        for task in tasks:
            for high in (False,True):
                assert len({results[(d,task,high)]["assets_sha256"] for d in designs})==1
        counts = Counter((r["design"],r["initial"]["stress"]) for r in rows if r["outcome"]=="pass")
        lines.append(f"| [{variant}](runs/{variant}.0000.jsonl) | "+" | ".join(
            f"{counts[d,False]} / {counts[d,True]}" for d in designs)+" |")
        if variant in ("architecture","retimed"):
            final = variant=="retimed"
            ax = axs[int(final)]
            a = np.array([[sum(results[d,t,h]["outcome"]=="pass" for h in [False,True])
                           for d in designs] for t in tasks])
            ax.imshow(a,cmap=ListedColormap(["#f6dad2","#f8e9bd","#afdfce"]),aspect="auto",vmin=0,vmax=2)
            ax.set_xticks(range(4),names,fontsize=9)
            ax.set_yticks(range(9),[s.title() for s in tasks])
            ax.set_title("B    Fixtures, revised axes and timing" if final else "A    Direct approach",
                         loc="left",pad=10)
            for (i,j),v in np.ndenumerate(a):
                ax.text(j,i,["0","1","2"][v],ha="center",va="center",weight="bold")
    lines += ["","## Failures after retiming","","N and S mark nominal and stress. A dash means both passed.",
              "","| Task | "+" | ".join(names)+" |","|---|---|---|---|---|"]
    for t in tasks:
        row = []
        for d in designs:
            flags = [("S " if high else "N ")+", ".join(results[d,t,high]["events"])
                     for high in (False,True) if results[d,t,high]["outcome"]!="pass"]
            row.append("<br>".join(flags) or "–")
        lines.append("| "+t+" | "+" | ".join(row)+" |")
    lines += ["","[Conditions and limitations](../design/comparison.md) · [source](../robot/architecture.py) · [generator](../scripts/architecture_report.py)",""]
    fig.text(.03,.94,"Task paths inside modeled limits   /   0, 1 or 2 load cases per cell   •   analytical screen",fontsize=14,weight="bold")
    fig.text(.13,.02,"Stress increases external loads and directional play, and derates stiffness and sustained effort. Neither pose screen proves a grasp.",fontsize=9)
    path = E/"figures"/"architecture.svg"
    fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)
    (E/"architecture.md").write_text("\n".join(lines))


if __name__ == "__main__":
    with Budget().reserve(10_000_000):
        main()
