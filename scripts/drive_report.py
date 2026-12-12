"""F2d–F3. Compute direction errors, matched drive screens and holdout statistics."""
from collections import Counter
import math

import numpy as np
from scripts.floor_report import E,data,plt,style
from robot.storage import Budget


def wilson(good,total):
    if total == 0:
        return "n/a"
    z = 1.95996398454
    p = good/total
    mid = (p+z*z/(2*total))/(1+z*z/total)
    radius = z*math.sqrt((p*(1-p)+z*z/(4*total))/total)/(1+z*z/total)
    return f"{max(0,mid-radius):.1%}–{min(1,mid+radius):.1%}"


def score(rows):
    n = len(rows)
    good = sum(r["outcome"]=="pass" for r in rows)
    return f"{good}/{n}"


def main():
    style()
    lines = ["# F2d and F3 · drive choice and directional repeatability", "",
             "Compare the [two costed configurations](../hardware/BOM.md). Nominal drives use estimated",
             "output limits. See [registry](../paper/experiments.md).", "",
             "| Development condition | Belt | CAN |","|---|---:|---:|"]
    for label, name, filt in [
        ("Nominal motion screens","sizing",lambda r: not r["initial"]["stress"]),
        ("Stress screens","sizing",lambda r: r["initial"]["stress"]),
        ("Prepared floor strokes","floordrives",lambda r: True),
        ("Initial reversal tests","precision",lambda r: True),
        ("Direct correction","centering",lambda r: True),
        ("Filtered correction","filtered",lambda r: True)]:
        lines.append(f"| [{label}](runs/{name}.0000.jsonl) | "+" | ".join(
            score([r for r in data(name) if r["design"]==d and filt(r)]) for d in ("belt","can"))+" |")
    lines += ["", "## Stick force and timing · belt", "", "Numbers are maximum RMS demand divided by assumed rating. Bold means every gate passed.",
              "", "| Duration | High hand | 10 N | 15 N | 20 N |","|---|---|---|---|---|"]
    for t in (1.5,2,2.5):
        for swap in (False,True):
            rows = [r for r in data("duty") if r["initial"]["tempo"]==t and r["initial"]["swap"]==swap]
            entries = [f"{r['metrics']['duty_ratio']:.3f}" for r in rows]
            cells = [f"**{s}**" if r["outcome"]=="pass" else s for s,r in zip(entries,rows)]
            lines.append(f"| {6.7*t:.2f} s | {'Right' if swap else 'Left'} | "+" | ".join(cells)+" |")
    hold = data("holdposition")
    assert len(hold)==100 and len({r["seed"] for r in hold})==100
    lines += ["", "## F3b-1 · fresh position resets", "",
              "Each reset comprises 20 opposite-direction approaches with a 0.5 kg load and",
              "alternating ±6 N. The belt controller receives delayed, noisy, quantized",
              "relative position, with no external wrench feedforward. Interval unit is",
              "the reset. No retries, interventions or exclusions. This does not test image",
              "detection, dish retention, collisions during transfer or heat.", "",
              "| Observation | Pass | Wilson 95% | Worst opposed mm | Worst error mm | Settling s | Drift mm |",
              "|---|---|---|---:|---:|---:|---:|"]
    for label, group in [("Nominal",[r for r in hold if not r["initial"]["stress"]]),
                         ("Stress",[r for r in hold if r["initial"]["stress"]]),("Pooled",hold)]:
        good = sum(r["outcome"]=="pass" for r in group)
        vals = [max(r["metrics"][k] for r in group) for k in
                ("opposed_mm","error_mm","settle_s","drift_mm")]
        lines.append(f"| {label} | {score(group)} | {wilson(good,len(group))} | "+
                     " | ".join(f"{val:.3f}" for val in vals)+" |")
    worst = max(hold,key=lambda r:r["metrics"]["error_mm"])
    lines += ["",f"Worst final error in `{worst['id']}`. [Held-out rows](runs/holdposition.0000.jsonl),",
              "[force sweep](runs/duty.0000.jsonl), [analysis](../scripts/drive_report.py).",""]
    (E/"drives.md").write_text("\n".join(lines))
    fig,(a,b) = plt.subplots(1,2,figsize=(10.8,4.2))
    fig.subplots_adjust(left=.08,right=.97,top=.81,bottom=.16,wspace=.25)
    names=["Unloaded","Loaded","85% feed","Marker loop"]
    for j,(drive,col) in enumerate([("belt","#097568"),("can","#4164a9")]):
        raw = [r for r in data("precision") if r["design"]==drive]
        fil = [r for r in data("filtered") if r["design"]==drive]
        a.bar(np.arange(4)+(j-.5)*.35,[r["metrics"]["opposed_mm"] for r in [raw[0],raw[2],raw[3],fil[0]]],
              width=.33,label=drive.upper(),color=col)
    a.set_xticks(range(4),names)
    a.set_ylabel("Opposing approach spread (mm)")
    a.axhline(4,color="#aa4c2d",ls="--")
    a.legend(frameon=False)
    a.set_title("A    Matched development cases",loc="left")
    for stress,color in [(False,"#097568"),(True,"#b05526")]:
        errors = sorted(r["metrics"]["error_mm"] for r in hold if r["initial"]["stress"]==stress)
        b.step(errors,np.arange(1,len(errors)+1)/len(errors),color=color,where="post",
               label="Delayed + dropout" if stress else "Nominal")
    b.set_xlim(0,8.25)
    b.axvline(8,color="#aa4c2d",ls="--")
    b.set_xlabel("Worst final error in one reset (mm)")
    b.set_ylabel("Cumulative fraction")
    b.set_title("B    Belt, 100 held-out resets",loc="left")
    b.legend(loc="lower right",frameon=False)
    fig.text(.05,.936,"Loaded approach tests     /     MuJoCo, simulated wrist marker, no free dish",fontsize=14,weight="bold")
    path = E/"figures"/"position.svg"
    fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        main()
