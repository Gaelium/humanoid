"""Markdown tables for ``FABLE_COMPARISON.md`` from a compact evidence export.

    python -m fable.report fxNAME            # reads fable/evidence/fxNAME.csv

Every figure is a count of credited attempts paired by request with the frozen
Codex row (``old_credited``) or, for fresh scenes, with the control run. The
export is the only input, so the tables can be regenerated from tracked files.
"""
import argparse
import csv
from math import comb
from pathlib import Path

from .compare import wilson

ROOT = Path(__file__).resolve().parent / "evidence"
CELLS = ("same", "item", "room", "both")
GROUP = {"same": "familiar", "item": "familiar", "room": "changed", "both": "changed"}
TASKS = ("cup", "mug", "bowl", "plate", "spoon", "scrubber", "palmbrush", "block", "bin", "rack", "sink",
         "shelf", "drawer", "cupboard", "handoff")


def rows(name):
    with open(ROOT / f"{name}.csv", newline="") as stream:
        out = list(csv.DictReader(stream))
    for r in out:
        r["new"] = r["credited"] in ("True", "1", "true")
        r["old"] = r["old_credited"] in ("True", "1", "true")
    return out


def sign_test(gain, loss):
    """Exact two-sided McNemar (sign) test on discordant pairs."""
    n = gain + loss
    if not n:
        return 1.
    tail = sum(comb(n, k) for k in range(min(gain, loss) + 1)) / 2. ** n
    return min(1., 2. * tail)


def interval(k, n):
    low, high = wilson(k, n)
    return f"{100 * low:.1f}–{100 * high:.1f} %"


def paired(sel):
    n = len(sel)
    new, old = sum(r["new"] for r in sel), sum(r["old"] for r in sel)
    gain = sum(r["new"] and not r["old"] for r in sel)
    loss = sum(r["old"] and not r["new"] for r in sel)
    return n, new, old, gain, loss


def bootstrap(sel, draws=10000, seed=20261213):
    """95 % interval of the paired difference in credited rate (new minus old), in points.

    Declared analysis: the resampling unit is the request (task, cell, seed), drawn with
    replacement inside each task-by-cell stratum, the same draw serving every mode."""
    import numpy as np
    rng = np.random.default_rng(seed)
    strata = {}
    for r in sel:
        unit = strata.setdefault((r["task"], r["cell"]), {}).setdefault(r["seed"], [0, 0])
        unit[0] += r["new"] - r["old"]
        unit[1] += 1
    total = np.zeros(draws)
    count = 0
    for units in strata.values():
        diff = np.array([u[0] for u in units.values()], dtype=float)
        count += sum(u[1] for u in units.values())
        total += diff[rng.integers(0, len(diff), (draws, len(diff)))].sum(axis=1)
    low, high = np.percentile(100. * total / count, [2.5, 97.5])
    return low, high


def summary(data, modes):
    out = ["| mode | rooms | Fable | Codex checkpoint | gained | lost | Fable 95 % interval | "
           "paired difference, 95 % bootstrap | sign test p |",
           "|---|---|---|---|---|---|---|---|---|"]
    for mode in modes:
        for group in ("familiar", "changed", "all"):
            sel = [r for r in data if r["mode"] == mode and (group == "all" or GROUP[r["cell"]] == group)]
            if not sel:
                continue
            n, new, old, gain, loss = paired(sel)
            p = sign_test(gain, loss)
            low, high = bootstrap(sel)
            out.append(f"| {mode} | {group} | {new}/{n} | {old}/{n} | {gain} | {loss} | {interval(new, n)} | "
                       f"{100 * (new - old) / n:+.1f} ({low:+.1f} to {high:+.1f}) points | "
                       f"{'< 0.001' if p < .001 else f'{p:.3f}'} |")
    return "\n".join(out)


def by_task(data, mode):
    tasks = [t for t in TASKS if any(r["task"] == t for r in data)]
    tasks += sorted({r["task"] for r in data} - set(tasks))
    out = [f"| task ({mode}) | " + " | ".join(CELLS) + " | familiar | changed |", "|---|" + "---|" * (len(CELLS) + 2)]
    total = {c: [0, 0, 0] for c in CELLS}
    for task in tasks:
        cells, groups = [], {"familiar": [0, 0, 0], "changed": [0, 0, 0]}
        for cell in CELLS:
            sel = [r for r in data if r["mode"] == mode and r["task"] == task and r["cell"] == cell]
            n, new, old, _, _ = paired(sel)
            cells.append(f"{new} / {old}" if n else "·")
            for store in (groups[GROUP[cell]], total[cell]):
                store[0] += new
                store[1] += old
                store[2] += n
        out.append(f"| {task} | " + " | ".join(cells) + " | "
                   + " | ".join(f"{g[0]} / {g[1]} of {g[2]}" for g in groups.values()) + " |")
    fam = [sum(total[c][i] for c in ("same", "item")) for i in range(3)]
    cha = [sum(total[c][i] for c in ("room", "both")) for i in range(3)]
    out.append("| **all** | " + " | ".join(f"**{total[c][0]} / {total[c][1]}**" for c in CELLS)
               + f" | **{fam[0]} / {fam[1]} of {fam[2]}** | **{cha[0]} / {cha[1]} of {cha[2]}** |")
    return "\n".join(out)


def stages(data, mode):
    """Where the attempts that were not credited stopped (Fable stage names)."""
    count = {}
    for r in data:
        if r["mode"] == mode and not r["new"]:
            key = (GROUP[r["cell"]], r["stage"] or "unknown")
            count[key] = count.get(key, 0) + 1
    names = sorted({k[1] for k in count})
    out = [f"| not credited ({mode}) | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for group in ("familiar", "changed"):
        out.append(f"| {group} | " + " | ".join(str(count.get((group, n), 0)) for n in names) + " |")
    return "\n".join(out)


def render(name):
    data = rows(name)
    modes = [m for m in ("M", "E", "A") if any(r["mode"] == m for r in data)]
    parts = [f"Source: `fable/evidence/{name}.csv` ({len(data)} attempts). Cells show Fable / Codex credited "
             f"attempts of 25 unless stated.", "", summary(data, modes)]
    for mode in modes:
        parts += ["", by_task(data, mode), "", stages(data, mode)]
    return "\n".join(parts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("name")
    print(render(parser.parse_args().name))
