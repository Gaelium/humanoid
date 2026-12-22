"""Cost model of the Fable review: totals and tables computed from ``fable/design/bom.json``.

Desk study only. Every price is an estimate until a supplier quotation exists; nothing was bought.
The JSON is the source of truth. ``python -m fable.cost`` prints the option totals,
``python -m fable.cost --write`` recomputes the stored totals and refreshes the generated table
blocks of ``FABLE_COST.md`` (the text between ``<!-- cost:NAME -->`` and ``<!-- /cost:NAME -->``).
"""
import argparse
import json
import math
import re
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BOM = ROOT / "fable" / "design" / "bom.json"
DOC = ROOT / "FABLE_COST.md"
CLASSES = ("public_listing", "catalogue_estimate", "guess")
LEVELS = ("low", "expected", "high")
D = Decimal
CENT = D("0.01")


def load(path=BOM):
    return json.loads(Path(path).read_text())


def cents(x):
    return D(str(x)).quantize(CENT, rounding=ROUND_HALF_UP)


def usd(x, places=2):
    q = cents(x) if places == 2 else D(str(x)).quantize(D(1), rounding=ROUND_HALF_UP)
    return f"${q:,.{places}f}"


def qty(line, config):
    return D(str(line.get("qty", {}).get(config, 0)))


def text(q):
    q = D(str(q))
    return str(int(q)) if q == q.to_integral_value() else f"{q.normalize():f}"


def total(bom, config):
    """Low, expected and high totals of one configuration, in exact cents.

    Merchandise is every line with a quantity in the configuration except the logistics lines;
    sales tax applies to merchandise only. Low and high sum the per-line bounds (a bracket, not a
    confidence interval). ``independent`` is the half-width that results if the per-line errors
    were independent (root sum of squares), reported beside the bracket for scale.
    """
    rate = D(str(bom["assumptions"]["sales_tax_rate"]))
    out = {}
    lines = [x for x in bom["lines"] if qty(x, config)]
    for level in LEVELS:
        goods = sum((qty(x, config) * D(str(x["unit_usd"][level])) for x in lines if x["subsystem"] != "logistics"), D(0))
        freight = sum((qty(x, config) * D(str(x["unit_usd"][level])) for x in lines if x["subsystem"] == "logistics"), D(0))
        rework = sum((qty(x, config) * D(str(x["unit_usd"][level])) for x in lines if x["subsystem"] == "allowance"), D(0))
        tax = cents(goods * rate)
        out[level] = dict(merchandise=str(cents(goods)), tax=str(tax), logistics=str(cents(freight)),
                          total=str(cents(goods) + tax + cents(freight)), of_which_rework=str(cents(rework)))
    up = math.sqrt(sum(float(qty(x, config) * (D(str(x["unit_usd"]["high"])) - D(str(x["unit_usd"]["expected"])))) ** 2
                       for x in lines))
    down = math.sqrt(sum(float(qty(x, config) * (D(str(x["unit_usd"]["expected"])) - D(str(x["unit_usd"]["low"])))) ** 2
                         for x in lines))
    scale = float(1 + rate)
    out["independent"] = dict(minus=str(cents(down * scale)), plus=str(cents(up * scale)))
    out["lines"] = len(lines)
    by = {}
    for x in lines:
        by[x["source_class"]] = by.get(x["source_class"], D(0)) + qty(x, config) * D(str(x["unit_usd"]["expected"]))
    out["expected_by_source_class"] = {k: str(cents(by.get(k, 0))) for k in CLASSES}
    return out


def subsystems(bom, config):
    out = {}
    for x in bom["lines"]:
        if qty(x, config):
            out[x["subsystem"]] = out.get(x["subsystem"], D(0)) + qty(x, config) * D(str(x["unit_usd"]["expected"]))
    return {k: cents(v) for k, v in out.items()}


def checkpoint(bom):
    """The checkpoint's own most favourable complete figure, recomputed from the stored checkpoint columns."""
    c = bom["checkpoint"]
    goods = sum((D(str(x["checkpoint"]["qty"])) * D(str(x["checkpoint"]["unit_usd"])) for x in bom["lines"] if x.get("checkpoint")),
                D(0))
    return dict(merchandise=goods, total=cents(goods * (1 + D(str(c["sales_tax_rate"]))) + D(str(c["freight_usd"]))))


def totals(bom):
    return {name: total(bom, name) for name in bom["configurations"]}


def swing(bom, config, ids):
    lines = {x["id"]: x for x in bom["lines"]}
    return sum((qty(lines[i], config) * (D(str(lines[i]["unit_usd"]["high"])) - D(str(lines[i]["unit_usd"]["low"]))) for i in ids),
               D(0))


# ---------------------------------------------------------------------------------------------
# Tables
def source(x):
    if x.get("url"):
        host = re.sub(r"^https?://(www\.)?", "", x["url"]).split("/")[0]
        return f"[{host}]({x['url']}), {x['checked']}"
    return x.get("checked", "")


def band(x):
    u = x["unit_usd"]
    return f"{usd(u['low'])} / {usd(u['expected'])} / {usd(u['high'])}"


def table_checkpoint(bom):
    rows = ["| # | Subsystem | Checkpoint line | Qty | Checkpoint each | Checkpoint extended | Checkpoint basis | "
            "Independent each: low / expected / high | Independent extended | Class | Source and date |",
            "|---|---|---|---:|---:|---:|---|---|---:|---|---|"]
    mine = D(0)
    for x in bom["lines"]:
        c = x.get("checkpoint")
        if not c:
            continue
        n, each = D(str(c["qty"])), D(str(c["unit_usd"]))
        ext = n * D(str(x["unit_usd"]["expected"]))
        mine += ext
        rows.append(f"| {x['id']} | {x['subsystem']} | {x['line']} | {text(n)} | {usd(each)} | {usd(n * each)} | {c['basis']} | "
                    f"{band(x)} | {usd(ext)} | {x['source_class']} | {source(x)} |")
    c, ck = bom["checkpoint"], checkpoint(bom)
    rate = D(str(c["sales_tax_rate"]))
    rows.append(f"| | | **Merchandise** | | | **{usd(ck['merchandise'])}** | | | **{usd(mine)}** | | |")
    rows.append(f"| | | Tax at {rate * 100:.0f} % | | | {usd(ck['merchandise'] * rate)} | | | {usd(mine * rate)} | | |")
    rows.append(f"| | | Freight as the checkpoint assumed | | | {usd(c['freight_usd'])} | | | {usd(c['freight_usd'])} | | |")
    rows.append(f"| | | **Total** | | | **{usd(ck['total'])}** | | | "
                f"**{usd(cents(mine * (1 + rate)) + D(str(c['freight_usd'])))}** | | |")
    return "\n".join(rows)


def table_added(bom):
    names = [n for n in bom["configurations"] if n != "R"]
    rows = ["| # | Subsystem | Line not in the checkpoint bill | " + " | ".join(f"Qty {n}" for n in names) +
            " | Each: low / expected / high | Class | Source and date | Note |",
            "|---|---|---|" + "---:|" * len(names) + "---|---|---|---|"]
    for x in bom["lines"]:
        if x.get("checkpoint"):
            continue
        rows.append(f"| {x['id']} | {x['subsystem']} | {x['line']} | " + " | ".join(text(qty(x, n)) for n in names) +
                    f" | {band(x)} | {x['source_class']} | {source(x)} | {x['note']} |")
    return "\n".join(rows)


def table_notes(bom):
    rows = ["| # | Independent judgement of the checkpoint line |", "|---|---|"]
    rows += [f"| {x['id']} | {x['note']} |" for x in bom["lines"] if x.get("checkpoint")]
    return "\n".join(rows)


def table_options(bom):
    t = totals(bom)
    names = list(bom["configurations"])
    target = D(str(bom["assumptions"]["target_usd"]))
    rows = ["| | " + " | ".join(f"{n} · {bom['configurations'][n]['title']}" for n in names) + " |",
            "|---|" + "---:|" * len(names)]

    def row(label, f):
        rows.append(f"| {label} | " + " | ".join(f(t[n]) for n in names) + " |")

    row("Lines with a quantity", lambda r: str(r["lines"]))
    row("Merchandise, expected", lambda r: usd(r["expected"]["merchandise"]))
    row("of which assembly consumables and first-build rework", lambda r: usd(r["expected"]["of_which_rework"]))
    row(f"Tax at {D(str(bom['assumptions']['sales_tax_rate'])) * 100:.0f} %, expected", lambda r: usd(r["expected"]["tax"]))
    row("Freight and duty allowance, expected", lambda r: usd(r["expected"]["logistics"]))
    row("**Total, low**", lambda r: f"**{usd(r['low']['total'])}**")
    row("**Total, expected**", lambda r: f"**{usd(r['expected']['total'])}**")
    row("**Total, high**", lambda r: f"**{usd(r['high']['total'])}**")
    row("Expected total against USD 2,500", lambda r: f"{D(r['expected']['total']) - target:+,.2f}")
    row("Band if line errors were independent", lambda r: f"-{usd(r['independent']['minus'])} / +{usd(r['independent']['plus'])}")
    for k in CLASSES:
        row(f"Expected merchandise and freight from class {k}", lambda r, k=k: usd(r["expected_by_source_class"][k]))
    return "\n".join(rows)


def table_subsystems(bom):
    names = list(bom["configurations"])
    per = {n: subsystems(bom, n) for n in names}
    order = []
    for x in bom["lines"]:
        if x["subsystem"] not in order:
            order.append(x["subsystem"])
    rows = ["| Subsystem, expected, before tax | " + " | ".join(names) + " |", "|---|" + "---:|" * len(names)]
    for s in order:
        rows.append(f"| {s} | " + " | ".join(usd(per[n].get(s, 0)) for n in names) + " |")
    rows.append("| **Sum** | " + " | ".join(f"**{usd(sum(per[n].values(), D(0)))}**" for n in names) + " |")
    return "\n".join(rows)


def table_unknowns(bom):
    names = [n for n in bom["configurations"] if n != "R"]
    rows = ["| Rank | Unknown | Lines | " + " | ".join(f"High minus low in {n}" for n in names) + " | What settles it |",
            "|---|---|---|" + "---:|" * len(names) + "---|"]
    ranked = sorted(bom["unknowns"], key=lambda u: -swing(bom, bom["assumptions"]["rank_unknowns_on"], u["lines"]))
    for i, u in enumerate(ranked, 1):
        rows.append(f"| {i} | {u['name']} | {', '.join(u['lines'])} | " +
                    " | ".join(usd(swing(bom, n, u["lines"])) for n in names) + f" | {u['settled_by']} |")
    return "\n".join(rows)


def table_cuts(bom):
    config = bom["assumptions"]["cuts_apply_to"]
    rate = 1 + D(str(bom["assumptions"]["sales_tax_rate"]))
    lines = {x["id"]: x for x in bom["lines"]}
    left = D(total(bom, config)["expected"]["total"])
    rows = [f"| Cut from {config} | Lines | Expected saving with tax | Expected total after this and the cuts above | What it gives up |",
            "|---|---|---:|---:|---|", f"| none | | | {usd(left)} | |"]
    for c in bom["cuts"]:
        saving = cents(sum((qty(lines[i], config) * D(str(lines[i]["unit_usd"]["expected"])) for i in c["lines"]), D(0)) * rate)
        left -= saving
        rows.append(f"| {c['name']} | {', '.join(c['lines'])} | {usd(saving)} | {usd(left)} | {c['gives_up']} |")
    return "\n".join(rows)


def table_increments(bom):
    rate = 1 + D(str(bom["assumptions"]["sales_tax_rate"]))
    lines = {x["id"]: x for x in bom["lines"]}
    rows = ["| Step | From | To | Lines that change | Expected change with tax | Why |", "|---|---|---|---|---:|---|"]
    for c in bom["increments"]:
        taxed = sum(((qty(lines[i], c["to"]) - qty(lines[i], c["from"])) * D(str(lines[i]["unit_usd"]["expected"]))
                     * (1 if lines[i]["subsystem"] == "logistics" else rate) for i in c["lines"]), D(0))
        shown = ", ".join(c["lines"]) if len(c["lines"]) <= 8 else f"{len(c['lines'])} lines"
        rows.append(f"| {c['name']} | {c['from']} | {c['to']} | {shown} | {cents(taxed):+,.2f} | {c['why']} |")
    return "\n".join(rows)


def table_sources(bom):
    rows = ["| Source | Checked | What it gave | Used for |", "|---|---|---|---|"]
    rows += [f"| {s['url']} | {s['checked']} | {s['finding']} | {s['used_for']} |" for s in bom["sources"]]
    return "\n".join(rows)


TABLES = dict(checkpoint=table_checkpoint, notes=table_notes, added=table_added, options=table_options,
              subsystems=table_subsystems, unknowns=table_unknowns, cuts=table_cuts, increments=table_increments, sources=table_sources)
BLOCK = re.compile(r"<!-- cost:(\w+) -->\n(?:(.*?)\n)?<!-- /cost:\1 -->", re.S)


def blocks(doc=DOC):
    return {m.group(1): m.group(2) or "" for m in BLOCK.finditer(Path(doc).read_text())}


def refresh(bom_path=BOM, doc=DOC):
    bom = load(bom_path)
    bom["totals"] = totals(bom)
    bom["checkpoint"]["total_usd"] = str(checkpoint(bom)["total"])
    Path(bom_path).write_text(json.dumps(bom, indent=1, ensure_ascii=False) + "\n")
    if Path(doc).exists():
        s = Path(doc).read_text()
        s = BLOCK.sub(lambda m: f"<!-- cost:{m.group(1)} -->\n{TABLES[m.group(1)](bom)}\n<!-- /cost:{m.group(1)} -->", s)
        Path(doc).write_text(s)
    return bom


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--write", action="store_true", help="store totals in the JSON and refresh the tables of FABLE_COST.md")
    a = p.parse_args()
    bom = refresh() if a.write else load()
    print(f"checkpoint, as its scripts compute it: {usd(checkpoint(bom)['total'])}")
    for name, r in totals(bom).items():
        print(f"{name} {bom['configurations'][name]['title']}: low {usd(r['low']['total'])}, "
              f"expected {usd(r['expected']['total'])}, high {usd(r['high']['total'])} ({r['lines']} lines)")


if __name__ == "__main__":
    main()
