"""Compare replanning the same complete machine with two F39f jaws."""
from .bom import D,H,read,usd,breakdown


def belt(pooled):
    old=read("parts.csv")[1:]+read("belt.csv")+read("holding.csv")
    for r in old:
        if pooled and "DM542T" in r["component"]:
            r["unit_usd"]="19.02"
        if pooled and "23HE30-2804S" in r["component"]:
            r["unit_usd"]="14.09"
    return old


def totals(pooled=True):
    rows=belt(pooled)
    freight=D(150 if pooled else 125)
    prior=breakdown(rows,shipping=freight)
    parts=[r for r in rows if not r["component"].startswith("Jaw racks")]
    bare=breakdown(parts,shipping=freight)
    assert prior["subtotal"]-bare["subtotal"]==D(34)
    assert all(bare[k]==prior[k] for k in ("safety","control","fixtures","lift","frame","power","base"))
    assert prior["arms"]==bare["arms"]+34
    new=read("jaws.csv")
    cases={}
    for name,excluded,extra in (("Distributor",("economy","bulk"),D(25)),
                                ("Economy",("guides","bearings"),D("5.90"))):
        active=[r for r in new if r["group"] not in excluded]
        d=breakdown(parts+active,shipping=freight+extra)
        d["hand_pair"]=d["subtotal"]-bare["subtotal"]
        d["added"]=d["total"]-prior["total"]
        d["excess"]=d["total"]-2500
        d["available"]=(D(2500)-bare["total"]-extra)/D("1.08")
        cases[name]=d
    return prior,cases


def report():
    report=["# Planning the cost of two compliant hands · 2026-12-13 UTC","",
        "The [belt ledger](BOM.md) includes $34 for two jaw sets. Subtract that line once.",
        "Keep the fourteen existing wrist and jaw motors, control contact strips, brake, guard,",
        "fixture and spare sleeve allowances. Add the two hands below. The alternatives change",
        "the guide and bearing suppliers together. They carry the same geometric requirements.",
        "Neither source has verified preload, sealing, hole locations or load ratings for this design.",
        "The price of the calibration electronics is only a placeholder for the sensing function.","",
        "| Belt supply | Jaw source | Pair | Added delivered | Total | Above target | Adverse total |",
        "|---|---|---:|---:|---:|---:|---:|"]
    for name,pooled in (("US stock",False),("Pooled",True)):
        old,cases=totals(pooled)
        for supplier,d in cases.items():
            report.append(f"| {name} | {supplier} | "+" | ".join(usd(d[k]) for k in
                ("hand_pair","added","total","excess","high"))+" |")
    a,b=cases.values()
    report+=["",f"Even the pooled belt at {usd(old['total'])} has only {usd(b['available'])} of pre-tax",
        "jaw scope left once the $34 credit and $5.90 extra shipping are included.",
        f"The less expensive rail set alone is {usd(b['economy'])}. Substituting guides and",
        f"bearings saves {usd(a['total']-b['total'])} delivered, conditional on equal fit and drag.",
        f"Estimated merchandise in the lower total comes to {usd(b['estimated_lines'])}.",
        "There is no qualified within-target configuration. Recovering the difference would",
        "require changes outside the rail purchase, even with free guide stock.",
        "Keep the lower source as a fit and drag test, with no credit for catalog load ratings.","",
        "## Incremental merchandise for the pair","",
        "| Component | Qty | Each | Extended | Basis | Availability |",
        "|---|---:|---:|---:|---|---|"]
    for r in read("jaws.csv"):
        n=int(r["quantity"])
        amount=D(r["unit_usd"])
        report.append(f'| [{r["component"]}]({r["source"]}) | {n} | {usd(amount)} | {usd(n*amount)}'
                      f' | {r["price_basis"]} | {r["availability"]} |')
    report+=["","The last two rows replace the first two for the economy scenario. Buy quantities",
        "in the model include one ten-pack of bearings with six spares. Spring pricing uses",
        "piece estimates with no known minimum. Links on estimated rows indicate sourcing",
        "channels only. No order was placed. Web listings are cached snapshots. Confirm variant,",
        "availability, full pack prices, fees and destination before using them.","",
        "Apply the same 8% merchandise tax, $125 or $150 base freight and adverse case as",
        "in the original estimate. Add $25 assumed freight with distributor parts or the",
        "listed $5.90 shipping for the alternate bearings. The alternate rail tier assumes",
        "free shipping for the listed location. Pool the other lines with existing orders.",
        "Any further minimum, cutting charge, freight or duty is additional. Printed yokes,",
        "stems and cores for both hands need [0.34 kg](../evidence/end64.md) including",
        "a provisional 20% for waste. This leaves 1.66 kg of the shared 2 kg allowance.",
        "Check that against the remaining printed parts. Four covers need about 52.5 g",
        "before waste. The $10 casting allowance is unverified at retail pack sizes.","",
        "The [cold fit](cad/README.md) uses solid geometry and assumed material densities.",
        "There is no shop quote for the 0.05 mm follower gap or for loaded gear accuracy.",
        "The encoder magnet conflicts with the shaft. Moving it or adding individual force",
        "sensors could change both cost and control. The [calibration limits](../design/transmission.md)",
        "are unresolved. The $16 contact-strip allowance cannot establish calibrated force.",
        "Bench instruments, prototype reprints and destructive tests are separate development",
        "expenses. Existing wear and replacement caveats apply. Recompute with",
        "`python -m scripts.bom` and `python -m scripts.hand_cost`.",""]
    return "\n".join(report)


if __name__=="__main__":
    (H/"hand-cost.md").write_text(report())
    print("\n".join(report().splitlines()[9:19]))
