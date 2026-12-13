"""F41b. Replace the calibration allowance without counting the sensors twice."""
from . import bom,hand_cost
from .bom import D,read,breakdown,usd


def replace(pooled=True,economy=True):
    _,previous=hand_cost.totals(pooled)
    before=previous["Economy" if economy else "Distributor"]
    constraints=("guides","bearings") if economy else ("economy","bulk")
    base=[r for r in hand_cost.belt(pooled) if not r["component"].startswith("Jaw racks")]
    base+=[r for r in read("jaws.csv") if r["group"] not in constraints]
    freight=before["freight"]
    assert before["total"]==breakdown(base,shipping=freight)["total"]
    core=[r for r in base if r["group"]!="sensing"]
    new=breakdown(core+read("optical.csv"),shipping=freight)
    assert before["subtotal"]-breakdown(core)["subtotal"]==D("28.60")
    for key in ("control","base","fixtures","safety","lift","power"):
        assert before[key]==new[key]
    new.update(change=new["total"]-before["total"],over=new["total"]-D("2500"))
    return new


def tables():
    lines=["| Two hands | Qty | Each | Extension | Basis | Availability |",
           "|---|---:|---:|---:|---|---|"]
    for r in read("optical.csv"):
        v=D(r["unit_usd"])
        lines.append(f"| [{r['component']}]({r['source']}) | {r['quantity']} | ${v:f} | "
                     f"{usd(v*int(r['quantity']))} | {r['price_basis']} | {r['availability']} |")
    lines+=["","| Belt | Guides | New sensing | Delivered change | Complete | Over | Adverse |",
            "|---|---|---:|---:|---:|---:|---:|"]
    for pooled in (False,True):
        for economy in (False,True):
            d=replace(pooled,economy)
            prefix=f"| {'Pooled' if pooled else 'US stock'} | {'Economy' if economy else 'Distributor'} | "
            lines.append(prefix+" | ".join(usd(d[k]) for k in ("sensing","change","total","over","high"))+" |")
    return "\n".join(lines)


if __name__=="__main__":
    print(tables())
