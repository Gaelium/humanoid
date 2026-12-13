"""F39g. A crossed comparison of length, relative gap and stop."""
from itertools import product
from scripts.challenges import store
from robot.hub_cell import HIGH


def cases():
    return [dict(model="early_fit",task="coupling",design="packed155",mode="M",seed=0,
                 method="matched",wire="M",first="055B05",second=b,profile=p,stop=t)
            for b,p,t in product(HIGH,("middle","gap","retune"),(3.,2.8,2.7))]


def order(r):
    c=r["initial"]
    v=r["metrics"]
    return (c["second"]!="080B02",c["profile"]!="gap",
            -min(v["stroke_reserve_mm"],v["coil_mm"]),-v["slack_um"])


def pick(rows):
    assert [r["initial"] for r in rows]==cases()
    return min((r for r in rows if not r["events"] and r["initial"]["profile"]!="middle"),
               key=order,default=None)


if __name__=="__main__":
    store("earlyfit",dict(common={},cases=cases()))
