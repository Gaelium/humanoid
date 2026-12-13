"""Early cartridge shoe and shoulder variants. All samples are passive geometry."""
from itertools import product

from robot.follower_fit import ERRORS,SIZES,LENGTHS,NECKS,INNER
from scripts.challenges import store


def cases():
    for track in (0,1):
        for t,h,i,e in product(SIZES,LENGTHS,NECKS[track],ERRORS):
            yield dict(model="follower_fit",task="coupling",design="packed155",mode="M",seed=0,
                       track=track,thickness=t,length=h,inner=i,error_um=e)


def order(pair):
    a,b=pair
    x,y=a["initial"],b["initial"]
    room=min(r["metrics"]["pin_lip_room"] for r in pair)
    move=abs(x["inner"]-INNER[0])+abs(y["inner"]-INNER[1])
    return -x["error_um"],x["thickness"],-room,round(move,6),x["length"],a["case"],b["case"]


def combinations(data):
    assert [r["initial"] for r in data]==list(cases())
    for a in data:
        c=a["initial"]
        if c["track"] or a["events"]:
            continue
        for b in data:
            d=b["initial"]
            if d["track"] and not b["events"] and all(c[k]==d[k] for k in ("thickness","length","error_um")):
                yield a,b


def selected(data):
    return min(combinations(data),key=order,default=None)


if __name__=="__main__":
    store("follower",dict(common={},cases=list(cases())))
