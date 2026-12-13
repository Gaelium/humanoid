"""F39a. Tangential springs in a 10 mm pitch jaw cartridge."""
from itertools import product
from scripts.challenges import store
from robot.hub_cell import LOW,HIGH


def cases():
    return [dict(model="hub_cell",task="coupling",design="packed155",mode="M",seed=0,
                 method=h,wire=w,first=a,second=b) for h,w,a,b in
            product(("linear","matched"),("M","S"),LOW,HIGH)]


def pick(rows):
    assert [r["initial"] for r in rows]==cases()
    def order(r):
        m=r["metrics"]
        return -m["acceptable"],m["upper"]["worst_error"],m["upper"]["compression"],m["upper"]["outer_mm"]
    return min((r for r in rows if not r["events"]),key=order,default=None)


if __name__=="__main__":
    store("hubcell",dict(common={},cases=cases()))
