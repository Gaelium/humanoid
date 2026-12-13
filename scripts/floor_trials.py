"""Paired floor deployment probe. Keep the original lower limit as a control."""
from scripts.challenges import store


def access():
    return dict(common=dict(model="floor_reach",task="sock"),
                grid=dict(design=["packed155","outboard155"],mode=["M","E"]),
                cases=[dict(cell="nominal",seed=71203)]+[
                    dict(cell=k,seed=s) for k in ("same","both") for s in range(610420,610423)])


def lower():
    main=access()
    main["common"]["design"]="outboard155"
    main["grid"].pop("design")
    main["grid"]["low_return"]=[False,True]
    return main


if __name__=="__main__":
    store("flooraccess",access())
    store("floorreturn",lower())
