"""F39c. One independent slide under each side of an opposed-rack grip."""
from itertools import product
from scripts.challenges import store
from robot.jaw_guide import DATA

FACES=("full","step")
MUS=(0.,.35,.85)


def cases():
    return [dict(model="jaw_guide",task="bearing",design="packed155",mode="M",seed=0,
                 guide=g,face=face,tangent=limit) for g,face,limit in product(DATA,FACES,MUS)]


def select(rows):
    assert [r["initial"] for r in rows]==cases()
    choices=[]
    for key in DATA:
        tests=[r for r in rows if r["initial"]["guide"]==key]
        if all(not r["events"] for r in tests):
            choices.append((tests[0]["metrics"]["combined_g"],key))
    return min(choices)[1] if choices else None


if __name__=="__main__":
    store("jawguide",dict(common={},cases=cases()))
