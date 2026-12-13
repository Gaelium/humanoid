"""F42c. Cross bus timing and spring response, and suppress passive probes on controls."""
from itertools import product
from scripts.gather_trials import edges
from scripts.grasp_trials import save


def cases():
    controls=list(edges())[:3]
    for r in controls:
        yield {k:v for k,v in r.items() if k!="gather_probe"}
    yield controls[0]
    for rate,drive,spring,wire in product((.015,.018),(1,2),("staged","early"),(False,True)):
        c=controls[drive]
        timing=dict(jaw_wire="three",jaw_tags="ab") if wire else {}
        yield dict(c,series=dict(c["series"],speed=rate,spring=spring),**timing)


if __name__=="__main__":
    z=list(cases())
    assert len(z)==20
    save("edgefactor",{},z)
