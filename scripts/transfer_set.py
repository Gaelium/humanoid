"""G7 frozen balanced samples for the first unfamiliar-home comparison."""
from robot.home_domain import CELLS
from robot.home_layout import FULL
from scripts.house_trials import suite
from scripts.challenges import store


FIRST=12_420_000
NAMES=("homesone","homestwo","homesthree","homesfour","homesfive")


def order():
    return {c["task"]:c for c in suite(False)["cases"] if c["cell"]=="same"}


def inputs(block):
    # 5 draws per block, 5 blocks, 15 actions, 4 strata. Split before simulating.
    if block not in range(len(NAMES)):
        raise ValueError("Unknown transfer block")
    templates=order()
    common=dict(model="home_transfer",design="outboard155",low_return=True,swing=True,
                short_end="ab",repark=True,compact=True,summary=True,routes=True,cohort="unseen1")
    cases=[]
    for draw in range(5*block,5*block+5):
        for j,task in enumerate(FULL):
            source=templates[task]
            assert all(source[k]==v for k,v in common.items() if k!="cohort")
            extra={k:v for k,v in source.items() if k not in common and k not in ("cell","seed","mode")}
            for h,cell in enumerate(CELLS):
                # Independent task and stratum seeds. The paired controller reuses the entire scene.
                seed=FIRST+100*draw+4*j+h
                cases.append(dict(extra,cell=cell,seed=seed))
    return dict(common=common,grid=dict(mode=["M","E"]),cases=cases)


if __name__=="__main__":
    for i,name in enumerate(NAMES):
        store(name,inputs(i))
