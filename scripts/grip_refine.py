"""Isolate contact refresh, time integration and spatial resolution effects."""
from scripts.grasp_trials import save,base
from scripts.grip_shells import setup,cases


def selected():
    return [c for c in cases() if c["gripper"] in ("fixed","toe","roller","sweep")]


def newton():
    methods=("pinch","toe","roller","sweep")
    isolate=[dict(gripper=k,dt=1/hz,iterations=it) for hz,it in [(1200,24),(2400,12)] for k in methods]
    pairs=[dict(gripper=k,dt=1/2400,iterations=24,**edit)
           for edit in (dict(mesh=[49,37]),dict(center=[.0031,.0042])) for k in methods]
    edge=[dict(gripper=k,dt=1/2400,iterations=24,center=[-.119,0.]) for k in ("fixed","sweep")]
    return isolate+pairs+edge


if __name__=="__main__":
    short=dict(setup(),refit=5)
    save("catchtight",short,cases())
    save("catchrepeat",dict(short,device="cpu"),[cases()[12]])
    save("catchstep",dict(short,dt=1/96000),[dict(row,mesh=mesh,order=order)
          for mesh,order in [([25,19],2),([49,37],1),([49,37],2)] for row in selected()])
    save("pinchstep",base(),newton())
