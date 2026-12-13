"""G3c. Exchange measured reaction forces with the same mobile arm on each update."""
from scripts.grasp_trials import save


def defaults():
    return dict(model="hybrid_pick",design="outboard155",mode="M",device="cuda:0",
                cell="nominal",seed=71203,compression=.00085,pitch=.025,
                modulus=1800.,bend=4.e-5,friction=.36,layer_mu=.35,face_mu=.78,
                refit=10,order=2,self_collision=True,inspect_faces=True,skin=.0006,
                accumulation="fixed",damping=.35,stiffness=5.e7,ee=128,vf=128)


def trial(tip,mm,ratio=60,task="sock"):
    return dict(task=task,short_end=tip,focus_mm=mm,substeps=ratio,dt=ratio/240000.)


if __name__=="__main__":
    save("socklink",defaults(),[trial(tip,4) for tip in ("","ab")])
    from scripts.challenges import store
    store("sockpair",dict(runtime="accelerated",common=defaults(),replaces="socklink",
                          cases=[trial(tip,4) for tip in ("","ab")]))
    save("socklocal",defaults(),[trial(tip,2) for tip in ("","ab")])
    save("sockclock",defaults(),[trial("ab",2,30)])
    save("sockround",defaults(),[trial("",2,30)])
    save("towelink",defaults(),[trial(tip,4,task="towel") for tip in ("","ab")])
