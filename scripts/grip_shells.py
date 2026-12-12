"""Same acquisition scripts, separate integration, contact and support."""
from scripts.grasp_trials import base,save,CONFIGURATIONS


def setup():
    a=base()
    for key in ("iterations","contact_ke","contact_kd","surface","feedback"):
        del a[key]
    return dict(a,model="shell_pick",backend="Warp shell",dt=1/48000,layer_mu=.35,stiffness=5e7,
                damping=.35,order=2,ramp_s=.5,refit=20,skin=.0018)


def cases():
    return [dict(gripper=k,center=[x,0.]) for x in (0.,-.119) for k in CONFIGURATIONS]


if __name__=="__main__":
    save("catchpilot",setup(),[cases()[i] for i in (2,5,12,14)])
    save("catchgrid",setup(),cases())
    save("catchcpu",dict(setup(),device="cpu"),[cases()[12]])
