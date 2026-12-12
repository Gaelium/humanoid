"""Evaluate layer friction independently of the hand."""
from scripts.challenges import store
from scripts.grasp_trials import save
from scripts.shell_trials import common


def args():
    return dict(common(),task="layer",layers=2,mesh=[13,9],size=[.12,.08],dt=1/48000,duration=.29,
                ramp_s=.24,friction=.8,layer_mu=.35,accel=.60,skin=.0018,refit=20)


if __name__=="__main__":
    small=[dict(mesh=[7,5],size=[.06,.04],shift=[.0027,.0013])]
    save("layercpu",dict(args(),device="cpu"),small)
    store("layerretry",dict(runtime="accelerated",common=dict(args(),device="cpu"),cases=small,
                            replaces="layercpu"))
    save("layergrid",args(),small+[dict(mesh=[n*12+1,n*8+1],dt=1/(n*48000*sub),shift=offset,layer_mu=mu)
            for n in (1,2) for sub in (1,2) for offset in ([0.,0.],[.0027,.0013]) for mu in (.35,0.)])
    save("layerdrag",args(),[dict(mesh=[n*12+1,n*8+1],dt=1/(n*48000*sub),
                       shift=offset,layer_mu=0.,**option)
             for n in (1,2) for sub in (1,2) for offset in ([0.,0.],[.0027,.0013])
             for option in ({},{"long":True},{"friction":0.})])
