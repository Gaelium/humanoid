"""F43a. Same boundary probes on both devices."""
from itertools import product
from scripts.challenges import store


def cases(device):
    for item,pitch,phase in product(("tee","pants"),(10,5),("alternate","shifted")):
        yield dict(design="packed155",mode="M",model="stitches",seed=0,task="link",
                   backend="Warp seam",item=item,diagonal=phase,pitch=pitch,
                   seam_tau=.00004,radius=.0015,device=device,
                   start_label="Prescribed material tests / no robot motion")


if __name__=="__main__":
    for name,dev in (("stitchcpu","cpu"),("stitchcuda","cuda:0")):
        store(name,dict(common={},cases=list(cases(dev)),runtime="accelerated"))
