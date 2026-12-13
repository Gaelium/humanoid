"""F39y. Standalone passive incline predictions in the two pinned CPU environments."""
from itertools import product
from scripts.challenges import store
from robot.cad_load import moving


def cases():
    for side,direction,a,hz in product(range(2),(-1,1),(0,5,10),(8000,48000)):
        yield dict(side=side,mass_g=moving("assembly",side)[0],incline=a,direction=direction,
                   angle_deg=a*direction,dt=1./hz)


COMMON=dict(model="tilt_slide",task="slide",design="packed155",device="cpu")


if __name__=="__main__":
    settings=dict(common=COMMON,cases=list(cases()))
    store("tiltthree",settings)
    store("tiltfour",dict(settings,runtime="accelerated",cpu_rigid=True))
