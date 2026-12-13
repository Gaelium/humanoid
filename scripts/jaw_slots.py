"""F36j. Shared jaw serial timing in the rigid and cloth drive integrators."""
from scripts.grasp_trials import save
from scripts.cloth_shaft import bench

SLOTS=(("loop","a"),("three","a"),("three","b"))


def cases():
    return [dict(c,jaw_wire=wire,jaw_tags=tag) for wire,tag in SLOTS for c in bench()]


if __name__=="__main__":
    for env,batch in (("cpu","slotscpu"),("cuda:0","slotsgpu")):
        save(batch,dict(model="axis_check",task="shaft",design="packed155",device=env,
                         backend="Warp and native MuJoCo"),cases())
