"""F35i. Measure lift displacement and share the wet-rim end on both free drops."""
from scripts import drum_transfer,common_nose
from scripts.grasp_trials import save
from robot import spread


def cases():
    for shared in (False,True):
        for c in drum_transfer.inputs():
            d=dict(c,lift_probe=True)
            if shared:
                step,width=common_nose.CHOSEN
                d.update(gripper="stepped",cutback=step,strip_span=width,face_mu=.78)
            yield d


if __name__=="__main__":
    z=list(cases())
    assert len(z)==16
    for c in z[::2]:
        m=spread.check(c)
        print(c["gripper"],c["wait_case"],m["feasible"],m["reach_mm"],max(m["speed_ratios"]))
    save("liftpatch",{},z)
