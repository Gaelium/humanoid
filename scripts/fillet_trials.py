"""F35c. Remove the corner at the axial cap of each original R8 or R9 end."""
from scripts.face_trials import cases as controls
from scripts.grasp_trials import save


def cases():
    for i,c in enumerate(controls()):
        if i<4:
            continue
        flat=c["gripper"]=="round"
        assert flat or c["gripper"]=="fixed"
        new=dict(c,gripper="fillet" if flat else "capsule",face_case=i)
        yield new
        if i%4!=0:
            if flat:
                assert c["shoe_span"]==.044
                yield dict(new,shoe_span=.060)
            else:
                assert c.get("span",.044)==.044
                yield dict(new,span=.062)


def instrumented():
    return [dict(c,observe_rejection=True) for c in cases()]


if __name__=="__main__":
    save("fillet",{},list(cases()))
    save("filletload",{},instrumented())
