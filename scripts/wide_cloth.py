"""F36w–x. Transfer the shared wet-rim end to uninterrupted dry surfaces."""
from scripts import common_nose,phase_trials,two_drives,center_fold
from scripts.grasp_trials import save


def wider(c):
    assert c["gripper"]=="stepped" and c["cutback"]==common_nose.CHOSEN[0]
    assert "strip_span" not in c and c["series"]["spring"]=="early"
    return dict(c,strip_span=common_nose.CHOSEN[1])


def matched():
    for i,c in enumerate(phase_trials.loads()):
        if c["gripper"]=="stepped" and c["jaw_tags"]=="a":
            assert c["series"]["plant"]=="m1" and c["dt"]==1/96000.
            yield i,wider(c)


def endpoints(c):
    assert c["series"]["plant"]=="m1" and "friction_model" not in c
    for friction in ("hard","slide"):
        yield dict(c,friction_model=friction,series=dict(c["series"],cartridge="center",pin_inverse=False))


def pickup():
    yield from (c for i,c in matched())
    for i,c in matched():
        if i in (0,3,12,15):
            yield from endpoints(c)


def two():
    for i,c in enumerate(two_drives.cases()):
        if i in (1,7,13,19,25):
            yield "twohands",i,c
    for i,c in enumerate(center_fold.cases()):
        if i in (1,7):
            yield "midfold",i,c


def driven():
    for name,i,c in two():
        assert c["opening"]==.036 and c["series"]["spring"]=="staged"
        a=dict(c,jaw_wire="three",jaw_tags="ab",series=dict(c["series"],spring="early"))
        yield from endpoints(wider(a))


def check(c):
    from robot import crease,stack,fold_path,spread
    if c["model"]=="stack":
        return fold_path.check_path(c,stack.trajectory(c,.005),.005)
    return {"fold_free":fold_path,"crease":crease,"spread":spread}[c["model"]].check(c)


if __name__=="__main__":
    from scripts.cloth_report import groups
    assert common_nose.choose(common_nose.results(groups("earlyrack nosearea")))==common_nose.CHOSEN
    pins=list(pickup())
    pair=list(driven())
    assert len(pins)==17 and len(pair)==14
    for c in pair[::2]:
        m=check(c)
        print(c["model"],m["feasible"],m["reach_mm"],max(m["speed_ratios"]))
        if not m["feasible"]:
            raise ValueError("Requires a different wrist reference")
    save("widecloth",{},pins)
    save("widepair",{},pair)
