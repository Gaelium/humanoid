"""Keep the successful release motion and vary only the velocity term."""
from scripts.controlled_fold import fold_settings,save,stock,cases


def config():
    return dict(fold_settings(),profiles=True,speed_trace=True,speed_gate=True)


def initial():
    sample=list(cases())[8]
    assert sample["gripper"]=="round" and sample["release_shift"]==-.018
    assert sample["exit_offset"]==-.012 and sample["release_height"]==.018 and sample["release_gap"]==.048
    return dict(sample,axial_damping=88.)


def screen():
    yield from (dict(axial_damping=d) for d in (72.,88.,110.))
    for p in (-.0015,.0035):
        yield dict(inset=p)
    for key in ("layer_mu","friction"):
        for mu in (.18,.60):
            yield {key:mu}
    yield stock(True)


if __name__=="__main__":
    save("barerate",config(),[initial()|r for r in screen()])
