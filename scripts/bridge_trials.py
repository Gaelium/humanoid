"""Matched wrist interference and suspended forearm tests."""
from scripts.same_hand import match,store,cases


def designs():
    for i in (0,2):
        base=match()
        base["grid"]["center_guides"]=[base["grid"]["center_guides"][i]]
        yield base


def configuration(height,stow):
    return dict(wrist_check=True,bridge=height,stow_down=stow)


def wrist():
    return dict(common=dict(shoe="round_pair",contact_record=True,wrist_check=True),
                grid=dict(center_guides=[q["grid"]["center_guides"][0] for q in designs()]),
                cases=list(cases()))


def raised():
    s=wrist()
    s["common"].update(configuration(.12,True))
    return s


def posture():
    s=wrist()
    s["common"].update(configuration(0.,True))
    s["cases"]=[s["cases"][i] for i in (21,27,33,39)]
    return s


if __name__=="__main__":
    store("oldpalm",wrist())
    store("highpalm",raised())
    store("downpalm",posture())
