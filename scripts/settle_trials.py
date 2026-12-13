"""F35e. Delay the common approach on each denser grid, without touching the cloth."""
from scripts.face_trials import cases as starts
from scripts.grasp_trials import save


def cases():
    for i,c in enumerate(starts()):
        if i>=8:
            yield dict(c,drop_wait=1.,observe_rejection=True,face_case=i)


if __name__=="__main__":
    save("spreadwait",{},list(cases()))
