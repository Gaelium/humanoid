"""F35b. Gauge the face entering a fingertip on the previously hashed paths."""
from scripts.reduction_trials import cases as repetitions
from scripts.grasp_trials import save


def cases():
    starts=list(repetitions())[1:8:2]
    for edit in ({},dict(refit=2),dict(refit=2,order=4),
                 dict(refit=2,mesh=[49,65],dt=1./96000)):
        for j,c in enumerate(starts):
            assert c["accumulation"]=="fixed"
            yield {**c,**edit,"face_trace":True,"matched_case":2*j+1}


if __name__=="__main__":
    save("faceaudit",{},list(cases()))
