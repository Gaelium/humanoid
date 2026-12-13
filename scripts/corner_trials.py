"""F36h. Keep the first triangle local to the stepped shoulder."""
from scripts.fold_step import reference
from scripts.grasp_trials import save

PICKS=(24,26,32,34,36,38,44,46,52,54)
EDITS=({},dict(order=4),dict(mesh=[49,37],dt=1/96000))


def cases():
    for edit in EDITS:
        for i in PICKS:
            c=reference("rackinset",i)
            assert c["series"]["plant"]=="m1" and "matched_case" not in c
            yield dict(c,face_trace=True,matched_case=i,**edit)


if __name__=="__main__":
    save("shoulder",{},list(cases()))
