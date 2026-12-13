"""F38s. Keep the same wrist command and move only the shoulder or width."""
from scripts.challenges import store
from scripts.early_transfer import cohorts

SHAPES=((.0085,.044),(.014,.064),(.014,.080))


def reference():
    return [c for c in cohorts(("early",.024))["earlyrack"]
            if c["mode"]=="M" and c["shoe"]=="stepped"]


def cases():
    for c in reference():
        for length,width in SHAPES:
            yield dict(c,cutback=length,strip_span=width)


if __name__=="__main__":
    assert len(reference())==16
    store("nosearea",dict(common={},cases=list(cases())))
