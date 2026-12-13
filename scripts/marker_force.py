"""F26d. Preserve the initial data and all free nodes from F26c."""
from scripts.fold_step import reference
from scripts.challenges import store


def cases():
    for src,n in (("hanginit",16),("initfine",2)):
        for i in range(n):
            c=reference(src,i)
            yield dict(c,model="marker_reaction",device="cpu",from_set=src,from_case=i)


if __name__=="__main__":
    store("markerload",dict(common={},cases=list(cases())))
