"""F34e move the existing pad on a compression spring under the same commands."""
from scripts.series_arm import commands,store

CHOICES=(12,16,19,32,36,39)
RATES=(0.,80000.,40000.)


def version(c,k):
    return dict(c,release_trace=True,series=dict(c["series"],opening=.021,face=k),
                **(dict(measure_rim=True) if c["model"]=="sink" else {}))


def cases():
    rows=list(commands())
    return [version(rows[j],k) for k in RATES for j in CHOICES]


if __name__=="__main__":
    store("seriesface",dict(common={},cases=cases()))
