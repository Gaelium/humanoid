"""Separate output rebound from the commanded release rate. F34d."""
from scripts.series_arm import commands,store

PICKS=(12,13,16,18)


def tests():
    baseline=list(commands())
    for law in ("staged","damped"):
        for speed in (.015,.021):
            for k in PICKS:
                c=baseline[k]
                spec=dict(c["series"],spring=law,opening=speed)
                yield dict(c,series=spec,release_trace=True)


if __name__=="__main__":
    store("seriesopen",dict(common={},cases=list(tests())))
