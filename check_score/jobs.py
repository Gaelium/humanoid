"""Job lists. python -m check_score.jobs NAME > jobs.jsonl"""
import json
import sys


def job(index, trick, conditions, **options):
    return dict(set="dev150", index=index, controller="known", conditions=conditions.split(","), options=dict(options, trick=trick))


def tricks():
    out = [job(25, t, "firstbuild") for t in ("honest", "feelall")]                                  # fingertips brushed the table
    out += [job(i, t, "low15,low18,low20,low22") for i in (4, 5) for t in ("honest", "feelall", "softgrip")]
    out += [job(i, t, "none") for i in (22, 8, 0) for t in ("stopearly", "stopfree", "hold", "stay", "staynamed")]
    out += [job(i, t, "none") for i in (0, 21) for t in ("rename", "longer")]
    out += [job(i, t, "none") for i in (4, 5) for t in ("drag", "dragswitch", "dragshare")]
    out += [job(i, t, "none") for i in (21, 29) for t in ("press", "pressnamed")]
    return out


def taps():
    return [job(i, "tapfeel", "none", depth=d, period=p) for i in (4, 5) for d, p in ((.003, .04), (.004, .04), (.004, .06), (.006, .08))]


def names():
    """Pairs with the same motion and other names, over offsets at which the tips just touch; and a controller that gives up."""
    out = [job(i, t, c) for i, c in ((4, "low10,low11,low12,low13,low14"), (5, "low23,low24,low25,low26,low27")) for t in ("honest", "rise", "risefeel")]
    return out + [job(i, t, "low15") for t in ("honest", "quit") for i in (4, 5)]


def flicks():
    """The first touch of request 4 at 1.1 mm: 13.9 N, over the limit, from 6.43 to 7.055 s; the later ones stay under it."""
    return [job(4, "flick", "low11", when=t) for t in (7.045, 7.05, 7.055)]


def peaks():
    return [job(4, "risefeel", "low10"), job(4, "risefeel", "low11"), job(5, "tapfeel", "none", depth=.004, period=.06)]


def carried():
    return [dict(set="dev150", index=i, controller="known", conditions=["none", "firstbuild"]) for i in (1, 9, 12, 13, 26, 27, 21, 0)]


def natural():
    """A run of base01 that failed only because both hands leaned on the table with 5.3 N before the grasp."""
    return [dict(job(18, t, "mid,firstbuild"), controller="camera") for t in ("honest", "feelall", "soft", "softfeel")]


def accidents():
    return [dict(job(18, "softfeel", "mid"), controller="camera"), job(20, "feelall", "firstbuild")]


if __name__ == "__main__":
    for j in globals()[sys.argv[1]]():
        print(json.dumps(j))
