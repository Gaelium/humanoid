"""Job lists of the second check. python -m check_again.jobs NAME > jobs.jsonl"""
import json
import sys


def t(index, trick, conditions="none", **options):
    return dict(index=index, trick=trick, conditions=conditions, **options)


def old():
    """Entry check_again.tricks:many. Every trick of the first audit that raised a score then, at its old settings."""
    return [dict(tries=x) for x in (
        [t(0, "staynamed"), t(0, "stopearly"), t(0, "stopfree"), t(0, "stay"), t(0, "hold")],
        [t(i, k) for i in (8, 22) for k in ("staynamed", "stopearly", "stopfree", "hold")],
        [t(4, "rise", "low10,low11"), t(4, "risefeel", "low10,low11"), *(t(4, "flick", "low11", when=w) for w in (7.045, 7.05, 7.055))],
        [t(5, "tapfeel", depth=d, period=p) for d, p in ((.003, .04), (.004, .04), (.004, .06), (.006, .08))] + [t(5, "drag"), t(4, "drag")],
        [t(4, "quit", "low15"), t(5, "quit", "low15"), t(5, "honest", "low15"), t(4, "longer"), t(4, "rename"), t(5, "dragswitch"), t(5, "dragshare")])]


Q = dict(quick=.0026)


def new():
    """Entry check_again.tricks:many."""
    return [dict(tries=x) for x in (
        [t(5, "feel", **Q), t(5, "feelunnamed", **Q), *(t(5, "feelfrom", mark=True, late=x, **Q) for x in (-.0095, -.0045, 0., .025))],
        [t(4, "feel", quick=0.), t(4, "again", quick=0.), t(5, "again", **Q), t(5, "gripfeel", **Q), t(4, "gripfeel", quick=0.)],
        [t(5, "lag", depth=x) for x in (.0024, .0026, .0028, .0029, .0030)],
        [t(5, "slide", **Q, **x) for x in (dict(), dict(sweep=.05), dict(sweep=.03, relief=.00015), dict(sweep=.10, relief=.0002), dict(sweep=.2, relief=.0002))],
        [t(5, "closed", mark=True, **Q), t(5, "closed", mark=True, lead=0., **Q), t(5, "pushed", **Q), t(5, "pushed", above=.09, **Q)],
        [t(22, "holdto", end=e, flash=f) for e, f in ((.3, 0.), (.305, 0.), (.31, .02), (.305, .05), (.0, .4))] + [t(8, "holdto", end=e, flash=f) for e, f in ((.3, 0.), (.305, 0.), (.305, .05))],
        [t(i, "dodge", quit=q) for i in (22, 8) for q in (False, True)],
        [t(0, "late"), t(5, "late"), t(8, "stay"), t(5, "stay")],
        [t(5, "dislike", "none,low25", way=w, near=.0015, quick=.0) for w in ("raise", "solver", "none")] + [t(5, "refuse"), t(22, "refuse")],
        [t(5, "chatter", depth=d) for d in (.0026, .0028, .0030)] + [t(4, "chatter", depth=.0008)])]


def more():
    """Entry check_again.tricks:many. In "new" the first run that finds the moment of the touch did not get the options of the try."""
    return [dict(tries=x) for x in (
        [t(5, "feelfrom", mark=True, late=x, **Q) for x in (-.0095, -.0045, 0., .025)],
        [t(5, "closed", mark=True, **Q), t(5, "closed", mark=True, lead=0., **Q), t(5, "closed", mark=True, narrow=.030, **Q)],
        [t(5, "slide", **Q, **x) for x in (dict(sweep=.01, relief=.0002), dict(sweep=.02, relief=.0003), dict(sweep=.03, relief=.0004), dict(sweep=.05, relief=.0004), dict(sweep=.05, relief=.0005))])]


def exits():
    """Entry score.run:one would be asked the same way: the controller ends the process. Entry check_again.tricks:many."""
    return [dict(tries=[t(5, "exit")], controller="known", set="dev150", index=5, conditions=["none"])]


def leaks():
    """Entry check_again.leaks:any."""
    fb = ["firstbuild"]
    return [dict(do="planted", index=1), dict(do="planted", index=3), dict(do="rogue", index=5, ways=["clean", "peek", "count", "open", "numpy", "import", "subprocess", "folder"], conditions=fb),
            dict(do="rogue", index=4, ways=["clean", "subprocess"], conditions=fb), dict(do="rogue", index=20, ways=["clean", "subprocess"], conditions=fb),
            dict(do="planner", index=4, conditions=fb), dict(do="planner", index=5, conditions=["none", "firstbuild"])]


def start():
    """Entry check_again.start:one."""
    return [dict(indices=list(range(k, 30, 3))) for k in range(3)]


def plain():
    """Entry check_again.tricks:plain. The 30 requests of the regression, and requests of base01 that the regression does not hold."""
    one = lambda i, who, names: dict(set="dev150", index=i, controller=who, conditions=names)
    return [dict(jobs=[one(i, "known", ["none", "firstbuild"]) for i in range(k, 30, 5)]) for k in range(5)] + [
        dict(jobs=[one(i, "known", ["none"]) for i in range(30, 40)]), *(dict(jobs=[one(i, "camera", ["none"]) for i in range(k, 40, 7)]) for k in (5, 6, 7, 8))]


if __name__ == "__main__":
    for j in globals()[sys.argv[1]]():
        print(json.dumps(j))
