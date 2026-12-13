"""G6b–c. Use the assembled depth, keep vertical access, and test lower closing force."""
from scripts.clearance_trials import pairs
from scripts.challenges import store


def cases(nominal,force=False):
    jobs=[]
    for c in pairs(nominal)["cases"]:
        task=c["task"]
        if task=="bin" or (force and task not in ("bowl","plate")):
            continue
        c.update(carrier=True)
        if force:
            c.update(trim_force=True)
        jobs.append(c)
    return dict(common={},cases=jobs)


if __name__=="__main__":
    for n,nominal in (("home",True),("room",False)):
        store(n+"carrier",cases(nominal))
        store(n+"force",cases(nominal,True))
