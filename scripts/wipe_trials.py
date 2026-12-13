"""G6f. Identical wipe audit with the dry sponge as a rigid or compliant implement."""
from scripts.challenges import store
from scripts.house_trials import suite,variations


def wipe():
    jobs=[]
    for s in (suite(True),suite(False),variations()):
        for c in s["cases"]:
            if c["task"]=="scrubber":
                for changes in ({},dict(sponge_k=2200.),dict(sponge_k=2200.,press_depth=.0018)):
                    jobs.append(dict(c,band=True,**changes))
            if c["task"]=="palmbrush":
                jobs.append(dict(c,band=True))
    return dict(common={},cases=jobs)


if __name__=="__main__":
    store("wipeload",wipe())
