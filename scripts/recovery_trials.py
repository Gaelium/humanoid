"""Test observation and contact feedback using a physical push after the first view."""
from robot.run import expand
from scripts.challenges import store
from scripts.sight_trials import sides

STRATEGIES=(("M","known"),("E","known"),("A","stale"),("A","look"),("A","recover"))
OBJECTS=("block","spoon","cup")
TIMES=("early","late","still")


def case(task,pulse,mode,policy):
    base=next(c for c in expand(sides()) if c["task"]==task and c["cell"]=="nominal")
    return dict(base,model="reacquire",mode=mode,policy=policy,pulse=pulse,feedback_ms=20)


def pilot():
    return dict(common={},cases=[case("block","early",m,p) for m,p in STRATEGIES])


def rest():
    return dict(common={},cases=[case(k,t,m,p) for k in OBJECTS for t in TIMES
                                 if (k,t)!=("block","early") for m,p in STRATEGIES])


if __name__=="__main__":
    store("bumpblock",pilot())
    store("bumpseek",rest())
