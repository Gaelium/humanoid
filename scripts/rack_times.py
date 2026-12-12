"""Allow the finite speed actuator to complete each stationary move."""
from scripts.jaw_law import test,store
from scripts.whole_arm import matrix,expand

EXTRA=.65
LIMITS=(.79,.55,.35,.22)


def timed():
    return [dict(r,jaw_wait=EXTRA) for r in test()]


def probes():
    cmds=expand(matrix())
    return [dict(cmds[i],jaw_drive="voltage",probe_only=True,probe_cap=cap)
            for cap in LIMITS for i in (0,6,45,48,47,50)]


if __name__=="__main__":
    store("jawtime",dict(common={},cases=timed()))
    store("jawtouch",dict(common={},cases=probes()))
