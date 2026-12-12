"""Passive centering, including a bracket for compliance and guide stop use."""
from scripts.center_trials import variants,guide,store
from scripts.standstill import vetoes


def cycles():
    controls=guide()["cases"]
    for r in controls:
        del r["probe_only"]
    return dict(common={},cases=[r|variants()[k] for k in (1,4) for r in controls])


def faults():
    from robot.run import expand
    return dict(common={},cases=[r|variants()[k] for k in (1,4) for r in expand(vetoes())])


if __name__=="__main__":
    store("floatcycle",cycles())
    store("floatfault",faults())
