"""F34g test the complete wash with several contact algorithms."""
from scripts.wash_refine import cases,store
from robot.witness import OPTIONS


def modes():
    case=cases()[2]
    return [dict(case,narrowphase=k) for k in OPTIONS]


if __name__=="__main__":
    store("contactcheck",dict(common={},cases=modes()))
