"""F32a register the motor-speed audit independently of the contact solution."""
from scripts.whole_arm import expand,matrix,store


def audit():
    a=expand(matrix())
    return [dict(a[i],jaw_drive="audit") for i in (0,9,15,21,27,33,39,31,47,50)]


if __name__=="__main__":
    store("jawcheck",dict(common={},cases=audit()))
