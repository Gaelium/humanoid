"""F36e. Vary the starting pinch center on an intact surface."""
from scripts.cloth_shaft import testpoints,reference
from scripts.grasp_trials import save

OFFSETS=(1,120,11,21,31,41,61)


def cases():
    for mm in OFFSETS:
        for i,c in enumerate(testpoints()):
            if "series" not in c or c["gripper"]!="stepped" or c["center"][0]!=-.119:
                continue
            d=dict(c,center=[(mm-120)/1000.,0.],inset_mm=mm)
            if mm in (1,120):
                d.update(matched_case=i+12*(mm==120))
            yield d


if __name__=="__main__":
    save("rackinset",dict(reference(),design="packed155",observe_gather=True),list(cases()))
