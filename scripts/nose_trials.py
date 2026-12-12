"""Same motion and plant. Preserve controls for solver geometry differences."""
import json
from scripts.challenges import SCENES,store
from robot.run import expand


def draw():
    for name in ["tickseat","levelseat","bevelseat","padcheck","loadcheck","unloadcheck","washcheck"]:
        rows=expand(json.loads((SCENES/f"{name}.json").read_text()))
        assert len(rows)==300
        for i in ([0,1,98] if name=="tickseat" else [0,1]):
            for j in (0,100,200):
                yield dict(rows[i+j],origin_batch=name,origin_case=i+j)


if __name__=="__main__":
    store("nosedrive",dict(common={},grid={"shoe":["box","flat_mesh","round"]},cases=list(draw())))
