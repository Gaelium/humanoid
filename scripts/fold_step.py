"""Refinement on the first locked and full-width controls that cleared the tighter screen."""
import json
from scripts.challenges import SCENES
from scripts.grasp_trials import save
from robot.run import expand


def reference(name,case):
    return expand(json.loads((SCENES/(name+".json")).read_text()))[case]


def controls():
    return [reference("bareplace",14),reference("barerate",0)]


def rows():
    for edit in ({},dict(order=4),dict(order=1,mesh=[49,65]),dict(mesh=[49,65]),
                 dict(diagonal="forward"),dict(diagonal="reverse")):
        for r in controls():
            yield dict(r,dt=1/96000,**edit)


if __name__=="__main__":
    save("barestep",{},list(rows()))
