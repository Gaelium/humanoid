"""F37b. The sprung rail overforce event in both CPU environments."""
from scripts.cloth_report import groups
from scripts.challenges import store
from robot.brush_contact import MODES


def scene(classic):
    source=groups("brushcheck")["brushcheck"][0]
    return dict(common=dict(model="brush_contact",source=source["id"],task="rail",design="packed",
                            scene=source["initial"],event=source["metrics"]["brush_event"]),
                cases=[dict(algorithm=k,require_exact=classic and k=="tight") for k in MODES])


if __name__=="__main__":
    store("railclassic",scene(True))
    store("raillib",dict(scene(False),runtime="accelerated"))
