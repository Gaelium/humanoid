"""G5c. Same robot. Resolve dish-wall orientation and move off the scoop."""
from scripts.challenges import store
from scripts.route_trials import scenes

TASKS=["bowl","plate","spoon"]


def aligned(nominal):
    cfg=scenes(nominal)
    cfg["grid"].update(task=TASKS,routes=[True],short_end=["","ab"])
    cfg["common"].update(align=True)
    return cfg


if __name__=="__main__":
    store("rimreach",aligned(True))
    store("rimrooms",aligned(False))
