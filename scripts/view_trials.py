"""G8. Actual onboard depth visibility before an opening move."""
from robot.home_view import EYES
from robot.home_layout import FULL
from robot.home_domain import CELLS
from scripts.challenges import store

STARTS=(("nominal",71203),*((cell,610420) for cell in CELLS))


def views():
    return dict(common=dict(model="home_view",mode="A",design="outboard155"),
                grid=dict(camera_mount=list(EYES),task=list(FULL)),
                cases=[dict(seed=seed,cell=cell) for cell,seed in STARTS])


if __name__=="__main__":
    store("onboard",views())
