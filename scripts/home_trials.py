"""Freeze integrated development cases. No seed or level selection from outcomes."""
from robot import home_layout as layout
from scripts.challenges import store


def pilot():
    return [layout.trial(k) for k in layout.RIGID]


if __name__=="__main__":
    store("homepilot",dict(common={},cases=pilot()))
