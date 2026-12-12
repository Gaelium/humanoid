"""Keep the plate clear of both the front rim and the idle brush during rinse."""
import json

from scripts.challenges import SCENES,store

CHANGED=dict(rinse_shift=.017,rail_shift=.028,station_check=True)


def spacing():
    s=json.loads((SCENES/"washmass.json").read_text())
    seeds=[s["cases"][i] for i in (67,0,1,2)]
    s["cases"]=[a|update for a in seeds for update in (dict(station_check=True),CHANGED)]
    return s


if __name__=="__main__":
    store("rimspace",spacing())
    store("rimretry",dict(spacing(),replaces="rimspace"))
