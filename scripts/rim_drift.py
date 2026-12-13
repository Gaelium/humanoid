"""F38i. Separate integrated tangential motion from direction and projection."""
from scripts.drive_transfer import command,bases
from scripts.challenges import store

PICKS=(133,134,135,137,138,139,141,142,143)
LABELS=("Control","Half step","Ratio 4","Ratio 16","26 mm")


def trials():
    data=bases()
    for change in ({},{"dt":.000125},{"carry_ratio":4},{"carry_ratio":16},{"lip":.026}):
        for i in PICKS:
            c=data[i]
            assert c["task"]=="unload" and c["seed"]==24000 and c["lip"]==.028
            yield {**command(c),"carry_ratio":8,**change}


if __name__=="__main__":
    store("rimdrift",dict(common={},cases=list(trials())))
