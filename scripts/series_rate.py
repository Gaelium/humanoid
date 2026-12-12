"""F34b speed and force, fully crossed."""
from scripts.series_trials import approaches,store


def cases():
    return [dict(c,series=dict(c["series"],speed=s,force=f))
            for s in (.029,.021,.015) for f in (31.5,28.)
            if (s,f)!=(.029,31.5) for c in approaches()[-12:]]


if __name__=="__main__":
    store("seriesrate",dict(common={},cases=cases()))
