"""Refine all replicates of the highest passing force, then fastest slew."""
from scripts.cloth_report import groups
from scripts.series_trials import store


def select():
    g=groups("seriesprobe seriesrate")
    rows=g["seriesprobe"][24:]+g["seriesrate"]
    passing=[]
    for j in range(0,72,12):
        x=rows[j:j+12]
        spec=x[0]["initial"]["series"]
        if len(x)==12 and all(not r["events"] for r in x):
            passing.append((spec.get("force",31.5),spec.get("speed",.029),x))
    return max(passing)


if __name__=="__main__":
    f,v,rows=select()
    print(f,v)
    store("seriesstep",dict(common={},cases=[dict(r["initial"],dt=.00025) for r in rows]))
