"""F39u. Traverse one slide encoder increment at the earlier force extrema."""
from scripts import pin_bins,pin_trials,pin_match
from scripts.challenges import store
from scripts.cloth_report import groups

SHIFTS=tuple(12.5*k for k in range(-4,5))


def select(rows):
    assert len(rows)==2048 and not any(r["events"] for r in rows)
    for i in range(8):
        z=rows[i::8]
        assert len(set((r["initial"]["series"]["plant"],r["initial"]["pulse"]) for r in z))==1
        for handle in (min,max):
            yield handle(z,key=lambda r:r["metrics"]["native"]["seat_N"])


def cases(rows):
    refs={(round(.001/c["dt"]),c["jaw_tags"],c["series"]["plant"],c["pulse"]):c
          for c in list(pin_trials.cases())[:32]}
    base=list(select(rows))
    for hz,tag in pin_match.PHASES:
        for shift in SHIFTS:
            for r in base:
                c=r["initial"]
                parent=refs[hz,tag,c["series"]["plant"],c["pulse"]]
                d=dict(parent,shift_um=shift,count_trace=True,series=c["series"])
                yield r,d


if __name__=="__main__":
    trials=[c for r,c in cases(groups("pinwindow")["pinwindow"])]
    assert len(trials)==432
    store("pinphase",dict(runtime="accelerated",cpu_rigid=True,common=pin_bins.COMMON,cases=trials))
