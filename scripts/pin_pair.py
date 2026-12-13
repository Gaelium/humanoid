"""F39v. Pair opposite signed spring lots without changing geometry or software."""
from scripts import pin_phase,pin_bins
from scripts.cloth_report import groups
from scripts.challenges import store


def select(rows):
    assert len(rows)==2048
    for code in ("01","10"):
        z=[r for r in rows if r["initial"]["series"]["cartridge"][2:4]==code]
        assert len(z)==512 and all(not r["events"] for r in z)
        for i in range(8):
            a=z[i::8]
            assert len(set((r["initial"]["series"]["plant"],r["initial"]["pulse"]) for r in a))==1
            for handle in (min,max):
                yield handle(a,key=lambda r:r["metrics"]["native"]["seat_N"])


def cases(rows):
    base=list(select(rows))
    assert len({r["id"] for r in base})==32
    for j,(_,c) in enumerate(pin_phase.cases(rows)):
        for i in (0,16):
            r=base[i+j%16]
            source=r["initial"]
            assert (source["series"]["plant"],source["pulse"])==(c["series"]["plant"],c["pulse"])
            yield r,dict(c,series=source["series"])


if __name__=="__main__":
    trials=[c for r,c in cases(groups("pinwindow")["pinwindow"])]
    assert len(trials)==864
    store("pinpair",dict(runtime="accelerated",cpu_rigid=True,common=pin_bins.COMMON,cases=trials))
