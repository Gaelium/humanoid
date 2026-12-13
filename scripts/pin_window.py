"""F39t. Matched end gaps, independent signed errors in each pin and spring."""
from scripts import pin_bins,pin_trials
from scripts.challenges import store


def base():
    return [c for c in pin_trials.cases() if c["dt"]==.000125 and c["jaw_tags"]=="a"
            and c["series"].get("cartridge")=="center" and not c["series"]["pin_inverse"]]


def cases():
    originals=base()
    assert len(originals)==8
    for code in range(256):
        for c in originals:
            s=dict(c["series"],cartridge=f"w_{code:08b}")
            yield dict(c,series=s)


if __name__=="__main__":
    d=list(cases())
    assert len(d)==2048
    store("pinwindow",dict(runtime="accelerated",cpu_rigid=True,common=pin_bins.COMMON,cases=d))
