"""Shared transmission behind the same opposing fingertips. F34a."""
from scripts.rack_times import probes,store


def series(c,spring="staged",plant="m1",dt=.0005,**extra):
    case=dict(c,jaw_drive="series",jaw_wait=1.,series=dict(plant=plant,spring=spring,**extra),dt=dt)
    case.pop("probe_cap",None)
    if c.get("probe_force"):
        case.update(probe_s=5.5)
    return case


def approaches():
    return [series(c,k,m) for k in ("stiff","linear","staged")
            for m in ("m1","m6") for c in probes()[:6]]


if __name__=="__main__":
    store("seriesprobe",dict(common={},cases=approaches()))
