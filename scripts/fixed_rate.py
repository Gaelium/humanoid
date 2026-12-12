"""Fixed motor timing, including possible speed quantization at the output shaft."""
from scripts.probe_rate import select,probes,store

MODES=((.001,"exact"),(.005,"exact"),(.005,"fine"),(.005,"coarse"),(.005,"difference"))


def rows():
    cap=select()
    inputs=[c for c in probes() if c["probe_cap"]==cap]
    return [dict(inputs[i],dt=h,jaw_clock=dict(period=t,feedback=key))
            for t,key in MODES for h in (.001,.0005,.00025) for i in (0,3,5)]


if __name__=="__main__":
    store("jawclock",dict(common={},cases=rows()))
