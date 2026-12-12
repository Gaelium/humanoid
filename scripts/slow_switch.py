"""F32g. Slow the probe without changing its force request or readiness gate."""
from scripts.fixed_rate import probes,select,store


def rows():
    cap=select()
    inputs=[c for c in probes() if c["probe_cap"]==cap]
    return [dict(inputs[i],dt=h,jaw_clock=dict(period=.005,feedback=key),probe_cap=v,probe_s=t)
            for v,t in ((.15,3.5),(.11,4.5),(.08,6.0)) for key in ("fine","difference")
            for h in (.001,.0005,.00025) for i in (0,3,5)]


if __name__=="__main__":
    store("jawslow",dict(common={},cases=rows()))
