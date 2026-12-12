"""One passive transverse degree of freedom. Does not change or read grasp truth."""
from scripts.slide_load import guide,store


def floating(stiffness,loss=.08):
    return dict(b=dict(stroke=.003,spring=stiffness,drag=8.,loss=loss))


def variants():
    return [dict(center_guides=floating(k),slide_friction=mu,probe_force=f)
            for k in (260.,680.) for mu,f in ((.28,1.25),(.28,1.07),(.10,1.07))]


if __name__=="__main__":
    rows=guide()["cases"]
    store("floatseat",dict(common={},cases=[r|v for v in variants() for r in rows]))
