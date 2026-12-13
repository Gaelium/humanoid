"""F37f. Select the one-contact option only at the two brush pairs."""
from scripts.rail_limits import poses
from scripts.wet_motion import matrix
from scripts.challenges import store


def static():
    p=poses()
    p["cases"]=[dict(c,rail_only=True,require_exact=False) for c in p["cases"] if c["algorithm"]=="tight"]
    return p


def dynamic():
    return dict(common={},runtime="accelerated",cpu_rigid=True,
                cases=[dict(c,rail_only=True,signed_center=True) for c in matrix(False)["cases"]])


def fine():
    p=dynamic()
    p["cases"]=[dict(c,dt=dt) for dt in (.000125,.0000625) for c in p["cases"][:4]]
    return p


if __name__=="__main__":
    store("raillocal",static())
    store("wetlocal",dynamic())
    store("wetfine",fine())
