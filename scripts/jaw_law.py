"""F32b. Separate electrical limits from a change in the reference schedule."""
from scripts.jaw_audit import audit,store


def test():
    return [dict(c,jaw_drive="voltage") for c in audit()]


if __name__=="__main__":
    store("jawcurrent",dict(common={},cases=test()))
    store("jawfree",dict(common=dict(model="rack_test",task="drive",design="packed",seed=32400),
                         grid=dict(dt=[.001,.0005,.00025],transmission=["tendon","pair"],request=[1.07,12.,36.])))
