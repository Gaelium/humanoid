"""F40a. Reuse all the original E and A coarse controls."""
from robot.cad_load import validate
from scripts import common_nose
from scripts.challenges import store
from scripts.cloth_report import groups
from scripts.drive_sample import reading

BUILD=("assembly","guard","margin")


def cases():
    prior=common_nose.cohorts()["widerack"]
    for i,c in enumerate(prior):
        assert c["mode"] in ("E","A") and c["dt"]==.00025
        fine=dict(c,dt=.000125)
        yield fine
        for model in BUILD:
            for init in (c,fine):
                case=dict(init,build_mass=model)
                assert validate(case)==model
                yield case


if __name__=="__main__":
    orig=groups("widerack")["widerack"]
    assert [r["initial"] for r in orig]==common_nose.cohorts()["widerack"]
    assert max(orig,key=lambda r:reading(r)["spring_N"])["case"]==12
    assert min(orig,key=lambda r:reading(r)["lower_mm"])["case"]==14
    settings=list(cases())
    assert len(settings)==112
    store("plateguard",dict(common={},cases=settings))
