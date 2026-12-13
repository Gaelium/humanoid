"""F38z. One changed quantity per comparison. Run all original plate routes."""
from scripts import nose_area,common_nose
from scripts.challenges import store
from robot.cad_load import LEVELS,validate


def cases():
    for a in nose_area.cases():
        if (a["cutback"],a.get("strip_span"))!=common_nose.CHOSEN:
            continue
        for k in LEVELS:
            c=dict(a,build_mass=k)
            assert validate(c)==k
            yield c


if __name__=="__main__":
    from hardware.cad.pad_check import check
    from scripts.cloth_report import groups
    from scripts.drive_sample import reading
    check(local=True)
    z=groups("nosearea")["nosearea"]
    assert max((r for r in z if r["initial"].get("strip_span")==.064),key=lambda r:reading(r)["spring_N"])["case"]==37
    a=list(cases())
    assert len(a)==80
    store("loadprofile",dict(common={},cases=a))
