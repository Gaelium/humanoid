"""F40d. Two assisted unloads with four recorded overloads on the final handle."""
from robot.series import Spec
from scripts import cover_trials
from scripts.challenges import store
from scripts.cloth_report import groups


def cases():
    selected=[c for c in cover_trials.cases() if c["matched_case"] in (150,154)
              and c["build_mass"]=="margin"]
    assert len(selected)==6
    for c in sorted(selected,key=lambda c:-c["dt"]):
        for pin in (False,True):
            series=dict(c["series"])
            if pin:
                series.update(cartridge="center",pin_inverse=False)
            assert Spec(**series).scale_um==100
            for cap in (None,30.,28.):
                yield dict(c,series=series,handle_cap=cap)


if __name__=="__main__":
    preserved=groups("plateguard")["plateguard"]
    controls=[c for c in cases() if c["handle_cap"] is None and "cartridge" not in c["series"] and c["dt"]>=.000125]
    observed=[r for r in preserved if "spring_force" in r["events"]]
    assert len(controls)==len(observed)==4
    for r in observed:
        assert dict(r["initial"],handle_cap=None,cover_probe=True) in controls
    store("handlecap",dict(common={},cases=list(cases())))
