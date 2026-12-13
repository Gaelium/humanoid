"""F40h. Match all plate returns, including a geometry partition control."""
from scripts.challenges import store
from scripts.cover_trials import cases as covers
from robot import shield


def cases():
    source=list(covers())
    source.sort(key=lambda c:(c["matched_case"] not in (139,155),c["matched_case"]))
    for c in source:
        del c["cover_probe"]
        forms=["fitted"]
        if c["matched_case"] in (139,143,151,155) and c["build_mass"]=="guard":
            forms.extend(("split","profile"))
        for profile in forms:
            d=dict(c,shield=profile)
            assert shield.validate(d)==profile
            yield d


if __name__=="__main__":
    z=list(cases())
    assert len(z)==72
    store("shieldrack",dict(common={},cases=z))
