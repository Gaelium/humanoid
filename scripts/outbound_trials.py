"""F40g diagnostic. Change only the ceramic contact law and observation window."""
from scripts.challenges import store
from scripts import cover_trials


def cases():
    for length in (None,0.,.10,.50):
        for c in cover_trials.cases():
            if c["build_mass"]=="guard" and c["matched_case"] in (139,143):
                del c["cover_probe"]
                yield dict(c,outbound=length)


if __name__=="__main__":
    z=list(cases())
    assert len(z)==24
    store("outbound",dict(common={},cases=z))
