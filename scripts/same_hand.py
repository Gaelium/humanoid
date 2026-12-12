"""F25e same pilot hardware and identical inputs across seven task routes."""
from scripts.challenges import store
from scripts.nose_trials import draw
from scripts.center_trials import floating,guide
from scripts.rinse_hold import inputs
from robot.run import expand


def cases():
    wet=expand(inputs())
    for c in draw():
        name=c["origin_batch"]
        if name=="tickseat":
            c.update(probe_s=2.5,probe_force=1.07)
        if name=="washcheck":
            i=c["origin_case"]
            c=dict(wet[i],origin_batch="rimgate",origin_case=i)
        yield c
    for c in guide()["cases"][:15]:
        del c["probe_only"]
        yield dict(c,probe_force=1.07,origin_batch="stillseat",
                   origin_case=c["seed"]-41000+100*"MEA".index(c["mode"]))


def match():
    return dict(common=dict(shoe="round_pair",contact_record=True),
                grid=dict(center_guides=[floating(680.),floating(260.),{}]),cases=list(cases()))


if __name__=="__main__":
    store("commonhand",match())
