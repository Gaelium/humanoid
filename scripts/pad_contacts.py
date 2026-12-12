"""Isolate representation dependence of the vacuum grasp across five pads."""
from scripts.nose_trials import draw,store


def paired():
    return dict(common=dict(contact_record=True),grid={"shoe":["flat_pair","round_pair"]},cases=list(draw()))


def controls():
    raw=[r for r in draw() if r["origin_batch"]=="tickseat" and r["mode"]=="M"]
    return dict(common=dict(contact_record=True),grid=dict(shoe=["box","flat_mesh","round"]),cases=raw)


if __name__=="__main__":
    store("pairdrive",paired())
    store("meshdrive",controls())
