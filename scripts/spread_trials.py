"""Run an equally long suspended control and the opposing overfolds under contact."""
from scripts.bent_drop import starts
from scripts.jaw_rate import config,initial,save


def settings():
    return dict(config(),model="spread",task="spread",start_label="Loose drop / bare table / guided hands")


def inputs():
    for drop in (1,5):
        base=dict(initial(),**starts()[drop],half_span=.078,end_span=.142,drop_case=drop)
        yield dict(base,hover=True)
        yield dict(base,end_span=.078)
        yield base
        yield dict(base,shoe_span=.044)
        yield dict(base,gripper="fixed")
        yield dict(base,gripper="roller")


if __name__=="__main__":
    save("spreadgrip",settings(),list(inputs()))
