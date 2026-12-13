"""F39r. Transfer one unaltered stop pulse to each solver and device."""
from scripts.grasp_trials import save
from scripts import pin_trials

PICKS=(None,"center","drag","opp_low","opp_high")
COMMON=dict(model="pin_port",task="shaft",design="packed155",backend="Warp and native MuJoCo")


def cases():
    original=list(pin_trials.cases())
    for name in PICKS:
        for i,c in enumerate(original[:32]):
            s=c["series"]
            if name:
                s=dict(s,cartridge=name,pin_inverse=False)
            yield dict(c,series=s)
    for index in (397,413):
        yield original[index]


if __name__=="__main__":
    items=list(cases())
    assert len(items)==162
    for name,device in (("pincpu","cpu"),("pincuda","cuda:0")):
        save(name,dict(COMMON,device=device),items)
