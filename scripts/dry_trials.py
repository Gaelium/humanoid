"""F39s. Slide-only and rotor-only changes to the reduced equations."""
from scripts.grasp_trials import save
from scripts import pin_port

RULES=("hard","slide","rotor","both")


def cases():
    for law in RULES:
        for i,c in enumerate(pin_port.cases()):
            if i>=160 or c["jaw_tags"]!="a":
                continue
            if law=="hard" and c["series"].get("cartridge")!="center":
                continue
            yield dict(c,friction_model=law,port_case=i)


if __name__=="__main__":
    items=list(cases())
    assert len(items)==256
    save("dryaxis",dict(pin_port.COMMON,device="cpu"),items)
