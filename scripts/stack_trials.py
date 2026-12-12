"""F31. No reset between top pinch, lift, laying down and release."""
from scripts.jaw_rate import config,save


def setup():
    return dict(config(),model="stack",task="stack",layers=2,design="packed",
                size=[.160,.280],mesh=[17,29],half_span=.084,spacing=.190,
                axial_damping=88.,reflected_kg=.04,release_gap=.048,
                start_label="Two free sheets / unmodified plane / guided hands")


def cases():
    yield dict(gripper="round",carry="middle",hover=True)
    for path in ("middle","leading"):
        for g in ("fixed","roller","round","stepped"):
            yield dict(gripper=g,carry=path)


if __name__=="__main__":
    save("stackpilot",setup(),list(cases()))
