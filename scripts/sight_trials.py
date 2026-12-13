"""G8b–c. Benchmarks of depth-only initialization and integrated motion."""
from scripts.house_trials import suite
from scripts.challenges import store


def deployments():
    return [row for reset in (True,False) for row in suite(reset)["cases"] if row["mode"]=="M"]


def sight(static=False):
    return dict(common=dict(model="home_percept",camera_mount="right",static_pose=static),
                grid=dict(mode=["A"] if static else ["M","E","A"]),
                cases=[{k:v for k,v in c.items() if k not in ("mode","model")} for c in deployments()])


def sides():
    s=sight()
    s["grid"]["mode"]=["A"]
    s["common"]["sense_sides"]=True
    return s


def lagged():
    from robot.run import expand
    return dict(common=dict(feedback_ms=20),cases=[
        c for s in (sight(),sides()) for c in expand(s) if c["mode"] in ("E","A")])


if __name__=="__main__":
    store("eyefit",sight(True))
    store("sightmove",sight())
    store("sidescan",sides())
    store("readback",lagged())
