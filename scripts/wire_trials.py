"""F38g. Transport age of two paired wrists and the two separate shaft motors."""
from scripts.drive_transfer import bases,command
from scripts.wrist_inertia import MATCH
from scripts.challenges import store
from robot.bus_time import SCHEDULES

CASES=MATCH+(98,99)
CONTROLS=(26,50,74,98)
ORDER=("three","four","yaw_last")


def modify(c,schedule):
    settings=dict(c["wrist_clock"],wire=schedule)
    return dict(c,wrist_clock=settings)


def trials():
    refs=bases()
    for tag in SCHEDULES:
        for i in CONTROLS if tag=="loop" else CASES:
            yield modify(command(refs[i]),tag)


def clean(metrics):
    return dict({k:v for k,v in metrics.items() if k!="wrist_bus"},
                jaw_drive={tag:{k:v for k,v in data.items() if k!="bus"}
                           for tag,data in metrics["jaw_drive"].items()})


def controls(g):
    a=g["wiretime"]
    assert [r["initial"] for r in a]==list(trials())
    pool={r["initial"]["wrist_case"]:r for r in g["wristpwm"][36:]+g["drivetools"]}
    for r in a[:len(CONTROLS)]:
        ref=pool[r["initial"]["wrist_case"]]
        assert ref["assets_sha256"]==r["assets_sha256"]
        assert clean(r["metrics"])==ref["metrics"]
        assert r["events"]==ref["events"]
    return pool


def select(g):
    controls(g)
    for tag in ORDER:
        group=[r for r in g["wiretime"] if r["initial"]["wrist_clock"]["wire"]==tag]
        if len(group)==len(CASES) and all(r["outcome"]=="pass" for r in group):
            return tag
    raise ValueError("No complete bus comparison. Isolate phase and axis first.")


if __name__=="__main__":
    store("wiretime",dict(common={},cases=list(trials())))
