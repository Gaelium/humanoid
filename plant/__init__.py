"""Package 3, the world side: what the simulated robot needs so that the controllers of control/ can be tested.

attempts.py gives a controller more time than the program and moves the scorer's windows by two declared rules
camera.py   measurement model of the wrist camera behind Reading.look
sprung.py   hand with sprung fingertips, a model edit
clear.py    scene variant in which the canister that blocks the goal can be moved, with its own request list

``control.make`` never imports anything from here. Everything is scored by ``score.run``; ``one`` is its entry with three
additions that belong in files of other packages (listed in the answer of package 3): the hand "sprung", conditions
with a height error alone (``low+3``: hands 3 mm lower than believed) and the controller's own log in the record.

    python -m simq submit --batch NAME --track pkg3 --entry plant:one --jobs jobs.jsonl
    plant/check_jobs.jsonl holds 60 jobs, 228 runs: 12 requests at five height errors and under mid and firstbuild, with
    and without the options. They were used while building, so they check the code and measure nothing. A job looks like
    {"set": "dev150", "index": 4, "controller": "known", "conditions": ["none", "low+3"], "options": {"feel": true}, "hand": "broad"}
"""
from contextlib import ExitStack
from unittest.mock import patch

LOW = tuple(f"low{z:+d}" for z in range(-6, 7) if z)


def robot(prog, options=None, seed=0, lens=None, **kw):
    """The simulated robot for a controller with these options. ``lens``: fields of plant.camera.Lens. All other
    arguments are those of rig.g7.G7Robot."""
    from . import attempts, camera, clear
    options = options or {}
    eye = None
    if options.get("look"):
        arms = next(s.grip for s in prog.segments if s.name == "Grip")
        eye = camera.Camera(camera.Lens(**(lens or {})), arms, seed)
    kind = clear.Robot if options.get("clear") and hasattr(prog, "canister") else attempts.Robot
    return kind(prog.c, prog, camera=eye, seed=seed, **kw)


def one(p):
    """score.run:one with the additions above."""
    import bodies
    import control
    from rig import record
    from score import conditions, run
    from . import sprung
    sprung.install()
    more = {n: conditions.Condition(n, low_mm=float(n[3:])) for n in LOW}
    made, build = [], control.make

    def make(*a, **k):
        made.append(build(*a, **k))
        return made[-1]
    with ExitStack() as s:
        s.enter_context(patch.dict(bodies.HANDS, sprung={"variant": "sprung"}))
        s.enter_context(patch.dict(conditions.CONDITIONS, more))
        s.enter_context(patch.object(control, "make", make))
        out = run.one(p)
    for r, player in zip([r for r in out["runs"] if r["executed"]], made):
        r["metrics"]["controller"] = record.clean(getattr(player, "log", {}))
    return out
