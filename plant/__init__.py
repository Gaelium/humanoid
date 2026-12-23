"""Package 3, the world side: what the simulated robot needs so that the controllers of control/ can be tested.

attempts.py gives a controller more time than the program and moves the scorer's windows by two declared rules
camera.py   measurement model of the wrist camera behind Reading.look
clear.py    scene variant in which the canister that blocks the goal can be moved, with its own request list and table

``control.make`` never imports anything from here. ``score.run`` asks ``robot`` for the simulated robot of every run it scores.

    python -m simq submit --batch NAME --track pkg3 --entry score.run:one --jobs jobs.jsonl
    plant/check_jobs.jsonl holds 60 jobs, 228 runs: 12 requests at five height errors and under mid and firstbuild, with
    and without the options. They were used while building, so they check the code and measure nothing. A job looks like
    {"set": "dev150", "index": 4, "controller": "known", "conditions": ["none", "low+3"], "options": {"feel": true}, "hand": "broad"}
"""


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
    return kind(prog.c, prog, options, camera=eye, seed=seed, **kw)
