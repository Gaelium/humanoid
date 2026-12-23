"""Package 3, the world side: what the simulated robot needs so that the controllers of control/ can be tested.

attempts.py gives a controller more time than the program and moves the scorer's windows by two declared rules
camera.py   measurement model of the wrist camera behind Reading.look
clear.py    scene variant in which the canister that blocks the goal can be moved, with its own request list and table

``control.make`` never imports anything from here. ``score.run`` asks ``robot`` for the simulated robot of every run it scores.

    python -m simq submit --batch NAME --track pkg3 --entry score.run:one --jobs plant/jobs/feel.jsonl

plant/jobs/ has one list per comparison with the baseline: feel, sprung (hand sprung, with feel), look, retry (with feel) and all
(hand sprung, look, feel, retry). Each holds 120 jobs, 480 runs: the first 60 requests of dev150, controllers known and camera,
conditions none, tuned, mid, firstbuild. They were made with score.run jobs --first 60 --more '{"options": ...}'.
score.table compare wants the same requests on both sides, so cut a longer baseline first (names as score.table prints them):
    python -m simq results BASE | python -c 'import sys, json; [print(x, end="") for x in sys.stdin if json.loads(x)["params"]["index"] < 60]' > base60.jsonl
    python -m score.table compare base60.jsonl@known 'NAME@known feel=true'
plant/check_jobs.jsonl holds 60 jobs, 228 runs, on 12 requests that were used while building: they check the code and measure nothing.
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
