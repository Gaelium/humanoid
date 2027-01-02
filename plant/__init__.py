"""Package 3, the world side: what the simulated robot needs so that the controllers of control/ can be tested.

attempts.py gives a controller more time than the program and moves the scorer's windows by declared rules, up to fixed limits
frames.py   further frames of the robot's own depth camera, for the option sight and the planner switch nearer: what they contain and where every number comes from
camera.py   the camera on the hand behind Reading.look. Option look: the old model, not honest, kept for the old lists. Option eye: depth pictures
            of the scene as a real part would see it, with the hand eyed, which carries that part (control/eye.py says which). {"eye": {"model":
            "rays"}} sends places instead of pictures and stands in for them where drawing is too slow
views.py    compares the places found in the pictures with the true ones and with rays. Development only
returns.py  how far the believed height and the believed inner face of a side return are from the true ones, and what the planner does with it. Development only, no physics
unseen.py   public G7 requests that nobody used, and the fixed draw of 40 of them that decides about ample and edge for the camera
candidate.py  the options of the round 4 candidate, the claim about it, and the lists plant/jobs/r4.jsonl (dev150) and claim-r4.jsonl (once01, three sides) made from them. How the lead uses
              the second, and what the separate check found
claimed.py    the plan of evaluation of that claim: four comparisons in a fixed order, then everything else as secondary. Reads finished batches, refuses incomplete ones
round6.py     the five steps of round 6 against the camera's failures: which requests each was tried on, what was expected, how its lists are read
candidate6.py the candidate of round 6: round 4 with these steps, for the camera only
claimed6.py   the claim about it on two new sets read together, once02 and once03: the sentence, the lists plant/jobs/claim-r6-once02.jsonl and claim-r6-once03.jsonl, the sample size, and the reader
claimed8.py   the claim about candidate 8 (candidate8.py) against round 6 on four new sets read together, once04 to once07: the same for it, step by step for the lead, and claim8.json, the plan as data
faults.py   study entries: runs with a broken load cell, at one moment or once in every phase of a program, and a table of two such lists
cells.py    the rules for broken load cells (control/cells.py) played over kept readings: which good runs they would stop, how soon they notice a fault
round5.py   the job lists of round 5 and the decision that each one serves: the printed hand, and load cells that break
guard.py    runs that keep every command and reading, and the guard (control/guard.py) played over them: what good runs show, which it would stop, how soon it stops a hit
clear.py    scene variant in which the canister that blocks the goal can be moved, with its own request list and table

``control.make`` never imports anything from here. ``score.run`` asks ``robot`` for the simulated robot of every run it scores.

    python -m simq submit --batch NAME --track pkg3 --entry score.run:one --jobs plant/jobs/feel.jsonl

plant/jobs/ has one list per comparison with the baseline: feel, sprung (hand sprung, with feel), look, retry (with feel) and all
(hand sprung, look, feel, retry). Each holds 120 jobs, 480 runs: the first 60 requests of dev150, controllers known and camera,
conditions none, tuned, mid, firstbuild. They were made with score.run jobs --first 60 --more '{"options": ...}'.
PUT ASIDE (lead's decision, 24 December 2026): the options retry, look and eye. score.run refuses them in a scored run, so their lists look, retry, all, steps-eye and
steps-eye-retry say "study": true and are in no headline. score/verdict.py, STUDY RUNS, has the reasons and the points that are open.
score.table compare wants the same requests on both sides, so cut a longer baseline first (names as score.table prints them):
    python -m simq results BASE | python -c 'import sys, json; [print(x, end="") for x in sys.stdin if json.loads(x)["params"]["index"] < 60]' > base60.jsonl
    python -m score.table compare base60.jsonl@known 'NAME@known feel=true'
Lists for a claim, second round: all 150 requests of dev150, conditions none, tuned, mid, firstbuild and firstbuild-high (the table 6 mm the
other way), to be compared with base04; p3d-steps was compared with base03. Every switch is new and off by default. known and camera, 300 jobs each:
roomy    planner asks for more clearance first (control/roomy.py)          feel15   feel with 15 mm to the dish alone
centre   two hands give way to the push of one finger (control/centre.py)  wide     more grasps and routes after a refusal (control/wide.py)
steps    roomy, wide, feel15 and centre, for the camera also cabinet and rears
camera alone, 150 jobs each:
cabinet  the overhead cabinet from the same frame (control/see.py)         rears    cabinet, and the partitions beside the back wall
second   rears, and a second depth camera on the left post: hardware the robot does not have, scored apart
mug      a mug whose stem the robot does not find in its frame is fitted by its shape instead of refused. Changes mugs refused as not_seen alone
steps-camera     steps, and with them mug=either, tops (the height of a side return from the rays that pass above it) and board (a shelf board has to stand out from
                 the back wall), both in control/see.py. Of the programs of steps it changes 28: mugs 31, 46 and 106, 23 by tops and 2 by board. plant/returns.jsonl has the plans
                 of tops, board and the study strip, made by plant/returns.py. ASSUMED, and named beside every number won with it: the top of a return is level over the 40 to
                 440 mm beside the robot that the picture does not show (score/controllers.py, ASSUMES)
steps-eye        steps and the depth camera on the hand: jobs need "hand": "eyed" beside "eye". New hardware for the home robot, scored apart
steps-eye-retry  the same, and a second attempt after a failed grip (control/retry.py). For the camera a grip counts as failed from 4 mm or 7 % under the
                 size that it saw: with the 1.5 mm of the known room it let go of a block that it held well (camera, block 5, 4 of 4 runs)
r4               the candidate of round 4, both controllers, to be compared with steps04 and base04: roomy, wide with near (a far end place only when nothing nearer
                 plans with as much room), ample (the plan that stands most errors, control/ample.py), edge (feel where the supporting surface ends, control/edge.py) and land for both,
                 and the seeing switches of steps-camera for the camera; feel with its net, centre, gentle, and the guard watching. ASSUMED for the camera, besides the tops of the returns:
                 the ends of the worktop and the place of the draining board, which edge feels for, are those of the simulated kitchens (score/controllers.py, ASSUMES)
claim-r4         three sides on once01: r4, the options of steps04 and no options, 900 jobs. Nobody submits it before score.sets claim has given its jobs their number
claim-r6-once02, claim-r6-once03   camera with no options, r4 and the candidate of round 6, and known with r4 at mid and firstbuild, 600 jobs each. The same holds for them
claim-r8-once04 to claim-r8-once07   camera with the candidate of round 6 and with candidate 8, all six conditions, 300 jobs each. The same holds for them
Compare steps-eye and steps-eye-retry with steps, not only with base04. centre can change bowl, plate and bin only, wide only what is refused today. rears
builds on cabinet, so compare the two. tuned.json says which requests were looked at for which step. None of dev150 is untouched: all 150 were run with prototypes.
unreachable.json names five requests that no pose of this body reaches; score.table names them beside the headline and counts them all the same.
Seconds that a search or a further look takes are charged: the robot stands still in the phase "+Think". Planning in the usual way is not
charged, as in the baseline.
plant/check_jobs.jsonl holds 60 jobs, 228 runs, on 12 requests that were used while building: they check the code and measure nothing.
"""


def robot(prog, options=None, seed=0, lens=None, own=None, **kw):
    """The simulated robot for a controller with these options. ``lens``: fields of plant.camera.Lens. ``own``: the arguments of plant.frames.Own, which the option sight needs, where it is on for this article. All
    other arguments are those of rig.g7.G7Robot."""
    from control import chosen
    from . import attempts, camera, clear
    options = {k: chosen(v, prog) for k, v in (options or {}).items()}
    eye = None
    if bool(options.get("sight")) != bool(own):
        raise ValueError("The option sight needs a further frame of the robot's own camera (own: plant/frames.py), and nothing else may have one")
    if own:
        from . import frames
        if options.get("look") or options.get("eye"):
            raise ValueError("A reading holds one look: sight goes neither with look nor with eye")
        kw["own"] = frames.Own(**own)
    if options.get("look") or options.get("eye"):
        arms = next(s.grip for s in prog.segments if s.name == "Grip")
        if options.get("look") and options.get("eye"):
            raise ValueError("look is the old camera model and eye the new one: one of them")
        wanted = options.get("eye")
        kind = camera.Rays if isinstance(wanted, dict) and wanted.get("model") == "rays" else camera.Pictures
        eye = kind(camera.Glass(**(lens or {})), arms, seed) if wanted else camera.Camera(camera.Lens(**(lens or {})), arms, seed)
        if isinstance(wanted, dict) and wanted.get("early"):
            eye.on = *eye.on, "Reach"
    kind = clear.Robot if options.get("clear") and hasattr(prog, "canister") else attempts.Robot
    return kind(prog.c, prog, options, camera=eye, seed=seed, **kw)
