"""Package 6: which robot body and which hand a run uses.

``settings`` returns what is merged into the planner's case, so one scorer and one controller serve every
body. A body or hand that cannot do a task is reported as a refusal, never as an exception.

    case = dict(case, **bodies.settings(body, hand))
    with bodies.using(body, hand):
        ... plan and run exactly as for the reference body ...

``using`` replaces the arm solver, the model builder and, for a 5-axis arm, the grasp generators and the motor law
inside this process, and puts everything back on exit. It does nothing for outboard155 with the broad hand. A body
other than outboard155 has its own design name, which the inherited code rejects, so a run that forgets ``using``
stops instead of quietly measuring the wrong robot. Inside ``using``, a second one for the same body changes nothing.

The cad_ hands are those of package 5 (hardware/hand). Their settings hold ``closing`` as well, the time that they need to close, from their own data. sprung puts the toe of package 5 on the present hand (control/sprung.py). Each needs its package.
"""
import contextlib

BODIES = {"outboard155": {}}
HANDS = {"broad": {}, "sprung": {"variant": "sprung"}, "eyed": {"variant": "eyed"}}


def settings(body="outboard155", hand="broad", wrist=None):
    if body not in BODIES or hand not in HANDS:
        raise ValueError(f"Unknown body {body} or hand {hand}")
    if wrist is not None:                       # the size of the wrist that is drawn, handed on by name as closing is. The planner learns how large it is, and not what it weighs
        from robot import package
        if wrist not in package.UNITS:
            raise ValueError(f"Unknown wrist {wrist}")
        return {**settings(body, hand), "wrist_case": wrist}
    if hand == "sprung":                        # its model must be there before the planner asks for it
        from control import sprung
        sprung.install()
    if hand == "eyed":                          # the broad hand with a depth camera on it
        from control import eye
        eye.install()
    if hand.startswith("cad_"):                 # these say themselves how long they take to close, and the planner waits for it
        from hardware.hand import mjcf
        return {**BODIES[body], **HANDS[hand], "closing": mjcf.Closing.times()}
    return {**BODIES[body], **HANDS[hand]}


ROBOTS = ("outboard155", "outboard155_flat", "aharobot", "xlerobot")
VARIANTS = dict(aharobot_66hz="aharobot", aharobot_own="aharobot", xlerobot_30hz="xlerobot", xlerobot_light="xlerobot")     # with numbers of its makers, bodies/own.py
BODIES.update((name, {"design": VARIANTS.get(name, name)}) for name in (*ROBOTS[1:], *VARIANTS))
HANDS.update(cad_broad={"variant": "hand_broad"}, cad_slim={"variant": "hand_slim"}, cad_pair={"variant": "hand_pair_tube"})
# A robot as its drawings say, by one word: "design" in a job of bodies.trial:one. drawn: the printed hands, slim on the left arm and broad on the right, which say themselves how long they take to close; the
# wrist of hardware/hand/wristcad.py with its weight and its size, which the planner knows; a force sensor that errs as calculated. On outboard155, because that wrist clamps the square tube of this forearm:
# for the flat one its cage would have to be drawn anew. Nothing of it is built. It leaves out what makes a real one worse, LEFT_OUT: ``python -m bodies.trial table BATCH``
# prints that under the counts of every batch with the drawn wrist. score.table alone does not, so nobody quotes a count of it from there without that list.
DESIGNS = {"drawn": dict(body="outboard155", hand="cad_pair", wrist=dict(mass="drawn", plan=True, cell="honest"))}
LEFT_OUT = (
    "play: by the drawing pitch 20 to 26, roll 23 to 33 and yaw 7 to 18 mrad at the joint, by the teeth and the servos, and up to 42, 49 and 18 if the shop cuts as badly as it may (hardware/hand/yoke.py, play). "
    "The simulated joints have 3.5 mrad in the condition none and 15 in firstbuild: too little in both for pitch and roll, for yaw in none",
    "bending of the belt, of the two leaves that hold the force sensor, of cage, yoke and tube. In the simulation all of them are stiff",
    "friction of the drawn gears and belt: the simulated drives keep the friction and the torque of the old wrist",
    "a hand that falls when the power goes: no drive of the drawn wrist has a brake",
    "the end of the way up: by the solids the hand meets the yoke at 19 to 20 degrees, by how far the palm has rolled (hardware/hand/manifest.json, swing). The simulated joint goes 58, and neither planner nor scorer knows better",
    "cables that move with the wrist: only their bend behind the spindle is a box. The cable below the hub stands up to 7.1 mm out of the boxes, the lead into the palm 6.0, the coil in front of the pitch wheels 3.2",
    "noise, rate and steps of a real cell and its converter, its creep (its page: .5 N in an hour under full load), and a zero that jumps when a joint of the sensor slips in a crash. The errors that are "
    "simulated are calculated and taken half as large again. How a jaw closes is calculated too",
    "parts that break or slip: no hand, wrist or article can break in the simulation",
)
_now = []


@contextlib.contextmanager
def using(body="outboard155", hand="broad"):
    settings(body, hand)
    if _now and _now[-1] != body:
        raise RuntimeError(f"{body} inside {_now[-1]}")
    with contextlib.ExitStack() as stack:
        if hand.startswith(("cad_", "sprung")):       # both have a toe that locks when squeezed
            from hardware.hand import onrobot
            stack.enter_context(onrobot.installed())
        if body != "outboard155" and not _now:
            from . import own, planner
            if body in VARIANTS:
                stack.enter_context(own.installed(body, VARIANTS[body]))
            stack.enter_context(planner.installed(VARIANTS.get(body, body)))
        _now.append(body)
        stack.callback(_now.pop)
        yield
