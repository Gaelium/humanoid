"""Plain words for a stranger: task, controller, errors, what went wrong first, the verdict and its cause. Pure functions of the record
and take. All that a clip says about a run comes from here, so that film/proof.py can hold every sentence against the record.
"""
import re

import numpy as np

import bodies
from control import force as squeeze
from score import conditions, controllers, observe, verdict, way

from . import look

TASKS = dict(cup="Move the cup to the green ring", mug="Move the mug to the green ring", bowl="Turn the bowl and set it on the green ring",
             plate="Turn the plate and set it on the green ring", spoon="Move the spoon to the green ring", block="Move the block to the green ring",
             scrubber="Wipe the table with the sponge", drawer="Pull the drawer open", cupboard="Open the cupboard door",
             shelf="Pull the jar forward on the shelf", handoff="Pass the box from one hand to the other", bin="Lift the bin with both hands",
             sink="Lift the cup out of the sink", rack="Lift the cup out of the dish rack", palmbrush="Scrub the table with the brush")
NOUNS = dict(cup="cup", mug="mug", bowl="bowl", plate="plate", spoon="spoon", block="block", scrubber="sponge", drawer="drawer", cupboard="cupboard",
             shelf="jar", handoff="box", bin="bin", sink="cup, sink", rack="cup, rack", palmbrush="brush")
THINGS = dict(sink="cup", rack="cup", cupboard="cupboard door")
OPEN = dict(drawer=(120, "mm"), cupboard=(24, "degrees"))                                       # robot/home.py, gate "open"
TURNED, WIPED_MM, WIPED_N = 10., 120., 30.                                                      # gates "reorient" and "work"
SEEN = dict(xy_mm=10., dz_mm=5., width_error_mm=5., height_mm=6., angle_deg=6.)                 # robot/home_percept.py, pose_score
PHASES = {"Stand by": "wait", "Approach": "drive to the place", "Park": "stop there", "Reach": "move the arm over", "Advance": "drive closer", "Enter": "bring the fingers to it",
          "Descend": "lower the hand", "Grip": "close the fingers", "Lift": "lift", "Show": "hold it up", "Pull": "pull", "Transfer": "carry", "Carry": "carry", "Present": "hold it out",
          "Ready": "bring the other hand closer", "Receive": "bring the other hand", "Share": "hold it with both hands", "Yield": "let go with the first hand",
          "Separate": "part the hands", "Clear donor": "move the first hand away", "Lower": "carry it down", "Press": "press down", "Wipe": "wipe",
          "Approach support": "carry it down", "Tare": "hold still to measure", "Place": "set it down", "Land": "set it down", "Release": "open the fingers", "Clear": "move the hand away",
          "Clear lip": "move the hand out", "Withdraw": "take the hand away", "Settle": "wait", "Tuck": "fold the other arm away"}
# The switches of package 3 (control/__init__.py, score/controllers.py): what each of them adds, for a stranger
STEPS = dict(feel="feels for the table", look="looks again", eye="looks with a camera on its hand", centre="centres the hands", retry="tries twice", clear="clears the way", roomy="plans with more room", wide="searches longer",
             cabinet="looks for the cabinet", rears="looks for the side walls", second="second camera", tops="judges how high the side counters are", board="checks the shelf above",
             mug="has a second way to see a mug", ample="prefers plans that stand more errors", edge="feels where the table ends", land="pauses before letting go", gentle="sets things down softly",
             guard="stops when something pushes back", cells="stops when a force sensor breaks", force="grips cups, mugs, jars, dishes and bins hard",
             unfold="unfolds its arms earlier where space is tight", stroke="plans longer wipes", walls="looks farther out for side walls", stem="tries grips that fit a spoon",
             beside="sees more of the side walls", loft="tries more grips on a sponge", dry="holds a brush higher", deeper="reaches in again if a cup slips out", pace="moves slower near the table",
             upward="tilts its fingers up under a low shelf", handle="holds a spoon by its end", ride="carries by moving one joint at a time", both="tries more grips with two hands", reread="reads its picture twice",
             lower="lowers an arm before it looks", wipe="presses a sponge more evenly",
             sight="looks at its own hands before it grips", nearer="drives closer for a second look if it finds no way")
HANDS = dict(broad="Hands: older design, both arms", cad_pair="New hands: slim left, broad right", cad_broad="New hands: broad on both arms", cad_slim="New hands: slim on both arms",
             sprung="Hands: older, with sprung tips", eyed="Hands: older, with a camera")          # bodies/__init__.py
WATCHES = "notes when something pushes back"        # the guard with watch: it never stops a run
INSIDE = {("wide", "stem")}      # settings of a switch that are a step of their own (control/wide.py). All others only say how a switch does its work, see settings
DETAILS = {("feel", "far"): "far places", ("feel", "over"): "a way over dishes", ("centre", "share"): "a hand that gives way", ("gentle", "stand"): "loosely held bins", ("gentle", "fade"): "slow letting go",
           ("gentle", "follow"): "following bins down", ("gentle", "level"): "level hands",
           ("gentle", "firm"): "a firm grip before the lift", ("gentle", "edge"): "slow first edges", ("gentle", "middle"): "an eye for the middle of a bin",
           ("centre", "rest"): "hands that stand still", ("sight", "second"): "the play of its joints reckoned in", ("sight", "sent"): "that play reckoned once more from what it sent", ("force", "near"): "22 N on some dishes", ("force", "box"): "20 N on boxes"}        # the settings of round 7 in the small print, in plain words. The numbers are those of plant/plan7.py
AT = dict(cup="with cups", mug="with mugs", bowl="with bowls", plate="with plates", spoon="with spoons", block="with blocks", scrubber="with sponges", drawer="at drawers", cupboard="at cupboards", shelf="at shelves",
          handoff="with boxes", bin="with bins", sink="at the sink", rack="at the dish rack", palmbrush="with brushes")         # where a switch holds that plant/candidate8.py asks for some tasks only (control/__init__.py, chosen)
ASSUMED = dict(tops="Assumed, not seen: every side counter is level where the picture does not show it. Thin things on it are mostly missed",
               edge="Assumed, not seen: the table and the draining board end where they do in the simulated kitchens. If not, the hand is moved wrong",
               force=f"The robot grips cups, mugs and jars with {squeeze.MOST:g} N, bins with {squeeze.BIN:g}, dishes with {squeeze.DISH:g}. Nothing breaks in this simulation: a thin cup is untested",
               lower="Assumed, not seen: nothing stands right in front of the robot, where it lowers an arm before it looks",
               nearer="Assumed, not seen: the floor up to 0.3 m farther in is free, where the robot drives closer for a second look",
               wipe="Assumed, not felt: a sponge or brush drags on the table with half of what it is pressed with",
               sight="Assumed: the hands look as drawn and do not shine. A moved camera is then corrected in full, a turned one in part",
               fitted="Assumed: the joint sensors show the play of the gears, about the same in all joints. A robot that has turned does not notice it",
               sent="Assumed: each joint has gone where the robot sent it, and lies on the side of its play from which it came",
               reread="Assumed, not seen: nothing hangs under a shelf lower than its front edge, and small round things there are the cans",
               stroke=f"For a wipe the robot plans {1e3 * controllers.STROKE:.0f} mm if it can, because the test asks for {WIPED_MM:.0f} mm. That says nothing about a cleaner table",
               **dict.fromkeys(("dry", "deeper", "loft", "share"), "Assumed, not seen: brushes like the simulated one, boxes as wide as they look, hands a bit low, the room as far off as the object"),
               **dict.fromkeys(("handle", "box"), "Boxes are held with 20 N, a spoon at the end of its handle with 15. Nothing breaks in the simulation: a soft box is untested"),
               near="Some dishes are held with 22 N. Nothing breaks in the simulation: a thin plate is untested", **dict.fromkeys(("beside", "far", "level"), "Assumed, not seen: side walls and the table round a dish are as in the simulated kitchens, and the lifts as stiff"))
                    # by switch, on every end card, also of a run in which the step had nothing to do: a spoon is not gripped hard, and nobody wipes with a mug. So each sentence names what it is about.
                    # The steps of plant/candidate7.py share two sentences, because one each would not fit on a card, and those that
                    # fell out of round 7 have two of their own, so that no card says what its robot did not do
OLD = {0: "Old scoring rule, from before 23 December 2026, 13:00 UTC: a hit shorter than 20 ms does not count, however hard",
       1: "Old scoring rule, from before 24 December 2026: it does not count when the object was pushed to its goal, not carried"}       # by the number of the rules, see film/pick.py
CONTROLLERS = dict(known="told where everything is", camera="works from one camera picture")
CAMERAS = {"look", "eye", "second", "sight"}        # switches that take pictures also for a robot that was told where everything is (control/__init__.py)
STAGES = dict(reaching="it went wrong before the hand closed", gripping="it went wrong while the hand closed", carrying="it went wrong between the grip and the release",
              releasing="it went wrong while letting go or after it", refusing="it found no safe way", controller="its program broke or ended the run too early",
              simulation="the simulator or the program broke, not the robot")
SIDE = dict(a="left", b="right")
PARTS = (("l(pad|strip|nose|stem)|r(pad|strip|nose|stem)", "fingers"), ("palm|carrier|guide", "hand"), ("yoke|pitch.*|gear.*|pinion.*|spindle|trunnion|case|tail|unit|extra|(arm|shoulder|end|cheek|motor|cage|bolts|jacks|plate|heel|back|mid|near|bridge|cable)[lr]", "wrist"),       # from case on: robot/package.py, UNITS
         ("fore|riser|drop|yawcase|beltcase", "forearm"), ("upper|block|ballast", "upper arm"))
WHEELS = dict(lefttire="left wheel", righttire="right wheel")
ROOM = (("surface", "table"), ("draining_board", "draining board"), ("basin", "sink floor"), ("upper_unit", "wall cabinet"), ("tine.*|wire.*|basket.*", "dish rack"),
        ("lip.*|tap|spout", "sink"), ("neighbor.*", "canister"), ("back_wall|partition.*", "wall"), ("side_return|opposite_return|observed_side.*", "side panel"),
        ("upper_shelf|shelf_side.*", "shelf"), ("lintel|sill|side.*|inside_back", "cabinet"), ("case|plinth|panel.*|knob.*|edge.*|bench", "cabinet below"), ("floor", "floor"),
        ("box|caster|leftmast|rightmast|cross_tie|riser-1|camera_seat|depth_unit", "robot body"))           # an arm can hit its own robot: dev150 request 9 with the second candidate
SLIP_MM = 8.            # robot/home.py, gate "slip": as far as the object may move in a hand that has to hold it. No verdict of today asks for this gate
AGAIN = 1.              # s: a part that the robot touches again within this time is one event, not two
LATE = .0075            # s, one tick and a half
CAUGHT = 4              # ticks of 5 ms that a hand has to hold what fell, or it was not caught yet


def lookup(name, table):
    return next((word for pattern, word in table if re.fullmatch(pattern, name)), None)


def noun(r):
    task = r["request"]["task"]
    return THINGS.get(task, NOUNS[task])


def part(name):
    """-> words for a geom of the arms or a wheel, or None"""
    if name in WHEELS:
        return WHEELS[name]
    if name[:1] in SIDE and (word := lookup(name[1:], PARTS)):
        return f"{SIDE[name[0]]} {word}"
    return None


def fingertip(name):
    return bool(re.fullmatch("[ab][lr](pad|strip|nose)", name))


def thing(name, article, task):
    if name in article:
        return THINGS.get(task, NOUNS[task])
    return "shelf" if (task, name) == ("shelf", "surface") else lookup(name, ROOM) or part(name) or "something"


def unseen(r):
    """Parts of the room that the camera missed. A run that was refused has a word there instead of a list."""
    z = r["metrics"].get("unseen")
    return z if isinstance(z, list) else []


def hit(a, b, article, task, missed=(), verb="hit"):
    """What a contact of two geoms was. -> (sentence, the same in a few words)"""
    if not part(a):
        a, b = (b, a) if part(b) else (a, b)
    me, it = part(a) or "robot body", thing(b, article, task)
    if part(b) and me == it and "fingers" in me:
        return f"The {me} closed on nothing", "fingers closed on nothing"
    if b in missed:
        return f"The {me} {verb} the {it}, which the robot had not seen", f"{verb} unseen {it.split()[-1]}"
    return f"The {me} {verb} the {it}", f"{verb} the {it}"


def phase(name):
    """A step of the program in words: what the robot is trying, not what happens. One that is not listed keeps its name."""
    plain = name.lstrip("+")
    return PHASES.get(plain, plain.lower())


def believed(r):
    """For every stop at which the robot looked at its own hands, whether it believed what it saw of at least one of them (control/sight.py): [True or False]. Where it did not, the hands go on as before. Two stops can have
    one name, so a new one begins where the name changes or a hand comes again. Empty for a run that stopped itself, because that stores no looks."""
    out, seen = [], None
    for x in ((r["metrics"].get("controller") or {}).get("sight") or {}).get("looks") or ():
        if seen is None or seen[0] != x["at"] or x.get("hand") in seen[1]:
            out, seen = [*out, False], (x["at"], set())
        seen[1].add(x.get("hand"))
        out[-1] |= bool(x.get("used"))
    return out


def steps(take):
    """The steps of a run in words, in order: [(time, words)]. A "+" marks a phase that package 3's controller has added (control/). What such a step is for
    depends on where it stands: before the first grip it belongs to feeling, looking or thinking, after it to a second attempt."""
    r = take["record"]
    names, parts = [name for name, _ in take["about"]["phases"]], r["metrics"].get("controller") or {}
    ground = "surface" if r["request"]["task"] in ("shelf", "sink", "rack") else "table"
    gripped, again, felt, out = False, False, False, []
    stops = believed(r)
    stops = iter(stops if len(stops) == sum(name.startswith("+Sight") for name in names) else ())
    for n, (name, t) in enumerate(take["about"]["phases"]):
        extra, first = name.startswith("+"), name.lstrip("+").split()[0]
        if not extra:
            again |= name == "Grip" and gripped
            text = phase(name)
            if name == "Grip":
                text += " and centre the hands" * bool((parts.get("centre") or {}).get("on"))
                text = "second attempt: " * again + text
                gripped, felt = True, False
        elif name == "+feel edge":                                  # control/edge.py. It ends before the hand goes to the article
            text = f"feel for the edge of the {ground}"
        elif first == "feel":
            text, felt = f"feel for the {ground}", True
        elif first == "Edge":
            text = f"take the hand to and from the edge of the {ground}"
        elif first == "Halt":
            text = "stop: something is in the way"
        elif first == "Look":
            text = "look again from close by"
        elif first == "Sight":                                      # control/sight.py: the camera on its head sees the hands
            text = "look at its own hands" + {True: " and correct them", False: " and change nothing", None: ""}[next(stops, None)]
        elif first == "Think":
            text = "stand still and think longer"
        elif first == "Probe":
            text = "take the hand back" if felt and "+feel" not in names[n + 1:] else f"bring a hand over to feel for the {ground}"
        elif first == "Back":
            text = f"lift the hand off the {ground}" if felt else "the grip failed: let go and move back"
        elif first == "Clear":
            text = "clear the way first"
        elif gripped:                                               # control/core.py plays the way in once more
            text = f"second attempt: {phase(name)}"
        else:
            text = f"{phase(name)} (extra step)"
        out.append((t, text))
    return out


def room(r):
    return "familiar room" if r["request"]["familiar"] else "unfamiliar room"


def switches(options):
    """The switches that are on, those of the planner among them: {name: settings or True}"""
    flat = {**{k: v for k, v in options.items() if k != "planner"}, **(options.get("planner") or {})}
    flat.update({b: flat[a][b] for a, b in INSIDE if isinstance(flat.get(a), dict) and b in flat[a]})
    flat = {k: v for k, v in flat.items() if (k, v) != ("mug", "direct") and k != "wrist"}      # the usual way to see a mug, by its name; and the wrist is a part of the robot, see designed
    order = [*STEPS, *sorted({*flat} - {*STEPS})]
    return {k: flat[k] for k in order if flat.get(k)}


def limits(v):
    """For which objects alone a switch holds, in brackets, or nothing. The words are those of the controller, not of one run: a grid shows one controller with many objects."""
    only, never = held(v)
    return f" (only {only})" * bool(only) + f" (not {never})" * bool(never)


def held(v):
    """The same as two pieces of a sentence: at which objects alone, and at which not."""
    v = v if isinstance(v, dict) else {}
    return [" and ".join(AT[x] for x in v.get(k) or ()) for k in ("tasks", "skip")]


def plain(k, v):
    """What a switch adds, for a stranger. A guard that only watches stops nothing."""
    return (WATCHES if k == "guard" and isinstance(v, dict) and v.get("watch") else STEPS.get(k, k)) + limits(v)


def blind(r):
    """Was this robot told where everything is, and had no camera at all? A viewer takes it for one that sees unless the film says so."""
    return r["controller"] == "known" and not {*switches(r["options"])} & CAMERAS and r["hand"] != "eyed"


def sees(r, many=False):
    """What a robot has to go by, for a stranger. Not every one works from one picture: with sight the camera on its head sees its own hands later on, with nearer it looks a second time where it finds no way, and with the
    three studies another camera looks as well. The words are those of the controller, as in limits. many: of two robots."""
    on, s = switches(r["options"]), "" if many else "s"
    if r["controller"] != "camera":
        return CONTROLLERS.get(r["controller"], r["controller"])
    if on.keys() & (CAMERAS - {"sight"}):
        return f"work{s} from several camera pictures"
    first = "one camera picture" + " or two" * ("nearer" in on)
    return f"plan{s} from {first} and later take{s} more of {'their' if many else 'its'} own hands{limits(on['sight'])}" if "sight" in on else f"work{s} from {first}"


def given(r):
    """The same as a sentence for the end card, where the column with the controller is gone."""
    return "The robot was told where everything stands, and it used no camera" * blind(r)


def controller(r, short=False, label=""):
    """The controller with its switches, for example: camera: works from one camera picture + feels for the table. short: for a line that is full, with the
    names of the switches alone. label: a name for all switches together, in their place. What the robot has to go by is said in plain words every time."""
    on, more = switches(r["options"]), [r["body"]] * (r["body"] != "outboard155") + [f"{r['hand']} hand"] * (r["hand"] != "broad")
    who = f"{r['controller']}: {sees(r)}" + ", no camera" * blind(r)
    if label:
        return " + ".join([who, *more, label])
    if short and len(on) > 1:
        return f"{who} + {', '.join([*on, *more])}"
    return "".join([who, *(f" + {x}" for x in [*(plain(k, v) for k, v in on.items()), *more])])


def designed(r):
    """Had this run the wrist of the drawings, with its size, its weight and a force sensor that errs (bodies.DESIGNS, drawn)? SystemExit for any other wrist than that one and the light one of the simpler robot: the
    sentences below would be false."""
    wrist = r["options"].get("wrist")
    if wrist and wrist != bodies.DESIGNS["drawn"]["wrist"]:
        raise SystemExit(f"This robot was simulated with the wrist {wrist}: film/words.py has words for {bodies.DESIGNS['drawn']['wrist']} alone, and none for this one")
    return bool(wrist)


def robot(r):
    """Which robot this is: its body, its hands, and its wrist where that is the one of the drawings."""
    return (f"Body {r['body']}", HANDS.get(r["hand"], f"Hands: {r['hand']}"), *(WRIST,) * designed(r))


def drawn(r):
    """What stands on an end card when the picture shows more than the simulation knows, and of the drawn wrist, that it does not."""
    return ". ".join([look.SAID] * (r["hand"] in look.HANDS) + [BOXED] * designed(r))


def unbuilt(r):
    """What a printed hand owes the viewer beside its shapes: nobody has made it, and how fast it closes comes from a calculation (hardware/hand/mjcf.py, Closing). So does the weight of the drawn wrist. Empty for all other hands."""
    return UNMADE if designed(r) else UNBUILT if r["hand"] in look.HANDS else ""


def left_out(r):
    """What the simulation of the robot as drawn leaves out: every entry of bodies.LEFT_OUT, in a stranger's words. No count of that robot stands anywhere without it. Empty for the simpler robot."""
    if not designed(r):
        return ""
    if len(LEFT) != len(bodies.LEFT_OUT) or not all(x.startswith(k) for (k, _), x in zip(LEFT, bodies.LEFT_OUT)):
        raise SystemExit("bodies.LEFT_OUT names other things than film/words.py has words for: LEFT")
    some = [text for _, text in LEFT]
    return f"This simulation leaves out what makes a real robot worse: {', '.join(some[:-1])} and {some[-1]}"


def added(r, most=None):
    """The switches in one sentence, for the line under a grid. Empty when there are none. most: say only so many of them, and how many more there are, when one line does not hold them all."""
    on = [plain(k, v) for k, v in switches(r["options"]).items()]
    if most and most < len(on):
        return f"Added: the robot {', '.join(on[:most])}, and {len(on) - most} more {'steps' if len(on) - most > 1 else 'step'}"
    return f"Added: the robot {' and '.join(filter(None, (', '.join(on[:-1]), on[-1])))}" if on else ""


def settings(r):
    """Switches that run with numbers of their own, for the small print. For which objects alone a switch holds stands with its words, see limits. Numbers that it has for some objects alone stand behind their name."""
    own = lambda k, v: " and ".join(DETAILS.get((k, a), f"{a} {b}") for a, b in v.items() if b or (k, a) not in DETAILS)
    said = lambda k, v: f"feeling hand {1e3 * v['beside']:.0f} mm clear of a dish" if k == "feel" and {*v} == {"beside"} else \
        f"up to {max(max(x.values()) for x in v.values()):g} s slower with {', '.join(a for a in v if ' ' not in a)}" if k == "pace" else f"{k} with {own(k, v)}"
    out = []
    for k, v in switches(r["options"]).items():
        if isinstance(v, dict):
            numbers = {a: b for a, b in v.items() if a not in ("tasks", "skip", "more")}
            out += [said(k, numbers)] * bool(numbers) + [f"{k} {AT[task]}: {own(k, x)}" for task, x in v.get("more", {}).items()]
    return ", ".join(out)


def assumed(r):
    """What the controller of this run took for true without having seen it, as sentences: ASSUMES in score/controllers.py for a stranger."""
    on, out = switches(r["options"]), []
    for k in (k for k, x in controllers.ASSUMES.items() if x in controllers.assumes(r["options"], r["controller"])):
        only, never = held(on.get(k))                   # in place of "not seen", so that the sentence still goes into one line under a grid
        out.append(re.sub("^Assumed(, not (seen|felt))?:", f"Assumed {only}:" if only else f"Assumed, not {never}:", ASSUMED[k]) if only or never else ASSUMED[k])
    return [*dict.fromkeys(out)]


def sensor(r):
    """A run whose controller works by force owes the viewer two things: its sensor is a perfect one, and the wrist that carries such a sensor weighs more than the simulated one. The robot as drawn has a sensor
    that errs and that weight, and owes the viewer where both come from. Empty for all other runs."""
    if designed(r):
        return SENSED
    if not {"feel", "edge", "land", "gentle", "guard", "cells"} & {*switches(r["options"])}:
        return ""
    from .claim import heavier
    return f"Each hand has a force sensor, here a perfect one. {heavier()}"


def injected(c):
    """The injected errors one by one, in words. None are left when nothing is injected."""
    numbers = [f"scene shifted by {c['pos_mm']:g} mm"] * bool(c["pos_mm"]) + [f"{abs(c['low_mm']):g} mm {'higher' if c['low_mm'] > 0 else 'lower'}"] * bool(c["low_mm"])
    numbers += [f"joints off by up to {np.degrees(c['zero_mrad'] / 1e3):.1f} degrees"] * bool(c["zero_mrad"])
    return numbers + [f"slack {np.degrees(c['play_mrad'] / 1e3):.1f} degrees"] * bool(c["play_mrad"]) + [f"grip friction at {100 * c['mu_scale']:.0f}%"] * (c["mu_scale"] != 1.)


def errors(c, short=False):
    """The injected errors: known to the viewer, hidden from the controller. Only the joints are drawn between a least and a most
    (score/conditions.py), so only they are off by "up to" something. The scene moves by exactly this much, in a drawn direction."""
    name = {"none": "no errors", "firstbuild": "errors of a first build", "mid": "medium errors", "tuned": "errors of a tuned robot", "firstbuild-high": "errors of a first build, but higher",
            "mid-high": "medium errors, but higher", "firstbuild-turned": "errors of a first build, with a turned camera", "mid-turned": "medium errors, with a turned camera"}.get(c["name"], c["name"])
    numbers = injected(c)
    return name if short or not numbers else f"{name}: " + ", ".join(numbers)


# --- what happened -------------------------------------------------------------------------------
def accidental(take):
    """The contacts of a take without the deliberate touches."""
    felt = [z for z in (take["record"]["metrics"].get("observed") or {}).get("touches", ()) if z["deliberate"]]
    return [z for z in take["touches"] if not (fingertip(z[1]) and any(f["hand"] == z[1][0] and f["start"] - .006 <= z[0] <= f["end"] + .006 for f in felt))]


def began(take, a, b, t, at):
    """-> (time, place) of the first touch of an accident at t. A contact that chatters has no 20 ms in one piece for a while, so the scorer dates
    it late, sometimes after what it brought about. The same limb on the same thing, never apart for AGAIN, is one event."""
    task, article = take["record"]["request"]["task"], take["about"]["article"]
    what = lambda z: {part(z[1]) or thing(z[1], article, task), part(z[2]) or thing(z[2], article, task)}
    mine = what((0., a, b))
    for z in sorted((z for z in accidental(take) if z[0] < t and what(z) == mine), key=lambda z: -z[0]):
        if t - z[0] >= AGAIN:
            break
        t, at = z[0], z[3]
    return t, at


def contact(take, t):
    """(robot geom, other geom, place) of the contact that made the accident at t, or None: the pair that touches longest in the 20 ms
    that the scorer counts, then one with the room, then the earliest. A deliberate touch is no part of it."""
    rows = [z for z in accidental(take) if t - 1e-6 <= z[0] <= t + .0226]
    if not rows:
        return None
    often = lambda z: sum(y[1:3] == z[1:3] for y in rows)
    return min(rows, key=lambda z: (-often(z), bool(part(z[1]) and part(z[2])), z[0]))[1:4]


def ajar(z):
    """A light touch while feeling that the scorer refused for one thing alone: the jaws really stood less open than planned, by more than observe.REAL. The hand did not hit anything."""
    return z.get("fault") == "shut" and z["phase"].startswith(observe.FEEL) and z["peak_N"] <= verdict.TOUCH_N


def ground(take, z):
    """Words for what the fingertips of touch z (metrics.observed.touches) stood on."""
    task = take["record"]["request"]["task"]
    on = next((y[2] for y in take["touches"] if y[1][:1] == z["hand"] and fingertip(y[1]) and not part(y[2]) and z["start"] - .006 <= y[0] <= z["end"] + .006), "surface")
    return thing(on, (), task)


def losers(r, hands):
    """Hands that did not hold at the first loss, by the scorer's rule of who has to (robot/home.py, sample)."""
    t, _, held = r["metrics"]["first_loss"]
    share = r["metrics"]["observed"]["windows"]["share"]
    need = hands if share is None else "b" if t >= share - 1e-6 else "a"
    return [h for h in need if h not in held] or list(need)


def never_held(r, who):
    """Was there no firm grip to lose? The scorer asks for it before the lift (gate "acquire") and, when a box is passed on, before the
    first hand lets go (gate "shared"). A hold lost within verdict.JUST of the grip was never one."""
    m = r["metrics"]
    w, t = m["observed"]["windows"], m["first_loss"][0]
    if w["share"] is not None and t >= w["share"] - 1e-6 and list(who) == ["b"]:
        return "shared" in r["events"]
    return "acquire" in r["events"] or t <= w["take"] + verdict.JUST


def hold(r, who):
    """What became of the grip by the scorer's own checks: "none" was never firm, "late" was firm only after the lift had begun, "lost", or ""
    when these checks passed. first_loss alone says little: it is the first single tick without contact, and the hand may hold on for good after it."""
    m, events, t = r["metrics"], r["events"], r["metrics"]["first_loss"][0]
    w, drop = m["observed"]["windows"], m["observed"].get("drop")
    gone = (1. - (m.get("carry_fraction") or 0.)) * (w["release"] - w["take"])                  # s of the carry without a full hold
    fell = bool(drop) and -LATE <= drop["t"] - t <= gone + LATE                                 # and it did not come back before the fall
    lifted = "lift" not in events
    failed = "pair" in events or fell or not lifted and gone >= verdict.JUST
    if not never_held(r, who):
        return "lost" if failed else ""
    if not failed:
        return "late" if {"acquire", "shared"} & {*events} else ""
    second = w["share"] is not None and t >= w["share"] - 1e-6
    return "late" if not fell and lifted and not second and r["request"]["task"] not in OPEN else "none"


def grip(r, hands):
    """-> (sentence, short, the hands) of the first loss, or None when the hands held"""
    who, it = losers(r, hands), noun(r)
    several, name = len(who) > 1, "The hands" if len(who) > 1 else f"The {SIDE[who[0]]} hand"
    how = hold(r, who)
    if how == "lost":
        return f"{name} lost {'their' if several else 'its'} grip on the {it}", "lost its grip", who
    return how and (f"{name} did not get a firm grip on the {it}" + " at first" * (how == "late"), "no firm grip at first" if how == "late" else "did not get a firm grip", who) or None


def sank(r):
    """The deepest fall of the object between the first grip and the release that no scoring rule calls a drop, because a finger still touched it or because it was short: (when it began, mm), or None. From every tick of the run
    (metrics.track, score/way.py), so None too for a record from before those were kept. It begins when no hand has both fingers on the object any more, and ends when a hand has held it again for CAUGHT ticks, in the air all the while."""
    m = r["metrics"]
    if "slip" not in r["events"] or not m.get("track"):
        return None
    rows, w = way.ticks(m["track"]), m["observed"]["windows"]
    t, z, bits = rows[:, 0], 1e3 * rows[:, 3], rows[:, 6].astype(int)
    firm, best = (bits & 3 == 3) | (bits & 12 == 12), None
    n, last = np.searchsorted(t, w["take"] - 1e-6), np.searchsorted(t, w["release"] - 1e-6)
    while n < last:
        if firm[n] or not n:
            n += 1
            continue
        end = next((k for k in range(n, last - CAUGHT + 1) if firm[k:k + CAUGHT].all()), None)
        if end is None:
            break                               # nobody held it again before the release: that is no catch
        mm = z[n - 1] - z[n - 1:end + 1].min()
        if mm >= SLIP_MM and mm <= m["drift_mm"] + 1. and not (bits[n:end + 1] & way.REST).any() and (best is None or mm > best[1]):
            best = float(t[n]), float(mm)
        n = end + CAUGHT
    return best


def slipped(r):
    """What a card has to tell of an object that moved in the grip by more than SLIP_MM, although no verdict counts it: (when or None, sentence, short, did it fall), or None when it did not."""
    if "slip" not in r["events"] or not r["executed"]:
        return None
    it = noun(r)
    if not (fell := sank(r)):
        return None, f"The {it} slipped {beside(r['metrics']['drift_mm'], SLIP_MM)} mm in the grip", "slipped in the grip", False
    share = r["metrics"]["observed"]["windows"]["share"]
    how = f"When the first hand let go, the second one did not hold the {it} firmly" if share is not None and fell[0] >= share - 1e-6 else f"The grip on the {it} failed for a moment"
    return fell[0], f"{how}: it fell {fell[1]:.0f} mm and was caught", "fell and was caught", True


def hard(r):
    """The first hard hit of a run (metrics.hits, score/verdict.py), or None. A record from before the rule for hits has none."""
    return min(verdict.hard_hits(r), key=lambda z: z["start"], default=None)


def itself(take, z, accident):
    """Is this hard hit the accident itself: the same limb on the same thing, not apart for AGAIN? accident: (robot geom, other geom, first touch) or None"""
    task, article = take["record"]["request"]["task"], take["about"]["article"]
    what = lambda a, b: {part(a) or thing(a, article, task), part(b) or thing(b, article, task)}
    return bool(accident) and what(z["part"], z["thing"]) == what(*accident[:2]) and z["end"] > accident[2] - AGAIN


def moved(r):
    """What the rules of 24 December 2026 for the headline (score/verdict.py, ``carried``) found in a run: [(time, sentence, short)], most telling first. A limit is printed as the scorer has it."""
    out, it, m = [], noun(r), r["metrics"]
    if verdict.pushed(r):
        z, held = m["way"], r["request"]["task"] in (*OPEN, "scrubber", "palmbrush")         # these slide by themselves, so what counts is what they do without a hold
        t = z["push"]["t"] if z["push"] else z["from_s"]
        far = lambda key, limit: f"{beside(z[key], limit)} mm" if z[key] > limit else ""
        mm = lambda limit: f", {limit:.0f} mm is allowed"
        if x := far("pushed_mm", verdict.PUSH_MM):
            out.append((t, f"The {it} was pushed {x} " + ("without a grip on it" if held else "after it was set down") + mm(verdict.PUSH_MM), "pushed, not carried" if not held else "pushed without a grip"))
        elif x := far("dragged_mm", verdict.DRAG_MM):
            out.append((z["from_s"], f"The {it} was dragged {x} instead of carried{mm(verdict.DRAG_MM)}", "dragged, not carried"))
        elif x := far("slid_mm", verdict.LOW_MM):
            out.append((z["from_s"], f"The {it} was pushed {x} without a grip on it{mm(verdict.LOW_MM)}" if held else f"The {it} was dragged {x} instead of carried{mm(verdict.LOW_MM)}", "pushed without a grip" if held else "dragged, not carried"))
        elif z["scrapes"] > verdict.SCRAPES:
            out.append((z["from_s"], f"The {it} scraped along something in {z['scrapes']} places on its way, {verdict.SCRAPES} are allowed", "dragged, not carried"))
        else:
            out.append((t, f"The {it} was turned by {beside(z['turned_deg'], verdict.TURN_DEG)} degrees after it was set down, {verdict.TURN_DEG:.0f} is allowed", "turned on the table"))
    if verdict.far(r):
        z = m["observed"]["at_release"]
        out.append((z["t"], f"The hand let go of the {it} {beside(z['off_mm'], verdict.OFF_MM)} mm from its goal, {verdict.OFF_MM:.0f} mm is allowed", "let go off its goal"))
    if verdict.bore(r) and not ("work" in verdict.wrong_end(r) and m["peak_scrub_N"] > WIPED_N):           # else that is told as the way it ended
        z = max(m["press"]["parts"].values(), key=lambda z: z["peak_N"])
        out.append((z["t"], f"The hand pressed the {it} down with {beside(verdict.tool_N(r), verdict.TOOL_N)} N, {verdict.TOOL_N:.0f} N is allowed", "pressed too hard"))
    return out


def moments(take):
    """What a viewer should see happen, in order: [{t, text, short, bad, at, counts, missed, brief, hard, ajar, caught}]. Times are those of the scorer, only that
    of a contact is its first touch, see began.
    at      where: places, or "article" or the letter of a hand, which film/draw.py looks up
    counts  this alone costs the headline
    hard    the first hard hit, with the time and force in metrics.hits, or the accident when that is the same event. The card tells it in every run that
            failed, whatever else went wrong there
    missed  the part, when the camera had missed what was touched, else ""
    brief   a contact without 20 ms in one piece: no collision for the scorer. Named when the camera had missed the part, or when the run
            is delivered, because a viewer can see it. "brushed" when the record says that it was no hard hit, "touched" when it does not know
    ajar    the accident is a light touch while feeling, with a hand that stood less open than planned: the card says that the rule makes it a collision, not its force
    caught  the object fell and a hand caught it. No rule counts that, and a viewer sees it: told in every run that was delivered, and in the others where no lost grip or drop says it already"""
    r, about = take["record"], take["about"]
    m, article, task = r["metrics"], about["article"], r["request"]["task"]
    seen, missed, out, lost, accident = m.get("observed") or dict(touches=[], accident_s=None), unseen(r), [], not r["delivered_with_touch"], None

    def add(t, text, short, bad=True, at=(), counts=False, missed="", brief=False, hard=False, ajar=False, caught=False):
        out.append(dict(t=float(t), text=text, short=short, bad=bad, at=list(at), counts=counts, missed=missed, brief=brief, hard=hard, ajar=ajar, caught=caught))
    pressed, t0 = [z for z in seen["touches"] if z["peak_N"] > verdict.TOUCH_N], seen["accident_s"]
    if t0 is not None:
        a, b, at = contact(take, t0) or (*m["interference"], None)
        text, few = hit(a, b, article, task, missed)
        # Forces are known for fingertips on the supporting surface only: the touch of this very hand at this very time
        z = next((z for z in seen["touches"] if fingertip(a) and not part(b) and a[0] == z["hand"] and z["start"] <= t0 + .0226 and z["end"] >= t0 - 1e-6), None)
        narrow = bool(z) and ajar(z)
        if narrow:
            where = "the edge of " * ("edge" in z["phase"]) + f"the {ground(take, z)}"
            text, few = f"The {SIDE[z['hand']]} hand felt for {where} with {z['peak_N']:.1f} N, but it was more than {1e3 * observe.REAL:.0f} mm less open than planned", "hand not open enough"
        elif z:
            pressed = [y for y in pressed if y is not z]
            text += f" with up to {z['peak_N']:.0f} N"
        t1, at = began(take, a, b, t0, at)
        accident = a, b, t1
        add(t1, text, few, at=[at] * (at is not None) or ([z["hand"]] if z else []), counts=True, missed=thing(b, article, task) * (b in missed), ajar=narrow)

    def struck(z):
        a, b = z["part"], z["thing"]
        text, few = hit(a, b, article, task, missed)
        at = next((y[3] for y in take["touches"] if {a, b} == {*y[1:3]} and z["start"] - .006 <= y[0] <= z["end"] + .006), None)       # a take has one look per 5 ms: a short hit may lie between
        add(z["start"], f"{text}{',' * (b in missed)} with {beside(z['peak_N'], verdict.HIT_N)} N, {verdict.HIT_N:.0f} N is allowed", few, at=[at] * (at is not None), counts=True,
            missed=thing(b, article, task) * (b in missed), hard=True)
    if lost and (z := hard(r)):
        if itself(take, z, accident):
            out[0]["hard"] = True               # told above, with the accident's time
        else:
            struck(z)
    first = next((z for z in accidental(take) if z[2] in missed or not lost and t0 is None), None)
    if first and any(z["missed"] and first[0] >= z["t"] - 1e-6 for z in out):
        first = None                            # that contact is told already
    if first and (z := next((z for z in verdict.hard_hits(r) if {z["part"], z["thing"]} == {*first[1:3]} and z["start"] - .006 <= first[0] <= z["end"] + .006), None)):
        struck(z)                               # not the first hard hit of the run, but the first contact with a part that the camera missed
    elif first:
        text, few = hit(first[1], first[2], article, task, missed, "brushed" if verdict.knows_hits(r) else "touched")      # an older record does not say how hard
        add(first[0], text, few, lost, [first[3]], missed=thing(first[2], article, task) * (first[2] in missed), brief=True)
    for z in pressed:
        add(z["start"], f"The {SIDE[z['hand']]} fingers pressed on the {ground(take, z)} with {beside(z['peak_N'], verdict.TOUCH_N)} N, {verdict.TOUCH_N:.0f} N is allowed", "pressed too hard", at=[z["hand"]], counts=True)
    for z in seen["touches"]:
        if z["deliberate"] and z["peak_N"] <= verdict.TOUCH_N:
            add(z["start"], f"The {SIDE[z['hand']]} hand feels for the {ground(take, z)}: {z['peak_N']:.1f} N, {verdict.TOUCH_N:.0f} N is allowed", "feels for it", False)
    if lost and "disturb" in r["events"] and seen.get("windows"):          # no contact is recorded for it, because fingertips may touch the object. Told at the grip, the latest it can have been
        add(seen["windows"]["grip"], f"The {noun(r)} was moved {m['prior_mm']:.0f} mm before the fingers closed", "moved it too early", at=["article"])
    if lost:
        if seen.get("drop"):
            add(seen["drop"]["t"], f"The {noun(r)} fell {seen['drop']['fall_mm']:.0f} mm", "dropped it", at=["article"], counts=True)
        if m.get("first_loss") and (got := grip(r, about["hands"])):
            add(m["first_loss"][0], *got[:2], at=got[2])
        for t, text, few in moved(r):
            add(t, text, few, at=["article"], counts=True)
        if m.get("cut_short") and not {*verdict.BROKEN} & {*r["events"]}:
            felt = re.fullmatch(r"internal: hand ([ab]) ran into something on the way in, (\d+) N", m.get("stopped") or "")          # control/gentle.py
            text = f"The {SIDE[felt[1]]} hand felt a push of {felt[2]} N on the way in, and the robot stopped by itself" if felt else "The robot's program ended the run too early"
            add(m["end_s"], text, "stopped by itself" if felt else "ended too early", counts=True)
        for event, text, few in (("tip", "The robot came close to tipping over", "nearly tipped over"), ("schedule", "The steps no longer fit the plan", "left its plan"),
                                   ("solver", "The simulation became unstable", "simulator broke"), ("error", "The program broke", "program broke")):
            if event in r["event_s"]:
                add(r["event_s"][event], text, few, counts=True)
    told = lost and (bool(seen.get("drop")) or bool(m.get("first_loss")) and bool(grip(r, about["hands"])))
    if not told and m.get("track") and (z := slipped(r)) and z[3]:
        add(*z[:3], lost, at=["article"], caught=True)
    return sorted(out, key=lambda z: z["t"])


# --- how it ended ----------------------------------------------------------------------------------
def beside(x, limit):
    """A number to print next to its limit: whole, or with as many digits as it takes to see on which side it lies."""
    return next(text for n in range(9) if (text := f"{x:.{n}f}") and (float(text) != limit or x == limit or n == 8))


def goal(r):
    """How far the end state is from what was asked, with what is allowed. -> sentence"""
    m, task = r["metrics"], r["request"]["task"]
    if task in OPEN:
        least, unit = OPEN[task]
        return f"The {noun(r)} is open by {beside(m['open_result'], least)} {unit}, at least {least} {unit} is wanted"
    return f"The {noun(r)} ended {beside(m['end_mm'], verdict.OFF_MM)} mm from its goal, {verdict.OFF_MM:.0f} mm is allowed"


def ending(r):
    """What the end state lacked. -> (sentence, short), empty when it was right"""
    m, wrong, it = r["metrics"], verdict.wrong_end(r) if r["executed"] else [], noun(r)
    if "place" in wrong or "open" in wrong:
        return goal(r), "ended off its goal" if "place" in wrong else "not open enough"
    if "reorient" in wrong:
        return f"The {it} ended {beside(m['heading_deg'], TURNED)} degrees off its direction, {TURNED:.0f} is allowed", "turned the wrong way"
    if "work" in wrong:
        less, more = m["stroke_mm"] < WIPED_MM, m["peak_scrub_N"] > WIPED_N
        # robot/home.py counts the way only while the hand holds on and the load is right
        text = [f"The {it} wiped {beside(m['stroke_mm'], WIPED_MM)} mm of the table with the right pressure, at least {WIPED_MM:.0f} mm is wanted"] * less
        text += [f"The {it} was pressed on the table with {beside(m['peak_scrub_N'], WIPED_N)} N, {WIPED_N:.0f} N is allowed"] * more
        return ". ".join(text), "wiped too hard" if more else "wiped too little"
    if "stable" in wrong:
        return f"The {it} did not stand still and upright at the end", "did not stand still"
    if "release" in wrong:
        return "The hand did not let go", "did not let go"
    return "", ""


def decided(r, moments):
    """-> (first thing that went wrong, first thing that alone costs the headline); either may be None"""
    return next((z for z in moments if z["bad"]), None), next((z for z in moments if z["bad"] and z["counts"]), None)


def pressed(r):
    """What a run that was delivered did not do, and what no verdict counts, so that the card has to say it: how hard the object was pressed on what carries it, where that is above PRESS_N, and that it slipped or fell in the
    hands. After a fall no card says "no drop": a viewer sees one, so it says what the rule makes of it."""
    peak, it, slip = verdict.press_N(r), noun(r), slipped(r)
    clean = "No collision and no drop" if not slip else f"No collision. {slip[1]}. The scoring rule does not count that as a drop" if slip[3] else f"No collision and no drop. {slip[1]}"
    if peak is None and r["request"]["task"] not in OPEN:
        when = " before and after the wiping" * (r["request"]["task"] in ("scrubber", "palmbrush"))           # while it wipes the task has its own limit, see ending
        return f"{clean}. How hard the {it} was pressed on its support{when} was not recorded"
    if (peak or 0.) <= verdict.PRESS_N:
        return f"{clean}. Nothing was pressed too hard" if slip else "No collision, no drop, and nothing was pressed too hard"
    z = r["metrics"]["press"]
    return (f"{clean}. The {it} pressed on the {thing(z['thing'], (), r['request']['task'])} with up to {beside(peak, verdict.PRESS_N)} N, above {verdict.PRESS_N:.0f} N for {round(z['over_ms']) if z['over_ms'] >= 10. else z['over_ms']:g} ms. "
            "That is not gentle, but it fails no run")


def reason(r, moments):
    """A few sentences under the word FAILED or DELIVERED."""
    if not r["executed"]:
        return "The robot did not move."
    if r["delivered_with_touch"]:
        return f"{pressed(r)}. {goal(r)}." + "".join(f" {z['text']}, too briefly {'and too lightly ' * verdict.knows_hits(r)}to count." for z in moments if z["brief"])
    first, touch = decided(r, moments)
    told = [z for z in ([first] if touch in (None, first) else [first, touch]) if z]
    what = [z["text"] for z in told + [z for z in moments if z["hard"] and z not in told]]
    if any(z.get("ajar") for z in told):
        what.append("The scoring rule counts such a touch as a collision, however light it is")
    end = ending(r)[0]
    if end or touch:
        what.append(end or "The end state is right, but that alone counts as a failure")
    return ". ".join(what or [cause(r)]) + "."


def cause(r):
    """The record's cause in plain words, without a stop, or nothing for a run that has none."""
    why, m, it = r["cause"], r["metrics"], noun(r)
    if why == "none":
        return ""
    if why == "seeing":
        pose = m.get("pose")
        if not r["executed"]:
            said = f"the camera did not find the {it}"
        elif pose and not pose["meets"]:
            said = misjudged(pose, it)
        else:
            met = m.get("interference") or [z["thing"] for z in verdict.hard_hits(r)[:1]]         # as score/verdict.py takes it: a hit between two looks is in no interference
            said = f"the robot had not seen the {thing(met[-1], (), r['request']['task'])}"
    elif why == "gripping" and m.get("first_loss") and "acquire" in r["events"]:
        said = "it did not get a firm grip" + " at first" * (hold(r, "a") == "late")
    elif why == "carrying" and (verdict.pushed(r) or verdict.far(r)) and min(verdict.knocks(r), default=np.inf) >= m["observed"]["windows"]["release"]:
        said = f"the hand did not hold the {it} all the way" if r["request"]["task"] in (*OPEN, "scrubber", "palmbrush") else f"the {it} was not carried all the way to its goal"
    else:
        said = STAGES[why]
    return f"Cause: {why}, {said}"


UNBUILT = "These hands are not built. The time that they need to close is calculated and was never measured"
UNMADE = "Nothing of this robot is built. The time that its hands need to close and the weight of its wrists are calculated and were never measured"
WRIST = "Wrists: as drawn, shown as boxes"
BOXED = "The wrists are shown as the simulation has them: as plain boxes, as large as the drawing makes them. Two more boxes in each arm stand for weight alone and are not shown"        # film/look.py, WEIGHT
SENSED = "Each hand has a force sensor. It errs here, with noise and drift that are calculated or assumed, and no real one has been tried"
LEFT = (("play:", "part of the play in the wrists"), ("bending", "all bending"), ("friction", "the friction of their gears and belts"), ("a hand that falls", "hands that fall when the power goes off"),
        ("the end of the way up", "that a hand can tilt up by only about 20 degrees"), ("cables", "moving cables"), ("noise", "that a real force sensor creeps and its zero can jump"), ("parts that break", "everything that breaks or slips"))       # by how each entry of bodies.LEFT_OUT begins
TUNED = "They are from the set that the programs were developed on"
DEVELOPED = "These counts are from the development set: the programs were developed on these requests"
SEVENTH = {"pace", "dry", "deeper", "beside", "loft", "upward", "handle", "ride", "both", "reread", "sight", "nearer"}        # the steps of rounds 7 and 8 were found on once02 and once03 too, on which the claim about those of plant/candidate6.py was read
LATER = {"force", "unfold", "stroke", "walls", "stem"} | SEVENTH         # and all of these on once01, which nobody had run before when the claim about the older steps was read on it


def tuned(takes):
    """For the card that sets the runs of a film beside a checked claim: a stranger has to know that the runs shown are not those of the claim, and easier ones."""
    return TUNED * all(z["record"]["request"]["set"] == "dev150" for z in takes)


def developed(r, ref):
    """For a card with a count and no checked claim beside it: a stranger has to know that a controller with added steps was developed on the very requests that are counted. The baseline has no such step."""
    on = {*switches(r["options"])}
    seen = dict(dev150=bool(on), once01=bool(LATER & on), once02=bool(SEVENTH & on), once03=bool(SEVENTH & on))
    return DEVELOPED * bool(seen.get(r["request"]["set"]) and ref["count"][1] > 1 and not ref.get("verified"))


def often(ref):
    """For a clip that shows the most common failure: how common it is. Three numbers: among those in which the robot moved, see film/pick.py"""
    if len(ref.get("often") or ()) == 3:
        return " The robot moved in {1} of the {2} failures left. This is the most common cause among those, {0} of {1}.".format(*ref["often"])
    return " This is the most common cause of the failures left, {} of {}.".format(*ref["often"]) if ref.get("often") else ""


def misjudged(pose, it):
    off = dict(pose, height_mm=pose["size_error_mm"][2])
    first = next((k for k, most in SEEN.items() if abs(off[k]) > most), "xy_mm")
    x = abs(off[first])
    return dict(xy_mm=f"the camera placed the {it} {x:.0f} mm away from where it was", dz_mm=f"the camera judged the height of the {it} wrong by {x:.0f} mm",
                width_error_mm=f"the camera judged the width of the {it} wrong by {x:.0f} mm", height_mm=f"the camera judged the size of the {it} wrong by {x:.0f} mm",
                angle_deg=f"the camera judged the direction of the {it} wrong by {x:.0f} degrees")[first]


def short(r, moments):
    """Why it failed in a few words, for a small picture. A part that the camera missed comes first: then the record's cause is seeing."""
    if not r["executed"]:
        return dict(seeing="did not find it", refusing="found no safe way").get(r["cause"], "program broke")
    first, touch = decided(r, moments)
    end = ending(r)[1]
    z = first if end or first and first["missed"] else touch or first
    return z["short"] if z else end or "program broke"


OUGHT = (("hit", "hit something"), ("hand not open", "opened a hand too little"), ("brushed", "hit something"), ("touched", "hit something"), ("fingers closed", "closed its fingers on nothing"), ("pressed", "pressed too hard"), ("nearly", "nearly tipped over"),
         ("dropped", "dropped the object"), ("pushed", "pushed the object"), ("dragged", "dragged the object"), ("turned on", "turned the object on the table"), ("let go off", "let go too far from the goal"), ("ended too early", "stopped too early"), ("stopped by itself", "stopped too early"))


def although(takes):
    """The line under a grid: what failed the runs in these pictures whose object ended right. Only what happened there; empty when there is none."""
    why = [short(z["record"], z.moments) for z in takes if z["record"]["executed"] and not z["record"]["delivered_with_touch"] and not ending(z["record"])[0]]
    said = list(dict.fromkeys(text for start, text in OUGHT if any(w.startswith(start) for w in why)))
    if not said:
        return ""
    if len(said) > 3:                                           # more than the line holds
        return "What goes wrong on the way fails a run, even if the object ended right."
    return f"A run in which the robot {' or '.join(filter(None, (', '.join(said[:-1]), said[-1])))} is a failure, even if the object ended right."


def asked(r):
    """What the end state has to be, in the line under the picture."""
    task = r["request"]["task"]
    if task in OPEN:
        least, unit = OPEN[task]
        return f"The {noun(r)} has to be open by at least {least} {unit} at the end."
    work = f"wipe at least {WIPED_MM:.0f} mm of the table and " if task in ("scrubber", "palmbrush") else ""
    return f"The {noun(r)} has to {work}end on the green ring, at most {verdict.OFF_MM:.0f} mm off its middle. The robot does not see the ring."


# --- the run among others ----------------------------------------------------------------------------
def apart(rooms, short=False):
    """A count told apart by rooms, to be put behind it. rooms: [[delivered, of], [delivered, of]], familiar ones first, or None. Never one count for both without it: the familiar rooms are the easy ones, and a stranger can't know that."""
    if not rooms:
        return ""
    (a, n), (b, k) = rooms
    if not (n and k):
        return f", all in {'familiar' if n else 'unfamiliar'} rooms"
    return f" (familiar rooms {a} of {n}, unfamiliar {b} of {k})" if short else f", {a} of {n} in familiar rooms and {b} of {k} in unfamiliar ones"


def beyond(ref):
    """The count of the requests that the same list holds beside those of the development set, as a sentence. Empty when there are none."""
    z = (ref.get("rooms") or {}).get("beyond")
    return f"The same list holds {z['count'][1]} requests from outside that set: {z['count'][0]} of them were delivered with these errors{apart(z['rooms'])}" if z else ""


def told(ref, c):
    """The count that a run belongs to, and beside it the same count by rooms (film/pick.py, apart). c: the condition in its record, because a count without injected errors has none to point at."""
    if ref.get("unscored"):
        return "Not scored yet: no list has scored this body with these hands and this controller"
    (done, of), what, rooms = ref["count"], f"{NOUNS[ref['count_task']]} requests" if ref.get("count_task") else "requests", ref.get("rooms") or {}
    if also := ref.get("also"):             # two counts of the same requests on the same robot: each beside the errors that it belongs to
        by = lambda c: f"these errors ({', '.join(injected(c))})" if injected(c) else "no errors injected"
        return f"This robot with this controller delivered {done} of {of} requests with {by(c)}{apart(rooms.get('count'))}, and {also['count'][0]} of {also['count'][1]} with {by(conditions.CONDITIONS[also['condition']].record())}{apart(rooms.get('also'))}" + f" ({ref['label']})" * bool(ref.get("label"))
    return f"{done} of {of} {what} delivered by this controller with {'these errors' if injected(c) else 'no errors injected'}{apart(rooms.get('count'))}" + (f" ({'; '.join(filter(None, (ref.get('label'), ref.get('aside'))))})" if ref.get("label") else "") if of else f"There is no count yet: {'this list holds only the run that is shown here' if ref.get('uncounted') else 'the batch is not finished'}"


def ruled(r, ref):
    """Names the old rule on an end card when the count (ref["rule"], see film/pick.py) or the verdict follows it, else nothing. A run that a new scorer judged may
    stand beside a count by the old rule: when the two rules part over this very run, the card says so."""
    n = ref.get("rule") if verdict.knows_hits(r) else 0
    return "" if n is None else OLD[n] + ". In the count this run is delivered" * (verdict.headline(r, rule=n) and not r["delivered_with_touch"])


def source(take, label=""):
    """The settings stand here up to a length for which a card has room, else in the record alone."""
    ref, more = take["ref"], settings(take["record"])
    more = "settings as in its record" if len(more) > 200 else more
    return f"{label + ', ' if label else ''}batch {ref['batch']}, request {ref['index']} of {take['record']['request']['set']}, commit {take['commit'][:9]}" + f", {more}" * bool(more)


def said(take, moments, ref):
    """Everything that the clips say about one run, by where it stands. moments: those of this module for this take."""
    r = take["record"]
    return dict(title=TASKS[r["request"]["task"]], where=room(r), robot=" | ".join(robot(r)), drawn=drawn(r), unbuilt=unbuilt(r), left_out=left_out(r), developed=developed(r, ref), controller=controller(r), controller_short=controller(r, True), given=given(r), beyond=beyond(ref), errors=errors(r["condition"]),
                errors_short=errors(r["condition"], True), asked=asked(r), steps=steps(take) if r["executed"] else [], moments=moments, reason=reason(r, moments), cause=cause(r), often=often(ref),
                short="" if r["delivered_with_touch"] else short(r, moments), count=told(ref, r["condition"]), rule=ruled(r, ref), assumed=assumed(r), sensor=sensor(r), source=source(take))
