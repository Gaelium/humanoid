"""Plain words for a stranger: task, controller, errors, what went wrong first, and the verdict. Pure functions of the record and take."""
import re

import numpy as np

from score import verdict

TASKS = dict(cup="Move the cup to the green ring", mug="Move the mug to the green ring", bowl="Turn the bowl and set it on the green ring",
             plate="Turn the plate and set it on the green ring", spoon="Move the spoon to the green ring", block="Move the block to the green ring",
             scrubber="Wipe the table with the sponge", drawer="Pull the drawer open", cupboard="Open the cupboard door",
             shelf="Pull the jar forward on the shelf", handoff="Pass the box from one hand to the other", bin="Lift the bin with both hands",
             sink="Lift the cup out of the sink", rack="Lift the cup out of the dish rack", palmbrush="Scrub the table with the brush")
NOUNS = dict(cup="cup", mug="mug", bowl="bowl", plate="plate", spoon="spoon", block="block", scrubber="sponge", drawer="drawer", cupboard="cupboard",
             shelf="jar", handoff="box", bin="bin", sink="cup, sink", rack="cup, rack", palmbrush="brush")
THINGS = dict(sink="cup", rack="cup")
WANTED = dict(drawer="The drawer has to be open by at least 120 mm at the end.", cupboard="The door has to be open by at least 24 degrees at the end.")     # robot/home.py, gate "open"
PHASES = {"Stand by": "wait", "Approach": "drive to the place", "Park": "stop there", "Reach": "move the arm over", "Advance": "drive closer", "Enter": "lower the hand",
          "Descend": "lower the hand", "Grip": "close the fingers", "Lift": "lift", "Pull": "pull", "Transfer": "carry", "Present": "hold it out", "Receive": "bring the other hand",
          "Share": "hold it with both hands", "Yield": "let go with the first hand", "Separate": "part the hands", "Clear donor": "move the first hand away", "Press": "press down", "Wipe": "wipe",
          "Approach support": "carry it down", "Tare": "hold still to measure", "Place": "set it down", "Land": "set it down", "Release": "open the fingers", "Clear lip": "move the hand out",
          "Withdraw": "take the hand away", "Settle": "wait", "Tuck": "fold the other arm away"}
CONTROLLERS = dict(known="told where everything is", camera="works from one camera picture")
CAUSES = dict(seeing="the camera estimate was wrong or missed something", reaching="something went wrong on the way to the object",
              gripping="it did not get a firm grip", carrying="it lost or bumped the object while carrying it",
              releasing="something went wrong while putting it down", refusing="it found no safe way and did not move",
              simulation="the simulator or the program broke")
SHORT = dict(seeing="did not see right", reaching="went wrong reaching", gripping="no firm grip", carrying="went wrong carrying",
             releasing="went wrong letting go", refusing="did not move", simulation="program broke")
ENDS = dict(place="The {} ended too far from its goal", stable="The {} did not stand still at the end", reorient="The {} ended turned the wrong way",
            open="The {} was not opened far enough", work="It wiped too short a way or pressed too hard", release="The hand did not let go")
PARTS = (("l(pad|strip|nose|stem)|r(pad|strip|nose|stem)", "fingers"), ("palm|carrier|guide", "hand"), ("yoke|pitch.*|gear.*|pinion.*|spindle|trunnion", "wrist"),
         ("fore|riser|drop|yawcase|beltcase", "forearm"), ("upper|block|ballast", "upper arm"))
ROOM = (("surface|draining_board|basin", "table"), ("upper_unit", "wall cabinet"), ("tine.*|wire.*|basket.*", "dish rack"), ("lip.*|tap|spout", "sink"),
        ("neighbor.*", "object beside it"), ("back_wall|partition.*", "wall"), ("side_return|opposite_return|observed_side.*", "side panel"),
        ("upper_shelf|shelf_side.*|lintel|sill|side.*|inside_back", "shelf"), ("case|plinth|panel.*|knob.*|edge.*|bench", "cabinet below"), ("floor", "floor"))


def lookup(name, table):
    return next((word for pattern, word in table if re.fullmatch(pattern, name)), None)


def part(name):
    """-> words for a geom of the robot, or None"""
    if name[:1] in "ab" and (word := lookup(name[1:], PARTS)):
        return f"{dict(a='left', b='right')[name[0]]} {word}"
    return None


def thing(name, article, task):
    return THINGS.get(task, NOUNS[task]) if name in article else lookup(name, ROOM) or part(name) or "something"


def hit(a, b, article, task):
    """What a contact of two geoms was."""
    if not part(a):
        a, b = (b, a) if part(b) else (a, b)
    me, it = part(a) or "robot body", thing(b, article, task)
    if part(b):
        return f"The {me} closed on nothing" if me == it and "fingers" in me else f"The {me} hit the {it}"
    return f"The {me} hit the {it}"


def phase(name):
    """A step of the program in words: what the robot is trying, not what happens. One that is not listed keeps its name. A "+" marks
    a phase that a controller has added."""
    plain = name.lstrip("+")
    if plain.startswith("feel"):
        return "feel for the table"
    return PHASES.get(plain, plain.lower()) + " (extra step)" * name.startswith("+")


def room(r):
    return "familiar room" if r["request"]["familiar"] else "unfamiliar room"


def controller(r):
    """The controller with its switches, for example: camera (works from one camera picture) + feel"""
    on = [k if v is True else f"{k} {v}" for k, v in sorted(r["options"].items())]
    on += [r["body"]] * (r["body"] != "outboard155") + [f"{r['hand']} hand"] * (r["hand"] != "broad")
    return f"{r['controller']}: {CONTROLLERS.get(r['controller'], r['controller'])}" + "".join(f" + {x}" for x in on)


def errors(c, short=False):
    """The injected errors: known to the viewer, hidden from the controller."""
    name = dict(none="no errors", firstbuild="errors of a first build", mid="medium errors", tuned="errors of a tuned robot").get(c["name"], c["name"])
    numbers = [f"scene {c['pos_mm']:g} mm to the side"] * bool(c["pos_mm"]) + [f"{c['low_mm']:g} mm higher"] * bool(c["low_mm"])
    numbers += [f"joints off by {np.degrees(c['zero_mrad'] / 1e3):.1f} degrees"] * bool(c["zero_mrad"]) + [f"slack {np.degrees(c['play_mrad'] / 1e3):.1f} degrees"] * bool(c["play_mrad"])
    numbers += [f"grip friction {100 * c['mu_scale']:.0f}%"] * (c["mu_scale"] != 1.)
    return name if short or not numbers else f"{name}: " + ", ".join(numbers)


def moments(take):
    """What a viewer should see happen, in order: [{t, text, short, bad, at, contact}]. at: where, "article" or None. Times are those of the scorer."""
    r, about = take["record"], take["about"]
    m, article, task = r["metrics"], about["article"], r["request"]["task"]
    seen, out, noun = m.get("observed") or {}, [], THINGS.get(task, NOUNS[task])

    def add(t, text, short, bad=True, at=None, contact=False):
        out.append(dict(t=float(t), text=text, short=short, bad=bad, at=at, contact=contact))
    pressed = [z for z in seen.get("touches") or () if z["peak_N"] > verdict.TOUCH_N]
    side = dict(a="left", b="right")
    if seen.get("accident_s") is not None:
        t = seen["accident_s"]
        a, b, at = contact(take, t) or (*(m.get("interference") or ("", "")), None)
        text = hit(a, b, article, task)
        z = next((z for z in seen["touches"] if abs(z["start"] - t) < .05), None)
        if z:
            pressed = [y for y in pressed if y is not z]
            text += f" with {z['peak_N']:.0f} N"
        add(t, text, re.sub(r"^The .*? (?=hit |closed )", "", text.split(" with ")[0]), at=at, contact=True)
    for z in pressed:
        add(z["start"], f"The {side[z['hand']]} fingers pressed on the table with {z['peak_N']:.0f} N, the limit is {verdict.TOUCH_N:.0f} N", "pressed too hard", contact=True)
    for z in seen.get("touches") or ():
        if z["deliberate"] and z["peak_N"] <= verdict.TOUCH_N:
            add(z["start"], f"The {side[z['hand']]} hand feels for the table: {z['peak_N']:.1f} N, the limit is {verdict.TOUCH_N:.0f} N", "feels the table", False)
    if not r["delivered_with_touch"]:
        if seen.get("drop"):
            add(seen["drop"]["t"], f"The {noun} fell {seen['drop']['fall_mm']:.0f} mm", "dropped it", at="article")
        if m.get("first_loss"):
            t, _, held = m["first_loss"]
            text = f"One finger lost the {noun}" if held and len(about["hands"]) == 1 else f"The grip on the {noun} was lost"
            add(t, text, "lost its grip", at="article")
        if "tip" in r["event_s"]:
            add(r["event_s"]["tip"], "The robot came close to tipping over", "nearly tipped over")
        if "solver" in r["event_s"]:
            add(r["event_s"]["solver"], "The simulation became unstable", "simulator broke")
    return sorted(out, key=lambda z: z["t"])


def contact(take, t):
    """(robot geom, other geom, place) of the first contact in the 25 ms after t, preferring one with the room."""
    rows = [z for z in take["touches"] if t - 1e-6 <= z[0] <= t + .025]
    return min(rows, key=lambda z: (bool(part(z[1]) and part(z[2])), z[0]))[1:4] if rows else None


def ending(r):
    """What the end state lacked, in words, or an empty text."""
    m, wrong = r["metrics"], [e for e in verdict.wrong_end(r) if e in ENDS] if r["executed"] else []
    noun = THINGS.get(r["request"]["task"], NOUNS[r["request"]["task"]])
    if not wrong:
        return ""
    if "place" in wrong and m.get("end_mm") is not None:
        return f"The {noun} ended {m['end_mm']:.0f} mm from its goal, {verdict.OFF_MM:.0f} mm is allowed"
    return ENDS[wrong[0]].format(noun)


def blame(r, moments):
    """-> (first thing that went wrong, first contact that must not be), either may be None. When the end state is right, the contact is why it failed."""
    bad = [z for z in moments if z["bad"]]
    return next(iter(bad), None), next((z for z in bad if z["contact"]), None)


def reason(r, moments):
    """A few sentences under the word FAILED or DELIVERED."""
    if r["delivered_with_touch"]:
        return "The task was done with no collision, no drop and nothing pressed too hard."
    if not r["executed"]:
        return "The robot found no safe way and did not move." if r["cause"] == "refusing" else f"The robot did not move: {CAUSES[r['cause']]}."
    first, touch = blame(r, moments)
    noun, end = THINGS.get(r["request"]["task"], NOUNS[r["request"]["task"]]), ending(r)
    what = [z["text"] for z in ([first] if touch in (None, first) else [first, touch]) if z]
    if end or touch:
        what.append(end or f"The {noun} ended where it should, but such a contact counts as a failure")
    return ". ".join(what or [CAUSES[r["cause"]].capitalize()]) + "."


def short(r, moments):
    """The same in a few words, for a small picture."""
    first, touch = blame(r, moments)
    z = first if ending(r) else touch or first
    return z["short"] if z else SHORT[r["cause"]]
