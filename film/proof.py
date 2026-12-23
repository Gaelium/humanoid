"""Are the words true? Every sentence that the films would say about the runs of a batch, held against their records.

Two steps. ``contacts`` repeats each run that touched something it should not (the queue does that) and keeps what touched what, when
and where: a record has only the first such pair, without its time. ``main`` then lets film/words.py speak about every run and checks each
sentence with rules of its own, which read the record and never film/words.py. A sentence without a rule counts as wrong.
"""
from collections import Counter
import json
from pathlib import Path
import re
import shutil
import tempfile

import numpy as np

from . import shoot

TICK = .005
WINDOW = .0226          # s after the start of an accident in which its contact must lie: four ticks
OFF_MM, TOUCH_N = 25., 10.
FIRM_MS, JUST = 108. - 1e-3, .15        # robot/home.py asks for this much hold before the lift; score/verdict.py calls a hold lost sooner none
HELD, CLEAR_S, OVERLAP_MS = .9 - 1e-9, .05 - 1e-6, 135. - 1e-3      # and for this share of the carry with a full hold, this long in the air, this long in both hands
APART = 1.              # s without touching after which the same limb on the same thing is another event


def spans(rows):
    """Touching pairs as [first tick, last tick, robot part, other part, place at the first tick], a new one after a tick without contact."""
    out, last = [], {}
    for t, a, b, *place in rows:
        z = last.get((a, b))
        if z is None or t - z[1] > 1.5 * TICK:
            z = last[a, b] = [t, t, a, b, place]
            out.append(z)
        z[1] = t
    return out


def contacts(p):
    """simq entry. p: what film/shoot.py orders for one run. Keeps no take: the contacts are the result."""
    import mujoco as mj
    tmp = Path(tempfile.mkdtemp(prefix="film-"))
    try:
        said = shoot.replay("scored", p, tmp)
        m = mj.MjModel.from_binary_path(str(tmp / "model.mjb"))
        name = lambda k: m.geom(int(k)).name if k >= 0 else ""
        rows = [(float(z[0]), name(z[1]), name(z[2]), *map(float, z[3:])) for z in np.load(tmp / "take.npz")["touches"]]
    finally:
        shutil.rmtree(tmp)
    wrong, n = shoot.compare(p["record"], said["record"])
    about = {k: said["about"][k] for k in ("article", "hands", "furniture", "goal", "start")}
    return dict(ref=p["ref"], commit=p["commit"], differs=wrong, compared=n, about=about, contacts=spans(rows))


def submit(batch, name):
    """Order the contacts of every run of a finished batch that touched something."""
    from . import pick
    from score import table
    if table.unfinished([batch]):
        raise SystemExit(f"{batch} is not finished")
    runs, _ = table.load([batch])
    refs = [dict(batch=batch, controller=r["controller"], index=r["request"]["index"], condition=r["condition"]["name"], options=r["options"])
            for r in runs if r["executed"] and r["metrics"].get("interference")]
    orders = [{k: v for k, v in shoot.order(r).items() if k != "out"} for r in refs]
    print(f"{len(runs)} runs, {len(refs)} of them touched something")
    shoot.submit(name, "film.proof:contacts", orders, f"what the runs of {batch} touched, to check the words of the films")


# --- a reading of the record that owes nothing to film/words.py -------------------------------------
SIDES = dict(left="a", right="b")
OBJECT = dict(cup="cup", mug="mug", bowl="bowl", plate="plate", spoon="spoon", block="block", scrubber="sponge", drawer="drawer", cupboard="cupboard door", shelf="jar",
              handoff="box", bin="bin", sink="cup", rack="cup", palmbrush="brush")
LIMB = {"fingers": "lpad rpad lstrip rstrip lnose rnose lstem rstem".split(), "hand": "palm carrier guide".split(), "forearm": "fore riser drop yawcase beltcase".split(),
        "upper arm": "upper block ballast".split(), "wrist": "yoke pitch gear pinion spindle trunnion".split()}
THING = {"table": lambda g, task: g == "surface" and task != "shelf", "shelf": lambda g, task: g == "surface" and task == "shelf" or g.startswith(("upper_shelf", "shelf_side")),
         "draining board": lambda g, task: g == "draining_board", "sink floor": lambda g, task: g == "basin", "wall cabinet": lambda g, task: g == "upper_unit",
         "dish rack": lambda g, task: g.startswith(("tine", "wire", "basket")), "sink": lambda g, task: g.startswith(("lip", "tap", "spout")), "canister": lambda g, task: g.startswith("neighbor"),
         "wall": lambda g, task: g.startswith(("back_wall", "partition")), "side panel": lambda g, task: g in ("side_return", "opposite_return") or g.startswith("observed_side"),
         "cabinet": lambda g, task: g in ("lintel", "sill", "inside_back", "side-1", "side1"), "cabinet below": lambda g, task: g.startswith(("case", "plinth", "panel", "knob", "edge", "bench")),
         "floor": lambda g, task: g == "floor"}


def limb(geom):
    """("a", "forearm") for "abeltcase"; None for a part of the room"""
    word = next((w for w, names in LIMB.items() if geom[1:] in names or w == "wrist" and geom[1:].startswith(tuple(names))), None) if geom[:1] in "ab" else None
    return word and (geom[0], word)


class Run:
    """One record with what is known of its contacts. seen: False when only the record's first pair is known, without its time."""

    def __init__(self, r, found=None):
        self.r, self.m, self.task, self.seen = r, r["metrics"], r["request"]["task"], found is not None or not r["metrics"].get("interference")
        self.o = self.m.get("observed") or {}
        self.w, self.touches, self.accident = self.o.get("windows"), self.o.get("touches") or [], self.o.get("accident_s")
        z = self.m.get("unseen")
        self.unseen, self.found = z if isinstance(z, list) else [], found or {}
        self.spans = self.found.get("contacts") or []
        pair = self.m.get("interference")
        two = self.task in ("bowl", "plate", "bin", "handoff")
        self.hands = self.found.get("about", {}).get("hands") or (["a", "b"] if two else [(self.m.get("notes") or {}).get("arm", "a")])
        self.article = set(self.found.get("about", {}).get("article") or ([pair[1]] if pair and not limb(pair[1]) and not any(f(pair[1], self.task) for f in THING.values()) else []))
        self.first = self.m.get("first_loss")
        self.wrong = [e for e in r["events"] if e in ("place", "stable", "reorient", "open", "work") or e == "release" and not self.m.get("free")]
        self.taps = [z for z in self.touches if z["peak_N"] > TOUCH_N]

    def take(self, batch, commit):
        """What film/words.py takes, made from the contacts."""
        rows = sorted((t, a, b, place) for t0, t1, a, b, place in self.spans for t in np.arange(t0, t1 + .5 * TICK, TICK).tolist())
        return dict(record=self.r, touches=rows, commit=commit, ref=dict(batch=batch, index=self.r["request"]["index"]),
                    about=dict(article=sorted(self.article), hands=self.hands, phases=self.o.get("phases") or []))

    def is_it(self, word, geom):
        """Is this word right for this part?"""
        if word == OBJECT[self.task] and geom in self.article:
            return True
        z = limb(geom)
        return word == f"{'left' if z[0] == 'a' else 'right'} {z[1]}" if z else geom not in self.article and word in THING and THING[word](geom, self.task)

    def pairs(self, t):
        """Pairs that touch in the 20 ms after t. Without contacts from a replay: the record's touch of that moment, or its first pair."""
        if self.found:
            return [(a, b) for t0, t1, a, b, _ in self.spans if t0 <= t + WINDOW and t1 >= t - 1e-6]
        return [(z["geom"], "surface") for z in self.touches if z["start"] <= t + WINDOW and z["end"] >= t] or [tuple(self.m["interference"])]

    def grip(self):
        """What the measured hold allows a sentence to say: "lost", "none" (never firm), "at first" (not firm until after the lift had begun), or None: the
        hold passed all that the scorer asks, so a moment without contact is not worth a word."""
        if not self.first:
            return None
        t, w, m, drop = self.first[0], self.w, self.m, self.o.get("drop")
        second = w["share"] is not None and t >= w["share"] - 1e-6
        firm = m["overlap_ms"] >= OVERLAP_MS if second else m["acquired_ms"] >= FIRM_MS and t > w["take"] + JUST
        open_s = (1. - m["carry_fraction"]) * (w["release"] - w["take"])
        poor = m["carry_fraction"] < HELD
        up = self.task in ("drawer", "cupboard") or m["clear_s"] >= CLEAR_S
        fell = drop is not None and t - .0075 <= drop["t"] <= t + open_s + .0075     # never held again between the loss and the fall
        if poor or fell or not up and open_s >= JUST:
            return "lost" if firm else "at first" if up and not fell and not second and self.task not in ("drawer", "cupboard") else "none"
        return "at first" if (m["overlap_ms"] < OVERLAP_MS if second else m["acquired_ms"] < FIRM_MS) else None

    def start(self, limbs, geoms):
        """First tick of the accident's contact: back from the accident over the touches of the same limb on the same things, until they are APART."""
        t = self.accident
        if t is None or not self.found:
            return t
        felt = [y for y in self.touches if y["deliberate"]]
        for t0, t1, a, b, _ in sorted(self.spans, key=lambda x: -x[1]):
            if limb(a) in limbs and b in geoms and t0 < t and not any(limb(a) == (y["hand"], "fingers") and y["start"] - .006 <= t0 <= y["end"] + .006 for y in felt):
                if t - t1 >= APART - 1e-6:
                    break
                t = t0
        return t

    def without(self, who):
        """Are these the hands that did not hold at the first loss?"""
        held, share = self.first[2], self.w["share"]
        need = "".join(self.hands) if share is None else "b" if self.first[0] >= share - 1e-6 else "a"
        gone = {h for h in need if h not in held} or set(need)
        return gone == ({"a", "b"} if who == "hands" else {SIDES[who.split()[0]]})

    def knocks(self):
        t = [self.accident, (self.o.get("drop") or {}).get("t"), self.r["event_s"].get("tip"), *(z["start"] for z in self.taps)]
        return min((x for x in t if x is not None), default=np.inf)


RULES = []


def rule(pattern):
    def add(f):
        RULES.append((re.compile(pattern), f))
        return f
    return add


near = lambda a, b, by=1e-3: a is not None and b is not None and abs(a - b) <= by
number = lambda text, x: near(float(text), x, .5 * 10. ** -len(text.partition(".")[2]) + 1e-9)


@rule(r"The (left|right) (fingers|hand|wrist|forearm|upper arm) hit the ([a-z ]+?)(, which the robot had not seen)?(?: with up to (\d+) N)?")
def hits(z, t, side, what, thing, missed, force):
    if z.accident is None:
        return False
    fits = [(a, b) for a, b in z.pairs(z.accident) if limb(a) == (SIDES[side], what) and z.is_it(thing, b)]
    fits = [(a, b) for a, b in fits if (b in z.unseen) == bool(missed)]
    if t is not None and not near(t, z.start({(SIDES[side], what)}, {x[3] for x in z.spans if z.is_it(thing, x[3])})):
        return False
    mine = [y for y in z.touches if y["hand"] == SIDES[side] and y["start"] <= z.accident + WINDOW and y["end"] >= z.accident - 1e-6]
    on_ground = what == "fingers" and any(b in ("surface", "draining_board", "basin") for _, b in fits)
    return bool(fits) and (force is None) == (not (mine and on_ground)) and (force is None or any(number(force, y["peak_N"]) for y in mine))


@rule(r"The (left|right) fingers closed on nothing")
def closed(z, t, side):
    mine = SIDES[side], "fingers"
    return (t is None or near(t, z.start({mine}, {x[3] for x in z.spans if limb(x[3]) == mine}))) and any(limb(a) == limb(b) == mine for a, b in z.pairs(z.accident or 0.))


@rule(r"The (left|right) (fingers|hand|wrist|forearm|upper arm) brushed the (.+?)(, which the robot had not seen)?(, too briefly to count)?")
def brushed(z, t, side, what, thing, missed, brief):
    fits = [x for x in z.spans if limb(x[2]) == (SIDES[side], what) and z.is_it(thing, x[3]) and (x[3] in z.unseen) == bool(missed)]
    if not fits or t is not None and not near(t, fits[0][0]):
        return False
    long = any(t1 - t0 > .0149 and not (z.accident is not None and t0 > z.accident - .01) for t0, t1, *_ in fits)     # 20 ms in one piece is a collision
    return not long and bool(brief) <= z.r["delivered_with_touch"]


@rule(r"The (hands|left hand|right hand) (did not get a firm grip|lost its grip|lost their grip) on the (.+?)( at first)?")
def grips(z, t, who, said, thing, late):
    how = "lost" if said.startswith("lost") else "at first" if late else "none"
    return bool(z.first) and z.grip() == how and (t is None or near(t, z.first[0])) and thing == OBJECT[z.task] and z.without(who)


@rule(r"The robot's program ended the run too early")
def early(z, t):
    return bool(z.r["executed"]) and z.m.get("end_s", np.inf) < z.w["stop"] - .0075 and (t is None or near(t, z.m["end_s"]))


@rule(r"The (.+) fell (\d+) mm")
def fell(z, t, thing, mm):
    d = z.o.get("drop")
    return bool(d) and thing == OBJECT[z.task] and number(mm, d["fall_mm"]) and (t is None or near(t, d["t"]))


@rule(r"The robot came close to tipping over")
def tips(z, t):
    return "tip" in z.r["events"] and z.m["tip_mm"] < 30. and (t is None or near(t, z.r["event_s"]["tip"]))


@rule(r"The (left|right) fingers pressed on the (.+) with ([\d.]+) N, 10 N is allowed")
def presses(z, t, side, thing, force):
    fits = [y for y in z.taps if y["hand"] == SIDES[side] and number(force, y["peak_N"]) and (t is None or near(t, y["start"]))]
    on = [b for t0, t1, a, b, _ in z.spans for y in fits if limb(a) == (SIDES[side], "fingers") and t0 <= y["end"] + .006 and t1 >= y["start"] - .006 and not limb(b)] if z.found else ["surface"]
    return bool(fits) and float(force) > TOUCH_N and (not on or any(z.is_it(thing, b) for b in on))


@rule(r"The (.+) ended ([\d.]+) mm from its goal, 25 mm is allowed")
def placed(z, t, thing, mm):
    return thing == OBJECT[z.task] and number(mm, z.m["end_mm"]) and (float(mm) > OFF_MM) == ("place" in z.r["events"])


@rule(r"The (drawer|cupboard door) is open by ([\d.]+) (mm|degrees), at least (\d+) (mm|degrees) is wanted")
def opened(z, t, thing, x, unit, least, again):
    return (thing, int(least), unit, again) in (("drawer", 120, "mm", "mm"), ("cupboard door", 24, "degrees", "degrees")) and thing == OBJECT[z.task] and number(x, z.m["open_result"]) and (float(x) < int(least)) == ("open" in z.r["events"])


@rule(r"The (sponge|brush) wiped ([\d.]+) mm of the table with the right pressure, at least 120 mm is wanted")
def wiped(z, t, thing, mm):
    return thing == OBJECT[z.task] and "work" in z.r["events"] and z.m["stroke_mm"] < 120. and float(mm) < 120. and number(mm, z.m["stroke_mm"])


@rule(r"The (sponge|brush) was pressed on the table with ([\d.]+) N, 30 N is allowed")
def scrubbed(z, t, thing, force):
    return thing == OBJECT[z.task] and "work" in z.r["events"] and z.m["peak_scrub_N"] > 30. and float(force) > 30. and number(force, z.m["peak_scrub_N"])


@rule(r"The (left|right) hand feels for the (.+): ([\d.]+) N, 10 N is allowed")
def feels(z, t, side, thing, force):
    fits = [y for y in z.touches if y["deliberate"] and y["hand"] == SIDES[side] and number(force, y["peak_N"]) and (t is None or near(t, y["start"]))]
    return bool(fits) and float(force) <= TOUCH_N and thing in ("table", "shelf", "draining board", "sink floor") and (thing == "shelf") == (z.task == "shelf")


@rule(r"The (.+) ended ([\d.]+) degrees off its direction, 10 is allowed")
def turned(z, t, thing, x):
    return thing == OBJECT[z.task] and number(x, z.m["heading_deg"]) and float(x) > 10. and "reorient" in z.wrong


@rule(r"The (.+) did not stand still and upright at the end")
def stands(z, t, thing):
    return thing == OBJECT[z.task] and "stable" in z.wrong


@rule(r"The hand did not let go")
def held(z, t):
    return "release" in z.wrong


@rule(r"The (steps no longer fit the plan|simulation became unstable|program broke)")
def broke(z, t, what):
    event = {"steps no longer fit the plan": "schedule", "simulation became unstable": "solver", "program broke": "error"}[what]
    return event in z.r["event_s"] and (t is None or near(t, z.r["event_s"][event]))


@rule(r"No collision, no drop, and nothing was pressed too hard")
def clean(z, t):
    return z.r["delivered_with_touch"] and z.accident is None and not z.o.get("drop") and not z.taps and not z.wrong


@rule(r"The end state is right, but that alone counts as a failure")
def right(z, t):
    return not z.r["delivered_with_touch"] and not z.wrong and (z.knocks() < np.inf or bool({"schedule", "solver", "error"} & {*z.r["events"]}) or bool(early(z, None)))


@rule(r"The robot did not move")
def still(z, t):
    return not z.r["executed"]


@rule(r"Cause: (\w+), (.+)")
def causes(z, t, name, said):
    r, m = z.r, z.m
    first, pose, w = z.knocks(), m.get("pose"), z.w
    if name != r["cause"]:
        return False
    if name == "seeing":
        got = re.fullmatch(r"the camera placed the (.+) (\d+) mm away from where it was", said)
        if got:
            return got[1] == OBJECT[z.task] and pose["xy_mm"] > 10. and number(got[2], pose["xy_mm"])
        got = re.fullmatch(r"the robot had not seen the (.+)", said)
        if got:
            return pose["meets"] and m["interference"][1] in z.unseen and z.is_it(got[1], m["interference"][1])
        got = re.fullmatch(r"the camera judged the (height|width|size|direction) of the (.+) wrong by (\d+) (?:mm|degrees)", said)
        if got:
            off = dict(height=(pose["dz_mm"], 5.), width=(pose["width_error_mm"], 5.), size=(pose["size_error_mm"][2], 6.), direction=(pose["angle_deg"], 6.))[got[1]]
            return got[2] == OBJECT[z.task] and not pose["meets"] and abs(off[0]) > off[1] and number(got[3], abs(off[0]))
        return said == f"the camera did not find the {OBJECT[z.task]}" and r["refusal"] == "not_seen"
    if name == "refusing":
        return said == "it found no safe way" and r["refusal"] == "no_path"
    if name == "simulation":
        return said == "the simulator or the program broke, not the robot" and bool({"solver", "error"} & {*r["events"]})
    if name == "controller":
        return said == "its program broke or ended the run too early" and (m.get("broke") in ("planner", "controller") or early(z, None))
    soon = first < w["grip"] or z.wrong and {"park", "disturb"} & {*r["events"]}
    holding = first < w["take"] or z.wrong and (m["acquired_ms"] < FIRM_MS or z.first and z.first[0] <= w["take"] + JUST)
    late = first >= w["release"]
    weak = not soon and m["acquired_ms"] < FIRM_MS and bool(z.first)
    return {"it went wrong before the hand closed": bool(soon), "it did not get a firm grip": weak and z.grip() == "none", "it did not get a firm grip at first": weak and z.grip() == "at first",
            "it went wrong while the hand closed": bool(not soon and holding), "it went wrong between the grip and the release": bool(not soon and not holding and (not late or z.wrong)),
            "it went wrong while letting go or after it": not soon and not holding and late}.get(said, False)


FEW = {"fingers closed on nothing": lambda z: closed(z, None, "left") or closed(z, None, "right"), "pressed too hard": lambda z: bool(z.taps), "dropped it": lambda z: bool(z.o.get("drop")),
       "nearly tipped over": lambda z: tips(z, None), "ended off its goal": lambda z: "place" in z.wrong, "not open enough": lambda z: "open" in z.wrong, "turned the wrong way": lambda z: "reorient" in z.wrong,
       "wiped too little": lambda z: "work" in z.wrong and z.m["stroke_mm"] < 120., "wiped too hard": lambda z: "work" in z.wrong and z.m["peak_scrub_N"] > 30.,
       "did not get a firm grip": lambda z: z.grip() == "none", "no firm grip at first": lambda z: z.grip() == "at first", "lost its grip": lambda z: z.grip() == "lost",
       "ended too early": lambda z: bool(early(z, None)),
       "feels for it": lambda z: any(y["deliberate"] and y["peak_N"] <= TOUCH_N for y in z.touches), "did not stand still": lambda z: "stable" in z.wrong, "did not let go": lambda z: "release" in z.wrong,
       "left its plan": lambda z: "schedule" in z.r["event_s"], "simulator broke": lambda z: "solver" in z.r["event_s"], "program broke": lambda z: "error" in z.r["events"],
       "did not find it": lambda z: z.r["refusal"] == "not_seen", "found no safe way": lambda z: z.r["refusal"] == "no_path"}


def few(z, text):
    """Is this the right word for a small picture? "unseen" stands for a part that the camera missed, by the last word of its name."""
    got = re.fullmatch("(hit|brushed) (the|unseen) (.+)", text)
    if not got:
        return text in FEW and bool(FEW[text](z))
    pairs = z.pairs(z.accident) if got[1] == "hit" and z.accident is not None else [(x[2], x[3]) for x in z.spans]
    words = [got[3]] if got[2] == "the" else [w for w in THING if w.split()[-1] == got[3]]
    return any(z.is_it(w, b) and (b in z.unseen) == (got[2] == "unseen") for _, b in pairs for w in words)


def errors_right(c, text):
    """The numbers of an error condition: how each is said, and that only the drawn one is "up to"."""
    said = text.split(": ", 1)[-1].split(", ") if ": " in text else []
    want = [f"scene shifted by {c['pos_mm']:g} mm"] * (c["pos_mm"] != 0) + [f"{abs(c['low_mm']):g} mm " + ("higher" if c["low_mm"] > 0 else "lower")] * (c["low_mm"] != 0)
    want += [f"joints off by up to {.18 / np.pi * c['zero_mrad']:.1f} degrees"] * (c["zero_mrad"] != 0) + [f"slack {.18 / np.pi * c['play_mrad']:.1f} degrees"] * (c["play_mrad"] != 0)
    return said == want + [f"grip friction at {round(100 * c['mu_scale'])}%"] * (c["mu_scale"] != 1)


def judge(z, place, text, t=None):
    """-> None when no rule knows this sentence, else whether all rules that know it agree with the record"""
    said = [bool(f(z, t, *got.groups())) for pattern, f in RULES if (got := pattern.fullmatch(text))]
    return all(said) if said else None


def sentences(z, take, ref, words):
    """[(where it stands, sentence, right or wrong or None)] of one run"""
    s, r, out = words.said(take, words.moments(take) if z.r["executed"] else [], ref), z.r, []
    word = OBJECT[z.task].split()[0]
    out.append(("title", s["title"], word in s["title"] or (z.task, "table") in (("scrubber", "table"),) and "sponge" in s["title"]))
    out.append(("room", s["where"], s["where"] == ("" if r["request"]["familiar"] else "un") + "familiar room"))
    what = dict(known="told where everything is", camera="works from one camera picture")[r["controller"]]
    out.append(("controller", s["controller"], s["controller"].startswith(f"{r['controller']}: {what}") and all(k in s["controller"] for k in r["options"])))
    out.append(("errors", s["errors"], errors_right(r["condition"], s["errors"])))
    out.append(("asked", s["asked"], ("degrees" if z.task == "cupboard" else "120 mm" if z.task == "drawer" else "25 mm") in s["asked"] and OBJECT[z.task] in s["asked"]))
    for x in s["moments"]:
        out.append(("moment", f"{x['t']:.1f} s: {x['text']}", judge(z, "moment", x["text"], x["t"])))
        out.append(("moment, short", x["short"], few(z, x["short"])))
        out.append(("red or not", f"{x['text']} [{'red' if x['bad'] else 'plain'}]", x["bad"] == (not r["delivered_with_touch"])))
    for text in re.split(r"\.\s+|\.$", s["reason"]):
        if text:
            out.append(("card", text, judge(z, "card", text)))
    if r["cause"] != "none":
        out.append(("cause", s["cause"], judge(z, "cause", s["cause"])))
        out.append(("tile", s["short"], few(z, s["short"])))
    # What must not be left out: why the scorer failed the run, and a part of the room that the camera missed
    if r["executed"] and not r["delivered_with_touch"]:
        ended = any(judge(z, "", x) and re.search("goal|open by|wiped|was pressed on|stand still|let go|direction", x) for x in s["reason"].split(". ") for x in [x.rstrip(".")])
        named = any(x["bad"] and x["counts"] and x["text"] in s["reason"] for x in s["moments"])
        out.append(("says why it failed", s["reason"], ended if z.wrong else named))
    first = z.m.get("interference")
    if r["executed"] and first and first[1] in z.unseen:
        out.append(("names what the robot had not seen", s["reason"], ", which the robot had not seen" in s["reason"]))
        # and in its place: nothing that went wrong is told before it unless it was before it
        t0 = min((x[0] for x in z.spans if x[3] in z.unseen), default=np.inf)
        out.append(("told in the order it happened", s["reason"], t0 == np.inf or any(x["missed"] and x["t"] <= t0 + 1e-3 for x in s["moments"])))
    if r["executed"] and not r["delivered_with_touch"] and z.grip() in ("lost", "none"):
        out.append(("tells of the grip", str(z.first), any("grip on the" in x["text"] for x in s["moments"])))
    done, of = ref["count"]
    out.append(("count", s["count"], s["count"].startswith(f"{done} of {of} requests" if of else "There is no count yet")))
    out.append(("source", s["source"], all(x in s["source"] for x in (f"request {r['request']['index']} of {r['request']['set']}", take["ref"]["batch"], take["commit"][:9]))))
    return out


def clip(take, ref):
    """What a clip of this take would say wrongly. film/draw.py asks before it draws. A take has all its contacts, so nothing stays open here."""
    from . import words
    z = Run(take["record"], dict(contacts=spans([(t, a, b, *place) for t, a, b, place in take["touches"]]), about=take["about"]))
    return [f"{place}: {text}" for place, text, ok in sentences(z, take, ref, words) if not ok]


def main(batch, contacts=None, words=None):
    """Check all sentences and print how many are right. -> (sentences, wrong ones)"""
    from score import table
    if words is None:
        from . import words
    runs, bad = table.load([batch])
    key = lambda r, z=None: (r["controller"], json.dumps(r["options"], sort_keys=True), r["request"]["index"], r["condition"]["name"])
    found, odd = {}, []
    for x in table.lines(contacts) if contacts else ():
        if x["status"] == "done":
            z = x["record"]
            found[z["ref"]["controller"], json.dumps(z["ref"]["options"], sort_keys=True), z["ref"]["index"], z["ref"]["condition"]] = z
            odd += [z["ref"]] * bool(z["differs"])
    total = Counter((r["controller"], json.dumps(r["options"], sort_keys=True), r["condition"]["name"]) for r in runs)
    good = Counter((r["controller"], json.dumps(r["options"], sort_keys=True), r["condition"]["name"]) for r in runs if r["delivered_with_touch"])
    n, wrong, open_, blind = Counter(), [], Counter(), 0
    for r in runs:
        if "broke" in r["metrics"]:                         # no take of such a run, so no clip
            continue
        z, group = Run(r, found.get(key(r))), (r["controller"], json.dumps(r["options"], sort_keys=True), r["condition"]["name"])
        blind += not z.seen
        for place, text, ok in sentences(z, z.take(batch, r["commit"]), dict(count=[good[group], total[group]]), words):
            n[place] += 1
            open_[place] += not z.seen and bool(re.search(" hit | closed on | hit unseen|^hit |^fingers closed ", text)) and ok is True
            if not ok:
                wrong.append((key(r), place, text, "no rule knows this sentence" if ok is None else "wrong"))
    print(f"{batch}: {len(runs)} runs, {sum(n.values())} sentences and labels, {len(wrong)} wrong. Replays with contacts: {len(found)}, of which {len(odd)} differ from their record")
    print("  " + ", ".join(f"{k} {v}" for k, v in n.items()))
    if blind:
        print(f"  {blind} runs touched something, but no replay says what and when: {sum(open_.values())} of the sentences about their contacts are held against the record's first pair only")
    for (place, why), k in Counter((p, w) for _, p, _, w in wrong).most_common():
        print(f"  {k} x {place}: {why}. For example " + "; ".join(f"{' '.join(map(str, a))}: {t}" for a, p, t, w in wrong if (p, w) == (place, why)) [:900])
    return n, wrong
