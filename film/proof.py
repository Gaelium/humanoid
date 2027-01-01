"""Are the words true? Every sentence that the films would say about the runs of a batch, held against their records.

Two steps. ``contacts`` repeats each run that touched something it should not (the queue does that) and keeps what touched what, when
and where: a record has only the first such pair, without its time. ``main`` then lets film/words.py speak about every run and checks each
sentence with rules of its own, which read the record and never film/words.py. A sentence without a rule counts as wrong.
"""
from collections import Counter
from functools import lru_cache
import json
from pathlib import Path
import re
import shutil
import tempfile

import numpy as np

from . import ROOT, shoot

TICK = .005
WINDOW = .0226          # s after the start of an accident in which its contact must lie: four ticks
OFF_MM, TOUCH_N, HIT_N, PRESS_N = 25., 10., 10., 10.
PUSHES = dict(pushed_mm=10., turned_deg=10., dragged_mm=25., slid_mm=50., scrapes=3)          # what score/way.py may find at most in a run that is delivered with touch
NARROW = "+feel", "shut"          # a phase in which a hand feels, and the scorer's word for jaws that really stood more than 2 mm less open than planned (score/observe.py)
TOOL_N, SLIDING = 30., ("drawer", "cupboard", "scrubber", "palmbrush")                       # on brush and sponge, their weight included; the tasks whose object slides by itself
FIRM_MS, JUST = 108. - 1e-3, .15        # robot/home.py asks for this much hold before the lift; score/verdict.py calls a hold lost sooner none
HELD, CLEAR_S, OVERLAP_MS = .9 - 1e-9, .05 - 1e-6, 135. - 1e-3      # and for this share of the carry with a full hold, this long in the air, this long in both hands
APART = 1.              # s without touching after which the same limb on the same thing is another event
SLIP_MM, FIRM_S = 8., .02               # robot/home.py calls it a slip from here on; and so long both fingers of a hand have to be on what fell before it counts as caught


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
    several = len({r["request"]["set"] for r in runs}) > 1                      # then every number is there more than once
    refs = [dict(batch=batch, controller=r["controller"], index=r["request"]["index"], condition=r["condition"]["name"], options=r["options"], **({"set": r["request"]["set"]} if several else {}))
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
CARRIED = {"case", "tail", "unit", "extra"} | {x + s for x in "arm shoulder end cheek motor cage bolts jacks plate heel back mid near bridge cable".split() for s in "lr"}         # the boxes of the drawn wrist, by the letter of their arm (robot/package.py, fit_unit)
THING = {"table": lambda g, task: g == "surface" and task != "shelf", "shelf": lambda g, task: g == "surface" and task == "shelf" or g.startswith(("upper_shelf", "shelf_side")),
         "draining board": lambda g, task: g == "draining_board", "sink floor": lambda g, task: g == "basin", "wall cabinet": lambda g, task: g == "upper_unit",
         "dish rack": lambda g, task: g.startswith(("tine", "wire", "basket")), "sink": lambda g, task: g.startswith(("lip", "tap", "spout")), "canister": lambda g, task: g.startswith("neighbor"),
         "wall": lambda g, task: g.startswith(("back_wall", "partition")), "side panel": lambda g, task: g in ("side_return", "opposite_return") or g.startswith("observed_side"),
         "cabinet": lambda g, task: g in ("lintel", "sill", "inside_back", "side-1", "side1"), "cabinet below": lambda g, task: g.startswith(("case", "plinth", "panel", "knob", "edge", "bench")),
         "floor": lambda g, task: g == "floor"}


BASE = {"box", "caster", "leftmast", "rightmast", "cross_tie", "riser-1", "camera_seat", "depth_unit"}
WHO = r"(?:(left|right) (fingers|hand|wrist|forearm|upper arm|wheel)|robot body)"       # as a sentence names a part of the robot


def limb(geom):
    """("a", "forearm") for "abeltcase", ("a", "wheel") for "lefttire", ("", "body") for the base and the masts; None for a part of the room"""
    if geom in ("lefttire", "righttire"):
        return "ab"[geom == "righttire"], "wheel"
    if geom in BASE:
        return "", "body"
    word = next((w for w, names in LIMB.items() if geom[1:] in names or w == "wrist" and (geom[1:] in CARRIED or geom[1:].startswith(tuple(names)))), None) if geom[:1] in "ab" else None
    return word and (geom[0], word)


def named(side, what):
    """What WHO found, as limb() says it."""
    return (SIDES[side], what) if side else ("", "body")


def ways(h):
    """(who, what) of a hard hit. When an arm and the base of its own robot meet, the arm is the one that a sentence tells of, whichever the record names first."""
    a, b = h["part"], h["thing"]
    return [(b, a)] if limb(a) == ("", "body") and limb(b) else [(a, b)]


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
        self.article |= {h["thing"] for h in self.m.get("hits") or [] if h.get("kind") == "article"}
        self.first = self.m.get("first_loss")
        self.wrong = [e for e in r["events"] if e in ("place", "stable", "reorient", "open", "work") or e == "release" and not self.m.get("free")]
        self.taps = [z for z in self.touches if z["peak_N"] > TOUCH_N]
        self.hits = sorted((h for h in self.m.get("hits") or [] if h["peak_N"] > HIT_N), key=lambda h: h["start"])
        # what the headline asks since 24 December, of runs that know all of it
        way, press = self.m.get("way") or {}, self.m.get("press") or {}
        known = r["executed"] and "scrapes" in way and ("push_N" in press or "furniture" in press)
        self.way = way if known else {}
        self.pushes = {k for k, most in PUSHES.items() if self.way.get(k, 0) > most}
        self.opened = (self.o.get("at_release") or {}).get("off_mm") or 0. if known else 0.
        self.presses = [(x["peak_N"] + press["weight_N"], x["t"]) for x in (press.get("parts") or {}).values() if "t" in x] if known and self.task in ("scrubber", "palmbrush") else []
        self.bears = [x for x in self.presses if x[0] > TOOL_N]
        self.moved = bool(self.pushes or self.opened > OFF_MM or self.bears)
        self.parts = {k for k, v in (self.m.get("controller") or {}).items() if v.get("on")}       # switches that did something in this run
        if "controller" not in self.m:                                                              # the program stopped before it could write them down. The seconds that each of them took are kept all the same
            self.parts = {k for k, v in (self.m.get("extra") or {}).items() if v > 0.}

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
        return word == (f"{'left' if z[0] == 'a' else 'right'} {z[1]}" if z[0] else "robot body") if z else geom not in self.article and word in THING and THING[word](geom, self.task)

    def alike(self, a, b):
        """Are these two geoms the same limb, or the same thing for a viewer?"""
        return limb(a) == limb(b) if limb(a) or limb(b) else a == b or any(self.is_it(w, a) and self.is_it(w, b) for w in (OBJECT[self.task], *THING))

    def in_accident(self, h):
        """Is this hit the contact that the record calls the accident, or less than APART before it?"""
        if self.accident is None:
            return False
        for a, b in self.pairs(self.accident):
            if self.alike(a, h["part"]) and self.alike(b, h["thing"]) or self.alike(a, h["thing"]) and self.alike(b, h["part"]):
                began = self.start({limb(a)}, {x[3] for x in self.spans if self.alike(x[3], b)}) if limb(a) else self.accident
                return h["end"] > began - APART
        return False

    def ajar(self):
        """The touches that made the accident and were refused for one thing alone: light, while feeling, with jaws that stood less open than planned."""
        if self.accident is None:
            return []
        return [y for y in self.touches if not y["deliberate"] and y.get("fault") == NARROW[1] and y["phase"].startswith(NARROW[0]) and y["peak_N"] <= TOUCH_N
                and y["start"] <= self.accident + WINDOW and y["end"] >= self.accident - 1e-6]

    def pairs(self, t):
        """Pairs that touch in the 20 ms after t. Without contacts from a replay: the record's touch of that moment, or its first pair."""
        if self.found:
            got = [(a, b) for t0, t1, a, b, _ in self.spans if t0 <= t + WINDOW and t1 >= t - 1e-6]
            # A replay looks once in 5 ms and the scorer 20 times as often. Where a contact chatters, the scorer's touch of that moment stands in, if the replay sees the same fingers on the ground within it
            return got or [(z["geom"], b) for z in self.touches if z["start"] <= t + WINDOW and z["end"] >= t for b in sorted({b for t0, t1, a, b, _ in self.spans if limb(a) == (z["hand"], "fingers") and not limb(b) and b not in self.article and t0 <= z["end"] and t1 >= z["start"]})]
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

    def meant(self, x):
        """Did this contact begin within a deliberate touch of the same fingers?"""
        return any(y["deliberate"] and limb(x[2]) == (y["hand"], "fingers") and y["start"] - .006 <= x[0] <= y["end"] + .006 for y in self.touches)

    def start(self, limbs, geoms):
        """First tick of the accident's contact: back from the accident over the touches of the same limb on the same things, until they are APART."""
        t = self.accident
        if t is None or not self.found:
            return t
        for x in sorted(self.spans, key=lambda x: -x[1]):
            t0, t1, a, b, _ = x
            if limb(a) in limbs and b in geoms and t0 < t and not self.meant(x):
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

    def falls(self):
        """[(when both fingers of every hand had left the object, mm that it sank until a hand held it for FIRM_S again)], in the air and before the release, for a run with a slip. Read tick by tick from metrics.track."""
        if "slip" not in self.r["events"] or not self.m.get("track"):
            return []
        import base64
        import zlib
        numbers = np.frombuffer(zlib.decompress(base64.b64decode(self.m["track"])), "<f4")
        wide = next(n for n in (8, 7) if len(numbers) % n == 0 and abs(float(numbers[n] - numbers[0]) - TICK) < 1e-3)
        out, before, open_, since = [], None, None, None                    # open_: [when, height before, lowest, did it lie on something]
        for row in numbers.reshape(-1, wide).tolist():
            t, z, bits = row[0], 1e3 * row[3], int(row[6])
            if t >= self.w["release"] - 1e-6:
                break
            holds = any(bits >> k & 3 == 3 for k in (0, 2))
            if t >= self.w["take"] - 1e-6 and before is not None:
                if open_ is None and not holds:
                    open_ = [t, before, z, False]
                if open_:
                    since = (t if since is None else since) if holds else None
                    if since is None or t == since:             # until the first tick of the hold that lasts
                        open_[2], open_[3] = min(open_[2], z), open_[3] or bool(bits & 32)
                    if since is not None and t - since >= FIRM_S - 1.5 * TICK:
                        out.append((open_[0], open_[1] - open_[2], open_[3]))
                        open_ = since = None
            before = z
        return [(t, mm) for t, mm, lay in out if SLIP_MM <= mm <= self.m["drift_mm"] + 1. and not lay]

    def knocks(self):
        t = [self.accident, (self.o.get("drop") or {}).get("t"), self.r["event_s"].get("tip"), *(z["start"] for z in self.taps), *(h["start"] for h in self.hits), *(t for _, t in self.bears)]
        return min((x for x in t if x is not None), default=np.inf)


RULES = []


def rule(pattern):
    def add(f):
        RULES.append((re.compile(pattern), f))
        return f
    return add


near = lambda a, b, by=1e-3: a is not None and b is not None and abs(a - b) <= by
number = lambda text, x: near(float(text), x, .5 * 10. ** -len(text.partition(".")[2]) + 1e-9)


@rule(rf"The {WHO} hit the ([a-z ]+?)(, which the robot had not seen)?(?: with up to (\d+) N)?")
def hits(z, t, side, what, thing, missed, force):
    if z.accident is None:
        return False
    me = named(side, what)
    fits = [(a, b) for a, b in z.pairs(z.accident) if limb(a) == me and z.is_it(thing, b)]
    fits = [(a, b) for a, b in fits if (b in z.unseen) == bool(missed)]
    if t is not None and not near(t, z.start({me}, {x[3] for x in z.spans if z.is_it(thing, x[3])})):
        return False
    mine = [y for y in z.touches if y["hand"] == me[0] and y["start"] <= z.accident + WINDOW and y["end"] >= z.accident - 1e-6]
    on_ground = what == "fingers" and any(b in ("surface", "draining_board", "basin") for _, b in fits)
    if on_ground and any(y["hand"] == me[0] for y in z.ajar()):             # it felt and did not hit: else a viewer sees 0.9 N allowed in one clip and 0.8 N failing the next
        return False
    return bool(fits) and (force is None) == (not (mine and on_ground)) and (force is None or any(number(force, y["peak_N"]) for y in mine))


@rule(r"The (left|right) hand felt for (the edge of )?the ([a-z ]+?) with ([\d.]+) N, but it was more than 2 mm less open than planned")
def narrow(z, t, side, edge, thing, force):
    me = SIDES[side], "fingers"
    fits = [y for y in z.ajar() if y["hand"] == me[0] and number(force, y["peak_N"]) and bool(edge) == ("edge" in y["phase"])]
    on = [b for a, b in z.pairs(z.accident or 0.) if limb(a) == me and z.is_it(thing, b)]
    return bool(fits and on) and (t is None or near(t, z.start({me}, {x[3] for x in z.spans if z.is_it(thing, x[3])})))


@rule(r"The scoring rule counts such a touch as a collision, however light it is")
def however_light(z, t):
    return bool(z.ajar()) and "collision" in z.r["events"] and not z.r["delivered_with_touch"]


@rule(rf"The {WHO} hit the ([a-z ]+?)(, which the robot had not seen,)? with ([\d.]+) N, 10 N is allowed")
def hit_hard(z, t, side, what, thing, missed, force):
    fits = [h for h in z.hits for a, b in ways(h) if limb(a) == named(side, what) and z.is_it(thing, b) and (b in z.unseen) == bool(missed)]
    return float(force) > HIT_N and any(number(force, h["peak_N"]) and (t is None or near(t, h["start"])) for h in fits)


@rule(r"The (left|right) fingers closed on nothing with ([\d.]+) N, 10 N is allowed")
def pinched(z, t, side, force):
    mine = SIDES[side], "fingers"
    return float(force) > HIT_N and any(limb(h["part"]) == limb(h["thing"]) == mine and number(force, h["peak_N"]) and (t is None or near(t, h["start"])) for h in z.hits)


@rule(r"The (left|right) fingers closed on nothing")
def closed(z, t, side):
    mine = SIDES[side], "fingers"
    return (t is None or near(t, z.start({mine}, {x[3] for x in z.spans if limb(x[3]) == mine}))) and any(limb(a) == limb(b) == mine for a, b in z.pairs(z.accident or 0.))


@rule(rf"The {WHO} (brushed|touched) the (.+?)(, which the robot had not seen)?(, too briefly (and too lightly )?to count)?")
def brushed(z, t, side, what, verb, thing, missed, brief, light):
    fits = [x for x in z.spans if limb(x[2]) == named(side, what) and z.is_it(thing, x[3]) and (x[3] in z.unseen) == bool(missed) and not z.meant(x)]
    if not fits or t is not None and not near(t, fits[0][0]):
        return False
    long = any(t1 - t0 > .0149 and not (z.accident is not None and t0 > z.accident - .01) for t0, t1, *_ in fits)     # 20 ms in one piece is a collision
    known = z.m.get("hits") is not None             # else nobody measured how hard it was, and the old rule asks for the time alone
    if (verb == "brushed") != known or brief and bool(light) != known or any(limb(h["part"]) == limb(x[2]) and h["thing"] == x[3] and h["start"] <= x[1] and h["end"] >= x[0] - TICK for h in z.hits for x in fits[:1]):
        return False
    return not long and bool(brief) <= z.r["delivered_with_touch"]


@rule(r"The (hands|left hand|right hand) (did not get a firm grip|lost its grip|lost their grip) on the (.+?)( at first)?")
def grips(z, t, who, said, thing, late):
    how = "lost" if said.startswith("lost") else "at first" if late else "none"
    return bool(z.first) and z.grip() == how and (t is None or near(t, z.first[0])) and thing == OBJECT[z.task] and z.without(who)


@rule(r"The (left|right) hand felt a push of (\d+) N on the way in, and the robot stopped by itself")
def halted_itself(z, t, side, force):
    return z.m.get("stopped") == f"internal: hand {SIDES[side]} ran into something on the way in, {force} N" and bool(early(z, t)) and any(name.startswith("+Halt") for name, _ in z.o.get("phases") or ())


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


@rule(r"The (.+) was moved (\d+) mm before the fingers closed")
def shoved(z, t, thing, mm):
    return "disturb" in z.r["events"] and thing == OBJECT[z.task] and z.m["prior_mm"] > 8. and number(mm, z.m["prior_mm"]) and (t is None or near(t, z.w["grip"]))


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


def pushed_at(z, t):
    """Is this the time of the push: when it had gone too far, or when the object was set down or first held?"""
    push = z.way.get("push")
    return t is None or near(t, push["t"] if push else z.way["from_s"])


@rule(r"The (.+) was pushed ([\d.]+) mm (after it was set down|without a grip on it), (10|50) mm is allowed")
def pushes(z, t, thing, mm, how, most):
    key = "pushed_mm" if most == "10" else "slid_mm"
    return key in z.pushes and thing == OBJECT[z.task] and number(mm, z.way[key]) and float(mm) > float(most) and (how == "without a grip on it") == (z.task in SLIDING) and (most == "10" or z.task in SLIDING) \
        and (pushed_at(z, t) if most == "10" else t is None or near(t, z.way["from_s"]))


@rule(r"The (.+) was dragged ([\d.]+) mm instead of carried, (25|50) mm is allowed")
def drags(z, t, thing, mm, most):
    key = "dragged_mm" if most == "25" else "slid_mm"
    return key in z.pushes and z.task not in SLIDING and thing == OBJECT[z.task] and number(mm, z.way[key]) and float(mm) > float(most) and (t is None or near(t, z.way["from_s"]))


@rule(r"The (.+) scraped along something in (\d+) places on its way, 3 are allowed")
def scrapes(z, t, thing, n):
    return "scrapes" in z.pushes and z.task not in SLIDING and thing == OBJECT[z.task] and int(n) == z.way["scrapes"] and (t is None or near(t, z.way["from_s"]))


@rule(r"The (.+) was turned by ([\d.]+) degrees after it was set down, 10 is allowed")
def turns(z, t, thing, x):
    return "turned_deg" in z.pushes and thing == OBJECT[z.task] and number(x, z.way["turned_deg"]) and float(x) > 10. and pushed_at(z, t)


@rule(r"The hand let go of the (.+) ([\d.]+) mm from its goal, 25 mm is allowed")
def lets_go(z, t, thing, mm):
    return z.opened > OFF_MM and thing == OBJECT[z.task] and number(mm, z.opened) and float(mm) > OFF_MM and (t is None or near(t, z.o["at_release"]["t"]))


@rule(r"The hand pressed the (sponge|brush) down with ([\d.]+) N, 30 N is allowed")
def bears(z, t, thing, force):
    return thing == OBJECT[z.task] and bool(z.bears) and number(force, max(z.bears)[0]) and float(force) > TOOL_N and (t is None or near(t, max(z.bears)[1]))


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


@rule(r"No collision")
def unhurt(z, t):
    return z.r["delivered_with_touch"] and z.accident is None and not z.o.get("drop") and not z.taps and not z.hits and not z.wrong and not z.moved


@rule(r"No collision and no drop")
def clean(z, t):
    return unhurt(z, t) and not z.falls()                       # what fell and was caught is a drop for everybody who sees it


@rule(r"(?:When the first hand let go, the second one did not hold the (.+) firmly|The grip on the (.+) failed for a moment): it fell (\d+) mm and was caught")
def caught(z, t, passed, held, mm):
    when, deep = max(z.falls(), key=lambda x: x[1], default=(None, 0.))
    late = z.w["share"] is not None and when is not None and when >= z.w["share"] - 1e-6
    return when is not None and (passed or held) == OBJECT[z.task] and bool(passed) == late and number(mm, deep) and (t is None or near(t, when, 1.5 * TICK))


@rule(r"The (.+) slipped ([\d.]+) mm in the grip")
def slips(z, t, thing, mm):
    return "slip" in z.r["events"] and not z.falls() and thing == OBJECT[z.task] and float(mm) > SLIP_MM and number(mm, z.m["drift_mm"])


@rule(r"The scoring rule does not count that as a drop")
def no_drop(z, t):
    return bool(z.falls()) and unhurt(z, t)


def press(z):
    """The hardest press of the object on its support without its weight, 0 for what is fixed to its frame, None when the record holds none."""
    p = z.m.get("press") or {}
    return 0. if z.task in ("drawer", "cupboard") else p["peak_N"] if "push_N" in p else None


@rule(r"No collision, no drop, and nothing was pressed too hard")
def soft(z, t):
    return clean(z, t) and light(z, t) and "slip" not in z.r["events"]


@rule(r"Nothing was pressed too hard")
def light(z, t):
    return unhurt(z, t) and press(z) is not None and press(z) <= PRESS_N


@rule(r"How hard the (.+) was pressed on its support( before and after the wiping)? was not recorded")
def unweighed(z, t, it, wiped):
    return it == OBJECT[z.task] and press(z) is None and bool(wiped) == (z.task in ("scrubber", "palmbrush"))


@rule(r"The (.+) pressed on the (.+) with up to ([\d.]+) N, above 10 N for ([\d.]+) ms")
def leaned(z, t, it, thing, force, ms):
    return it == OBJECT[z.task] and press(z) is not None and float(force) > PRESS_N and number(force, press(z)) and z.is_it(thing, z.m["press"]["thing"]) and near(float(ms), z.m["press"]["over_ms"], .5001 if z.m["press"]["over_ms"] >= 10. else 5e-3)


@rule(r"That is not gentle, but it fails no run")
def rough(z, t):
    return unhurt(z, t) and (press(z) or 0.) > PRESS_N


@rule(r"The end state is right, but that alone counts as a failure")
def right(z, t):
    return not z.r["delivered_with_touch"] and not z.wrong and (z.knocks() < np.inf or z.moved or bool({"schedule", "solver", "error"} & {*z.r["events"]}) or bool(early(z, None)))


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
            met = m["interference"][1] if m.get("interference") else z.hits[0]["thing"] if z.hits else None       # a hit between two looks of the monitor is no interference
            return pose["meets"] and met in z.unseen and z.is_it(got[1], met)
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
    apart = not soon and not holding and late and (z.pushes or z.opened > OFF_MM)          # nothing but the way that the object made
    if said == (f"the hand did not hold the {OBJECT[z.task]} all the way" if z.task in SLIDING else f"the {OBJECT[z.task]} was not carried all the way to its goal"):
        return bool(apart)
    weak = not soon and m["acquired_ms"] < FIRM_MS and bool(z.first)
    return {"it went wrong before the hand closed": bool(soon), "it did not get a firm grip": weak and z.grip() == "none", "it did not get a firm grip at first": weak and z.grip() == "at first",
            "it went wrong while the hand closed": bool(not soon and holding), "it went wrong between the grip and the release": bool(not soon and not holding and (not late or z.wrong) and not apart),
            "it went wrong while letting go or after it": not soon and not holding and late and not apart}.get(said, False)


FEW = {"fingers closed on nothing": lambda z: closed(z, None, "left") or closed(z, None, "right") or any(limb(h["part"]) == limb(h["thing"]) and limb(h["part"])[1] == "fingers" for h in z.hits), "pressed too hard": lambda z: bool(z.taps or z.bears),
       "pushed, not carried": lambda z: "pushed_mm" in z.pushes and z.task not in SLIDING, "pushed without a grip": lambda z: bool({"pushed_mm", "slid_mm"} & z.pushes) and z.task in SLIDING,
       "dragged, not carried": lambda z: bool({"dragged_mm", "slid_mm", "scrapes"} & z.pushes) and z.task not in SLIDING, "turned on the table": lambda z: "turned_deg" in z.pushes,
       "fell and was caught": lambda z: bool(z.falls()), "let go off its goal": lambda z: z.opened > OFF_MM, "dropped it": lambda z: bool(z.o.get("drop")),
       "nearly tipped over": lambda z: tips(z, None), "ended off its goal": lambda z: "place" in z.wrong, "not open enough": lambda z: "open" in z.wrong, "turned the wrong way": lambda z: "reorient" in z.wrong,
       "wiped too little": lambda z: "work" in z.wrong and z.m["stroke_mm"] < 120., "wiped too hard": lambda z: "work" in z.wrong and z.m["peak_scrub_N"] > 30.,
       "did not get a firm grip": lambda z: z.grip() == "none", "no firm grip at first": lambda z: z.grip() == "at first", "lost its grip": lambda z: z.grip() == "lost",
       "ended too early": lambda z: bool(early(z, None)), "stopped by itself": lambda z: "ran into something on the way in" in (z.m.get("stopped") or "") and bool(early(z, None)), "moved it too early": lambda z: "disturb" in z.r["events"],
       "feels for it": lambda z: any(y["deliberate"] and y["peak_N"] <= TOUCH_N for y in z.touches), "did not stand still": lambda z: "stable" in z.wrong, "did not let go": lambda z: "release" in z.wrong,
       "hand not open enough": lambda z: bool(z.ajar()), "left its plan": lambda z: "schedule" in z.r["event_s"], "simulator broke": lambda z: "solver" in z.r["event_s"], "program broke": lambda z: "error" in z.r["events"],
       "did not find it": lambda z: z.r["refusal"] == "not_seen", "found no safe way": lambda z: z.r["refusal"] == "no_path"}


def few(z, text):
    """Is this the right word for a small picture? "unseen" stands for a part that the camera missed, by the last word of its name."""
    got = re.fullmatch("(hit|brushed|touched) (the|unseen) (.+)", text)
    if not got:
        return text in FEW and bool(FEW[text](z))
    pairs = z.pairs(z.accident) if got[1] == "hit" and z.accident is not None else [(x[2], x[3]) for x in z.spans] if got[1] != "hit" else []
    pairs = pairs + [x for h in z.hits for x in ways(h)] * (got[1] == "hit")
    words = [got[3]] if got[2] == "the" else [w for w in THING if w.split()[-1] == got[3]]
    return any(z.is_it(w, b) and (b in z.unseen) == (got[2] == "unseen") for _, b in pairs for w in words)


def errors_right(c, text):
    """The numbers of an error condition: how each is said, and that only the drawn one is "up to"."""
    said = text.split(": ", 1)[-1].split(", ") if ": " in text else []
    want = [f"scene shifted by {c['pos_mm']:g} mm"] * (c["pos_mm"] != 0) + [f"{abs(c['low_mm']):g} mm " + ("higher" if c["low_mm"] > 0 else "lower")] * (c["low_mm"] != 0)
    want += [f"joints off by up to {.18 / np.pi * c['zero_mrad']:.1f} degrees"] * (c["zero_mrad"] != 0) + [f"slack {.18 / np.pi * c['play_mrad']:.1f} degrees"] * (c["play_mrad"] != 0)
    return said == want + [f"grip friction at {round(100 * c['mu_scale'])}%"] * (c["mu_scale"] != 1)


# A word for each switch of package 3 and for each phase that starts with "+", as control/ and plant/attempts.py of that branch use them
SWITCHES = dict(feel="feels for the table", look="looks again", eye="looks with a camera on its hand", centre="centres the hands", retry="tries twice", clear="clears the way", roomy="plans with more room", wide="searches longer",
                cabinet="looks for the cabinet", rears="looks for the side walls", second="second camera", tops="judges how high the side counters are", board="checks the shelf above",
                mug="has a second way to see a mug", ample="prefers plans that stand more errors", edge="feels where the table ends", land="pauses before letting go", gentle="sets things down softly",
                guard="stops when something pushes back", cells="stops when a force sensor breaks", force="grips cups, mugs, jars, dishes and bins hard",
                unfold="unfolds its arms earlier where space is tight", stroke="plans longer wipes", walls="looks farther out for side walls", stem="tries grips that fit a spoon",
                beside="sees more of the side walls", loft="tries more grips on a sponge", dry="holds a brush higher", deeper="reaches in again if a cup slips out", pace="moves slower near the table",
                upward="tilts its fingers up under a low shelf", handle="holds a spoon by its end", ride="carries by moving one joint at a time", both="tries more grips with two hands", reread="reads its picture twice",
                lower="lowers an arm before it looks", wipe="presses a sponge more evenly",
                sight="looks at its own hands before it grips", nearer="drives closer for a second look if it finds no way")
WHERE = dict(cup="with cups", mug="with mugs", bowl="with bowls", plate="with plates", spoon="with spoons", block="with blocks", scrubber="with sponges", drawer="at drawers", cupboard="at cupboards", shelf="at shelves",
             handoff="with boxes", bin="with bins", sink="at the sink", rack="at the dish rack", palmbrush="with brushes")
FITTED = dict(broad="Hands: older design, both arms", cad_pair="New hands: slim left, broad right", cad_broad="New hands: broad on both arms", cad_slim="New hands: slim on both arms",
              sprung="Hands: older, with sprung tips", eyed="Hands: older, with a camera")
BOXES = "The hands are drawn in the shapes of the parts that will be printed. The simulation knows them as simple boxes"
UNMADE = "These hands are not built. The time that they need to close is calculated and was never measured"
WRISTED = dict(mass="drawn", plan=True, cell="honest")           # the wrist that a record of the robot as drawn has, and what its cards say in place of the sentences about the simpler one
PLAIN = "The wrists are shown as the simulation has them: as plain boxes, as large as the drawing makes them. Two more boxes in each arm stand for weight alone and are not shown"
NOTHING = "Nothing of this robot is built. The time that its hands need to close and the weight of its wrists are calculated and were never measured"
ERRS = "Each hand has a force sensor. It errs here, with noise and drift that are calculated or assumed, and no real one has been tried"
LACKS = ("play: by the drawing", "part of the play in the wrists"), ("bending of the belt", "all bending"), ("friction of the drawn gears", "the friction of their gears and belts"), ("no drive of the drawn wrist has a brake", "hands that fall when the power goes off"), \
    ("the hand meets the yoke at 19 to 20 degrees", "that a hand can tilt up by only about 20 degrees"), ("cables that move", "moving cables"), ("its creep", "that a real force sensor creeps and its zero can jump"), ("parts that break or slip", "everything that breaks or slips")
                    # what bodies.LEFT_OUT says, and the words that answer it on the card
TRAINED = "These counts are from the development set: the programs were developed on these requests"
TAKEN = dict(tops="Assumed, not seen: every side counter is level where the picture does not show it. Thin things on it are mostly missed",
             edge="Assumed, not seen: the table and the draining board end where they do in the simulated kitchens. If not, the hand is moved wrong",
             force="The robot grips cups, mugs and jars with 22 N, bins with 16, dishes with 11. Nothing breaks in this simulation: a thin cup is untested",
             lower="Assumed, not seen: nothing stands right in front of the robot, where it lowers an arm before it looks",
             nearer="Assumed, not seen: the floor up to 0.3 m farther in is free, where the robot drives closer for a second look",
             wipe="Assumed, not felt: a sponge or brush drags on the table with half of what it is pressed with",
             sight="Assumed: the hands look as drawn and do not shine. A moved camera is then corrected in full, a turned one in part",
             fitted="Assumed: the joint sensors show the play of the gears, about the same in all joints. A robot that has turned does not notice it",
             sent="Assumed: each joint has gone where the robot sent it, and lies on the side of its play from which it came",
             reread="Assumed, not seen: nothing hangs under a shelf lower than its front edge, and small round things there are the cans",
             stroke="For a wipe the robot plans 160 mm if it can, because the test asks for 120 mm. That says nothing about a cleaner table",
             **dict.fromkeys(("handle", "box"), "Boxes are held with 20 N, a spoon at the end of its handle with 15. Nothing breaks in the simulation: a soft box is untested"),
             near="Some dishes are held with 22 N. Nothing breaks in the simulation: a thin plate is untested",
             **dict.fromkeys(("dry", "deeper", "loft", "share"), "Assumed, not seen: brushes like the simulated one, boxes as wide as they look, hands a bit low, the room as far off as the object"),
             **dict.fromkeys(("beside", "far", "level"), "Assumed, not seen: side walls and the table round a dish are as in the simulated kitchens, and the lifts as stiff"))    # of these switches, and only of them
TAKES = dict(beside=("planner", "beside"), dry=("planner", "dry"), deeper=("planner", "deeper"), loft=("planner", "loft"), handle=("planner", "handle"), near=("planner", "force", "near"), box=("planner", "force", "box"),
             share=("centre", "share"), far=("feel", "far"), level=("gentle", "level"), lower=("planner", "lower"), nearer=("planner", "nearer"), wipe=("wipe",), sight=("sight",), fitted=("sight", "second"), sent=("sight", "sent"))     # where the options of a record have the steps of round 7
ADDED = {"feel": ("feel for the (table|surface)", {"feel", "retry"}), "Look": ("look again from close by", {"look"}), "Think": ("stand still and think longer", {"think"}), "Clear": ("clear the way first", {"clear"}),
         "Edge": ("take the hand to and from the edge of the (table|surface)", {"edge"}), "Halt": ("stop: something is in the way", {"gentle"}), "Sight": ("look at its own hands(?: and correct them| and change nothing)?", {"sight"})}
EDGE = "feel for the edge of the (table|surface)", {"edge"}


# What each step of the program is for, as fable/skills_*.py plans it: the caption of a phase, and the phases that it may stand over
MEANS = {"wait": ("Stand by", "Settle"), "drive to the place": ("Approach",), "drive closer": ("Advance",), "stop there": ("Park",), "fold the other arm away": ("Tuck",), "move the arm over": ("Reach",),
         "bring the fingers to it": ("Enter",), "lower the hand": ("Descend",), "close the fingers": ("Grip",), "lift": ("Lift",), "hold it up": ("Show",), "pull": ("Pull",), "carry": ("Transfer", "Carry"),
         "hold it out": ("Present",), "bring the other hand closer": ("Ready",), "bring the other hand": ("Receive",), "hold it with both hands": ("Share",), "let go with the first hand": ("Yield",),
         "part the hands": ("Separate",), "move the first hand away": ("Clear donor",), "carry it down": ("Lower", "Approach support"), "hold still to measure": ("Tare",), "press down": ("Press",),
         "wipe": ("Wipe",), "set it down": ("Place", "Land"), "open the fingers": ("Release",), "move the hand away": ("Clear",), "move the hand out": ("Clear lip",), "take the hand away": ("Withdraw",)}


def means(name):
    """The one caption that is right for an ordinary phase. A phase that is not listed keeps its name."""
    return next((text for text, phases in MEANS.items() if name in phases), name.lower())


def apart(v):
    """What has to stand behind the words of a switch that holds for some objects alone, or not for some."""
    if not isinstance(v, dict) or not {"tasks", "skip"} & {*v}:
        return ""
    word, names = ("only", v["tasks"]) if "tasks" in v else ("not", v["skip"])
    return f" ({word} {' and '.join(WHERE[x] for x in names)})"


def taken(k, v):
    """What stands on a card for a switch that takes something for true, with the objects where it does so alone, or where it does not."""
    if not apart(v):
        return TAKEN[k]
    where = " and ".join(WHERE[x] for x in v.get("tasks") or v["skip"])
    return f"Assumed{' ' if 'tasks' in v else ', not '}{where}: {TAKEN[k].split(': ', 1)[1]}"


def called(k, v):
    """The words for a switch. A guard that only watches stops nothing, and must not be said to."""
    return ("notes when something pushes back" if k == "guard" and isinstance(v, dict) and v.get("watch") else SWITCHES.get(k, k)) + apart(v)


def switched(r):
    on = {**{k: v for k, v in r["options"].items() if k not in ("planner", "wrist")}, **(r["options"].get("planner") or {})}          # the wrist is a part of the robot
    if isinstance(on.get("wide"), dict):                # a step of round 6 that the code keeps inside another one
        on["stem"] = on["wide"].get("stem")
    return {k: v for k, v in on.items() if v and (k, v) != ("mug", "direct")}


def denied(z, texts):
    """Those of these words that say of this run what a step did only to other objects. They stand on every card of a controller, so they have to name the objects, and the record says whether the step
    acted: control/force.py writes "now" beside the squeeze of an article that it covers and "why" beside the others, and score/controllers.py gives only a wipe a stroke."""
    grip, wipe, out = z.m.get("force"), z.m.get("stroke"), []
    kind = "dishes" if z.task in ("bowl", "plate") else OBJECT[z.task] + "s"
    for x in texts:
        told = {k: float(n) for names, n in re.findall(r"((?:[a-z]+(?:, | and ))*[a-z]+) with (\d+)", x) for k in re.split(", | and ", names)} if " grips " in x else {}
        if told and grip:                                           # which objects, and how hard: the record has the squeeze before this step and the one after it
            out += [x] * (abs(max(told[kind], grip["was"]) - grip.get("now", -1.)) > 1e-6 if kind in told else "now" in grip and z.task != "handoff")
        if got := re.search(r"\bgrips (?:([a-z, ]+) )?hard", x):
            hard = got[1] is None or kind in re.split(", | and ", got[1])
            out += [x] * (bool(grip) and hard != ("now" in grip and z.task != "handoff"))       # a carton that the setting box squeezes harder has words of its own
        if got := re.search(r"\bplans (?:a wipe of )?(\d+) mm", x):
            wiping, always = z.task in ("scrubber", "palmbrush"), "For a wipe" not in x or "if it can" not in x
            out += [x] * (always and not (wiping and (not wipe or wipe["on"])) or bool(wipe) and not (wiping and number(got[1], 1e3 * wipe["m"])))
    return out


def corrects(z, nth, of):
    """What the caption of the nth of so many looks at the own hands has to end with. The record has one line for each hand at each stop: a hand can't come twice at one, and a name that changes is another stop."""
    stops = []
    for x in ((z.m.get("controller") or {}).get("sight") or {}).get("looks") or []:
        fresh = not stops or stops[-1][-1]["at"] != x["at"] or any(y.get("hand") == x.get("hand") for y in stops[-1])
        stops += [[]] * fresh
        stops[-1] = [*stops[-1], x]
    if len(stops) != of:                        # a run that stopped itself has none of these lines
        return "hands"
    return "correct them" if [x for x in stops[nth] if x.get("used")] else "change nothing"


def pictures(z, on):
    """What the robot has to go by, said once more by a rule of its own: by the switches of the record, and never one picture alone where the record has further frames."""
    if z.r["controller"] == "known":
        return "told where everything is"
    frames, start = z.m.get("frames") or {}, "one camera picture or two" if on.get("nearer") else "one camera picture"
    if {"look", "eye", "second"} & {*on}:
        return "works from several camera pictures"
    if on.get("sight"):
        return f"plans from {start} and later takes more of its own hands{apart(on['sight'])}"
    return None if frames.get("exposed") or (frames.get("planned") or 1) > 1 and not on.get("nearer") else f"works from {start}"


def step(z, names, n, text):
    """Does the caption of the n-th phase say what that phase is for? Every one has to fit its own phase, so captions that are one step off are found. Feeling and
    looking belong to the way in, everything with a "+" after a grip to a second attempt."""
    name, gripped = names[n], "Grip" in names[:n]
    since = names[max((k for k in range(n) if names[k] == "Grip"), default=-1) + 1:n]
    if not name.startswith("+"):
        second = name == "Grip" and gripped
        if second and (z.m.get("attempts") or 1) < 2:
            return False
        return text == "second attempt: " * second + means(name) + " and centre the hands" * (name == "Grip" and "centre" in z.parts)
    first = name[1:].split()[0]
    if name == "+feel edge":
        return bool(re.fullmatch(EDGE[0], text)) and bool(EDGE[1] & z.parts)
    if first == "Sight" and "sight" in z.parts and not text.endswith(corrects(z, sum(x.startswith("+Sight") for x in names[:n]), sum(x.startswith("+Sight") for x in names))):
        return False
    if first in ADDED:
        return bool(re.fullmatch(ADDED[first][0], text)) and bool(ADDED[first][1] & z.parts)
    if first == "Probe":
        return bool(re.fullmatch("take the hand back" if "+feel" in since and "+feel" not in names[n:] else "bring a hand over to feel for the (table|surface)", text))
    if first == "Back":
        return bool(re.fullmatch("lift the hand off the (table|surface)", text)) if "+feel" in since else gripped and "retry" in z.parts and text == "the grip failed: let go and move back"
    return text == (f"second attempt: {means(name[1:])}" if gripped else f"{means(name[1:])} (extra step)")


NAMED = {0: "Old scoring rule, from before 23 December 2026, 13:00 UTC: a hit shorter than 20 ms does not count", 1: "Old scoring rule, from before 24 December 2026: it does not count when the object was pushed to its goal"}


def ruled(z, text, by):
    """An old rule is named when the record holds no list of hits, or when the count goes by it (``by``: its number, 0 for hits, 1 for pushes), and never else. When that rule would have let
    this very run pass, that is said too."""
    r = z.r
    by = 0 if r["executed"] and z.m.get("hits") is None else by
    alone = not r["delivered_with_touch"] and (bool(z.hits) and by == 0 or z.moved and not (z.hits and by)) and not (z.wrong or z.taps or z.o.get("drop") or z.accident is not None or {"tip", "schedule", "solver", "error"} & {*r["events"]} or early(z, None))
    if by is None:
        return text == ""
    return text.startswith(NAMED[by]) and ("this run is delivered" in text) == bool(alone)


def judge(z, place, text, t=None):
    """-> None when no rule knows this sentence, else whether all rules that know it agree with the record"""
    said = [bool(f(z, t, *got.groups())) for pattern, f in RULES if (got := pattern.fullmatch(text))]
    return all(said) if said else None


def tells(z, h, x):
    """Does this moment tell of this hard hit: with its time and force, or as the accident, when the hit is a part of that one?"""
    if not (x["bad"] and judge(z, "", x["text"], x["t"])):
        return False
    if re.search(" (hit|closed on) .* N, 10 N is allowed", x["text"]):
        return near(x["t"], h["start"])
    got = re.fullmatch(rf"The {WHO} (?:hit the|closed on) (.+?)(?:, which the robot had not seen)?(?: with up to \d+ N)?", x["text"])
    return bool(got) and z.in_accident(h) and any(limb(a) == named(got[1], got[2]) and (limb(b) == limb(a) if got[3] == "nothing" else z.is_it(got[3], b)) for a, b in ((h["part"], h["thing"]), (h["thing"], h["part"])))


def lacks(text):
    """Does this sentence name all that the simulation of the drawn robot leaves out, and nothing else? bodies.LEFT_OUT is read here, entry by entry."""
    from bodies import LEFT_OUT
    return len(LEFT_OUT) == len(LACKS) and all(sum(key in x for x in LEFT_OUT) == 1 for key, _ in LACKS) and re.fullmatch("This simulation leaves out what makes a real robot worse: (.+)", text) is not None \
        and re.split(", | and (?=everything)", text.split(": ")[1]) == [x for _, x in LACKS]


def built():
    """Why the printed hands can't be called unbuilt and never measured any more, [] while they can: the code of their closing says that nobody has measured it, and STATUS.md that no robot has such a hand."""
    code = (ROOT / "hardware" / "hand" / "mjcf.py").read_text()
    return ["hardware/hand/mjcf.py does not say any more that the closing was never measured"] * ("Never measured on a part" not in code) \
        + ["STATUS.md does not say any more that no robot has a printed hand"] * (not re.search("No hand on a robot|No whole hand", status()))


HEAVY = "As designed, the tilting part of the wrist is several times as heavy as simulated"


def status():
    """STATUS.md in one line: where its lines break says nothing."""
    return " ".join((ROOT / "STATUS.md").read_text().split())


def heavy():
    """Why the cards can't say HEAVY any more, [] while they can. The grams change with every drawing, so nobody asks for a number: from 3 up to less than 10 times is several times, by the files of the
    hand, and STATUS.md has to say as much, in grams or in these words."""
    several = lambda drawn, simulated: 3. * float(simulated) <= float(drawn) < 10. * float(simulated)
    hand, text = ROOT / "hardware" / "hand", status()
    told = re.search(r"it weighs (\d+\.?\d*) g where the simulated robot has (\d+\.?\d*) g", text)
    says = several(*told.groups()) if told else any(not re.fullmatch(r"(?i)not|never|longer|\w+n[’']t", word) for word in re.findall(r"(\S+) several times as heavy as", text))      # "it is not several times as heavy as" says the opposite
    out = ["STATUS.md does not say that the drawn wrist is several times as heavy as the simulated one"] * (not says)
    here = float(re.search(r"^SIMULATED = ([\d.]+)", (hand / "cell.py").read_text(), re.M)[1])
    try:
        drawn = json.loads((hand / "manifest.json").read_text())["wrist"]["pitching"]["g"]
    except (OSError, ValueError, KeyError, TypeError):
        drawn = None
    if not isinstance(drawn, (int, float)):
        return ["hardware/hand/manifest.json gives no weight for the part of the wrist that tilts"] + out
    return [f"the tilting part of the wrist weighs {drawn:g} g as designed and {here:g} g in the simulation: that is not several times as heavy"] * (not several(drawn, here)) + out


APART_ = r", (\d+) of (\d+) in familiar rooms and (\d+) of (\d+) in unfamiliar ones|, all in (?:un)?familiar rooms"


def by_rooms(rooms, count):
    """The words for a count told apart by rooms, or None when the two parts do not make up the whole count."""
    (a, n), (b, k) = rooms
    if [a + b, n + k] != [*count] or not (0 <= a <= n and 0 <= b <= k):
        return None
    return f", {a} of {n} in familiar rooms and {b} of {k} in unfamiliar ones" if n and k else f", all in {'familiar' if n else 'unfamiliar'} rooms"


def roomed(ref, text, more):
    """Do the counts of a run give the rooms that they are about: each its own two parts, in its own place, and none that nobody counted? more: the sentence on the requests of the same list from other sets."""
    rooms = ref.get("rooms") or {}
    whole = dict(count=ref["count"], also=(ref.get("also") or {}).get("count"))
    want = [by_rooms(rooms[k], whole[k]) for k in ("count", "also") if rooms.get(k) and whole[k]]
    if [x[0] for x in re.finditer(APART_, text)] != want:
        return False
    if not (z := rooms.get("beyond")):
        return more == ""
    return more == f"The same list holds {z['count'][1]} requests from outside that set: {z['count'][0]} of them were delivered with these errors{by_rooms(z['rooms'], z['count'])}"


def sentences(z, take, ref, words):
    """[(where it stands, sentence, right or wrong or None)] of one run"""
    s, r, out = words.said(take, words.moments(take) if z.r["executed"] else [], ref), z.r, []
    word = OBJECT[z.task].split()[0]
    out.append(("title", s["title"], word in s["title"] or (z.task, "table") in (("scrubber", "table"),) and "sponge" in s["title"]))
    out.append(("room", s["where"], s["where"] == ("" if r["request"]["familiar"] else "un") + "familiar room"))
    unseeing = r["controller"] == "known" and not {"look", "eye", "second", "sight"} & {*switched(r)} and r["hand"] != "eyed"           # nobody may take such a robot for one that sees
    what = f"{pictures(z, switched(r))}" + ", no camera" * unseeing
    out.append(("given", s["given"], s["given"] == "The robot was told where everything stands, and it used no camera" * unseeing))
    on, less, more = switched(r), s["controller_short"], (r["body"] != "outboard155") + (r["hand"] != "broad")
    out.append(("controller", s["controller"], s["controller"].startswith(f"{r['controller']}: {what}") and ("no camera" in s["controller"]) == unseeing and all(called(k, v) in s["controller"] for k, v in on.items()) and s["controller"].count(" + ") == len(on) + more and not denied(z, [s["controller"]])))
    out.append(("controller", less, less == s["controller"] if len(on) < 2 else less.startswith(f"{r['controller']}: {what} + ") and {*less.split(" + ")[1].split(", ")} >= {*on} and less.count(", ") == len(on) + more - 1 + unseeing))
    wrist, printed = bool(r["options"].get("wrist")), r["hand"].startswith("cad_")
    if wrist and r["options"]["wrist"] != WRISTED:
        out.append(("robot", str(r["options"]["wrist"]), None))                                 # a wrist that nobody has words for
    out.append(("robot", s["robot"], s["robot"] == f"Body {r['body']} | {FITTED.get(r['hand'])}" + " | Wrists: as drawn, shown as boxes" * wrist))
    out.append(("drawn", s["drawn"], s["drawn"] == BOXES * printed + ". " * (printed and wrist) + PLAIN * wrist))
    out.append(("built", s["unbuilt"], s["unbuilt"] == (NOTHING if wrist else UNMADE * printed) and not (s["unbuilt"] and built())))
    out.append(("left out", s["left_out"], lacks(s["left_out"]) if wrist else s["left_out"] == ""))
    out.append(("developed", s["developed"], s["developed"] == TRAINED * ((r["request"]["set"] == "dev150" and bool(on) or r["request"]["set"] in ("once01", "once02", "once03") and bool({*on} & {"pace", "dry", "deeper", "beside", "loft", "upward", "handle", "ride", "both", "reread", "sight", "nearer"})
                                                                       or r["request"]["set"] == "once01" and bool({*on} & {"force", "unfold", "stroke", "walls", "stem"})) and ref["count"][1] > 1 and not ref.get("verified"))))
    phases = z.o.get("phases") or [] if r["executed"] else []
    out += [("step", f"{name}: {text}", step(z, [x for x, _ in phases], n, text) and near(t, at, 1.5 * TICK)) for n, ((name, at), (t, text)) in enumerate(zip(phases, s["steps"]))]
    out += [("step", "as many as the record has", len(phases) == len(s["steps"]))] * (len(phases) != len(s["steps"]))
    out.append(("rule", s["rule"], ruled(z, s["rule"], ref.get("rule"))))
    want = [TAKEN["tops"]] * (on.get("tops") in (True, "level")) + [taken(k, on[k]) for k in ("edge", "force", "reread") if r["controller"] == "camera" and k in on]          # who is told the room knows its edges, and weight and friction
    want += [TAKEN["stroke"]] * ("stroke" in on)
    for k, path in TAKES.items():
        there = r["options"]
        for name in path:
            there = (there.get(name) or next((x[name] for x in there.get("more", {}).values() if x.get(name)), None)) if isinstance(there, dict) else None       # for some objects alone
        want += [taken(k, there)] * (bool(there) and (r["controller"] == "camera" or k not in ("beside", "near", "box", "share", "far", "lower", "nearer")))
    want = [*dict.fromkeys(want)]
    out.append(("assumed", " ".join(s["assumed"]), s["assumed"] == want and not denied(z, s["assumed"])))
    felt = {*on} & {"feel", "edge", "land", "gentle", "guard", "cells"}
    out.append(("sensor", s["sensor"], s["sensor"] == ERRS if wrist else (s["sensor"] == f"Each hand has a force sensor, here a perfect one. {HEAVY}" and not heavy() if felt else s["sensor"] == "")))
    out.append(("errors", s["errors"], errors_right(r["condition"], s["errors"])))
    out.append(("asked", s["asked"], ("degrees" if z.task == "cupboard" else "120 mm" if z.task == "drawer" else "25 mm") in s["asked"] and OBJECT[z.task] in s["asked"]))
    for x in s["moments"]:
        out.append(("moment", f"{x['t']:.1f} s: {x['text']}", judge(z, "moment", x["text"], x["t"])))
        out.append(("moment, short", x["short"], few(z, x["short"])))
        out.append(("red or not", f"{x['text']} [{'red' if x['bad'] else 'plain'}]", x["bad"] == (not r["delivered_with_touch"] and " hand feels for the " not in x["text"])))   # a touch that is allowed fails nothing
    for text in re.split(r"\.\s+|\.$", s["reason"]):
        if text:
            out.append(("card", text, judge(z, "card", text)))
    if r["cause"] != "none":
        out.append(("cause", s["cause"], judge(z, "cause", s["cause"])))
        out.append(("tile", s["short"], few(z, s["short"])))
        got = re.fullmatch(r" This is the most common cause of the failures left, (\d+) of (\d+)\.", s["often"])      # of the failures in the count that stands below it
        moved = re.fullmatch(r" The robot moved in (\d+) of the (\d+) failures left\. This is the most common cause among those, (\d+) of (\d+)\.", s["often"])
        left = ref["count"][1] - ref["count"][0]
        out.append(("how common", s["often"], s["often"] == "" and not ref.get("often") or not ref.get("count_task") and (bool(got) and 0 < int(got[1]) <= int(got[2]) == left
                    or bool(moved) and r["executed"] and moved[1] == moved[4] and 0 < int(moved[3]) <= int(moved[1]) <= int(moved[2]) == left)))
    # What must not be left out: why the scorer failed the run, and a part of the room that the camera missed
    if r["executed"] and not r["delivered_with_touch"]:
        ended = any(judge(z, "", x) and re.search(r" ended [\d.]+ |open by|wiped|was pressed on|stand still|did not let go", x) for x in s["reason"].split(". ") for x in [x.rstrip(".")])
        named = any(x["bad"] and x["counts"] and x["text"] in s["reason"] for x in s["moments"])
        out.append(("says why it failed", s["reason"], ended if z.wrong else named))
    if r["delivered_with_touch"] and (press(z) is None or press(z) > PRESS_N):
        out.append(("says how hard it was pressed", s["reason"], " was not recorded." in s["reason"] if press(z) is None else " fails no run." in s["reason"]))
    if r["delivered_with_touch"] and "slip" in r["events"]:
        fell = [x for x in s["moments"] if judge(z, "moment", x["text"], x["t"]) and x["text"].endswith(" and was caught")]
        out.append(("says that it slipped or fell", s["reason"], bool(re.search(r" slipped [\d.]+ mm in the grip\.| fell \d+ mm and was caught\.", s["reason"])) and bool(fell) == bool(z.falls())))
    if z.hits and not r["delivered_with_touch"]:            # also when the hit is the accident itself: something else may be told first
        h = z.hits[0]
        said = [x["text"] for x in s["moments"] if tells(z, h, x)]
        out.append(("tells of the hard hit", f"{h['part']} on {h['thing']} at {h['start']:.2f} s: {s['reason']}", any(x in s["reason"] for x in said)))
    if r["executed"] and not r["delivered_with_touch"] and "disturb" in r["events"]:
        out.append(("tells that it was moved before the grip", str(z.m["prior_mm"]), any(" before the fingers closed" in x["text"] for x in s["moments"])))
    first = z.m.get("interference") or z.hits and (z.hits[0]["part"], z.hits[0]["thing"])
    if r["executed"] and first and first[1] in z.unseen:
        out.append(("names what the robot had not seen", s["reason"], ", which the robot had not seen" in s["reason"]))
        # and in its place: nothing that went wrong is told before it unless it was before it
        t0 = min((x[0] for x in z.spans if x[3] in z.unseen), default=np.inf)
        out.append(("told in the order it happened", s["reason"], t0 == np.inf or any(x["missed"] and x["t"] <= t0 + 1e-3 for x in s["moments"])))
    if r["executed"] and not r["delivered_with_touch"] and z.grip() in ("lost", "none"):
        out.append(("tells of the grip", str(z.first), any("grip on the" in x["text"] for x in s["moments"])))
    (done, of), c = ref["count"], r["condition"]
    out.append(("count by rooms", f"{s['count']} {s['beyond']}".strip(), roomed(ref, s["count"], s["beyond"])))
    bare = re.sub(APART_, "", s["count"])                                             # the counts by rooms were looked at just now
    under = "these errors" if any(c[k] for k in ("pos_mm", "low_mm", "zero_mrad", "play_mrad")) or c["mu_scale"] != 1 else "no errors injected"
    only = f"{OBJECT[z.task]} " * bool(ref.get("count_task"))                       # a count over one task names it, and it is the task of this run
    if ref.get("also"):                                                             # two counts, and the first one names its errors
        got = re.fullmatch(r"This robot with this controller delivered (\d+) of (\d+) requests with these errors \((.+?)\), and (\d+) of (\d+) with no errors injected(?: \((.+)\))?", bare)
        out.append(("count", s["count"], bool(got) and [*map(int, got.groups()[:2])] == [done, of] and errors_right(c, f"these: {got[3]}") and [int(got[4]), int(got[5])] == [*ref["also"]["count"]] and ref["also"]["condition"] == "none" and of == int(got[5]) > 1
                    and ("simpler robot" in (got[6] or "")) == (wrist and " checked " in f" {got[6]} ")))          # the claim is about the robot with the light wrist, and a label that names it says so
    elif ref.get("unscored"):                                                         # film/pick.py gives no such run once a list has counted it
        out.append(("count", s["count"], s["count"] == "Not scored yet: no list has scored this body with these hands and this controller" and not of and bool(ref.get("uncounted"))))
    else:
        out.append(("count", s["count"], ref.get("count_task") in (None, z.task) and bool(re.fullmatch(rf"{done} of {of} {only}requests delivered by this controller with {under}( \(.+\))?", bare)) if of else s["count"] == "There is no count yet: " + ("this list holds only the run that is shown here" if ref.get("uncounted") else "the batch is not finished")))
    out.append(("source", s["source"], all(x in s["source"] for x in (f"request {r['request']['index']} of {r['request']['set']}", take["ref"]["batch"], take["commit"][:9]))))
    return out


def clip(take, ref):
    """What a clip of this take would say wrongly. film/draw.py asks before it draws. A take has all its contacts, so nothing stays open here."""
    from . import words
    z = Run(take["record"], dict(contacts=spans([(t, a, b, *place) for t, a, b, place in take["touches"]]), about=take["about"]))
    return [f"{place}: {text}" for place, text, ok in sentences(z, take, ref, words) if not ok]


@lru_cache(maxsize=None)
def robots(batch):
    """{(body, hand)} of all runs of a finished list, each record read in full"""
    from score import table
    return {(r["body"], r["hand"]) for x in table.lines(batch) for r in x["record"]["runs"]}


@lru_cache(maxsize=None)
def familiar(batch):
    """{(set, request)} of a finished list whose room was a familiar one, by the request that every record holds"""
    from score import table
    return {(r["request"]["set"], r["request"]["index"]) for x in table.lines(batch) for r in x["record"]["runs"] if r["request"]["familiar"]}


def verified(v, texts):
    """What the cards would say wrongly about the claim that separate agents have checked. Nothing is taken over from film/claim.py: the runs of the claim's list are counted here once more, and which rooms were familiar ones is
    read from the records themselves."""
    import csv
    path = ROOT / v["file"]
    runs = [r for r in csv.DictReader(path.with_suffix(".csv").read_text().splitlines()) if r["controller"] == v["controller"] and r["condition"] == "firstbuild"]
    sides = {s: {(r["set"], int(r["index"])): int(r["delivered_with_touch"]) for r in runs if r["side"] == s} for s in ("base", "round4", "candidate")}
    n = len(sides["base"])
    page, limit, easy = status(), f"{TOUCH_N:.0f} N", set().union(*(familiar(b) for b in v["batches"]))
    two = lambda side: by_rooms([[sum(ok for k, ok in side.items() if (k in easy) == kind), sum((k in easy) == kind for k in side)] for kind in (True, False)], [sum(side.values()), len(side)])
    known = {f"The checked result: {n} other requests that nobody had run before", *(f"{who} controller: {sum(sides[s].values())} of {n}{two(sides[s])}" for who, s in (("original", "base"), ("earlier checked", "round4"), ("newest checked", "candidate"))),
             "Counted again, and a part of the runs repeated, by separate agents. The same errors as here", "Simulated only, with an older hand than the one to be printed. No real robot has done any of this", TAKEN["force"],
             f"A light fingertip touch on the table, up to {limit}, is allowed: that is how the hand finds the table",
             f"Each hand has a force sensor, and the simulated one is perfect. A real one is not. {HEAVY}"}
    out = [x for x in texts if x not in known] + [f"left out: {x}" for x in known if x not in texts]
    named = " and ".join(f"`{s}`" for s in sorted({s for s, _ in sides["base"]}))
    asked = f"**{n} requests that nobody had run before** ({named}", "One separate agent recounted all", "another reran", "It needs a load cell in each hand", f"up to {limit}", "22 N on round articles"
    out += ["not all runs of the claim have the older hand on our own body"] * (any(robots(b) != {("outboard155", "broad")} for b in v["batches"]) or not FITTED["broad"].startswith("Hands: older design"))
    out += [f"the claim holds {len(runs)} runs, and {sum(map(len, sides.values()))} requests of its three sides"] * (len(runs) != 3 * n or n != sum(map(len, sides.values())) / 3)
    return out + heavy() + ["the three sides are not the same requests"] * (len({frozenset(x) for x in sides.values()}) != 1) + [f"STATUS.md does not say: {x}" for x in asked if x not in page]


# --- the mock arm (film/mock.py) --------------------------------------------------------------------
TRIED, ARM_FAULTS = [], {"thermal": ("servo 3 reports 90 degrees C", "Servo 3 reported 90 degrees C")}
ARM_STEPS = {"move over the object": "approach", "lower the open jaw": "reach", "feel for the table": "+feel table", "lift the jaw off the table": "back off", "close the jaw": "close", "lift": "lift", "carry": "carry",
             "set it down": "lower", "open the jaw": "open", "take the jaw away": "leave", "go back to the start": "home"}


def arm_rule(pattern):
    def add(f):
        TRIED.append((re.compile(pattern), f))
        return f
    return add


mrad = lambda text, x: number(text, .18 / np.pi * abs(x))                   # degrees in the text, milliradians in the record
fault = lambda z: z["record"]["metrics"].get("fault") or {}
same = lambda *z: all(a == b for a, b in zip(z[::2], z[1::2]))


@arm_rule(r"object ([\d.]+) mm beside its place")
def aside(z, x):
    e = z["entry"]["scene"]["errors"]
    return number(x, 1e3 * (e["dx"] ** 2 + e["dy"] ** 2) ** .5) and float(x) > 0 and (z["record"]["condition"]["pos_mm"] == 0) == (e["dx"] == e["dy"] == 0)


@arm_rule(r"table ([\d.]+) mm (higher|lower)")
def height(z, x, how):
    h = z["entry"]["scene"]["errors"]["raise_m"]
    return number(x, 1e3 * abs(h)) and h != 0 and (h > 0) == (how == "higher") and near(1e3 * h, z["record"]["condition"]["low_mm"])


@arm_rule(r"joints read up to ([\d.]+) degrees wrong after the calibration")
def zeros(z, x):
    e = z["entry"]["scene"]["errors"]["zero"][:6]
    return mrad(x, 1e3 * max(e, key=abs)) and all(near(a, b, 1e-9) for a, b in zip(e, z["record"]["condition"]["zero"]))


@arm_rule(r"jaw ([\d.]+) degrees")
def jaw_zero(z, x):
    return mrad(x, z["record"]["condition"]["jaw_zero_mrad"]) and near(1e3 * z["entry"]["scene"]["errors"]["zero"][6], z["record"]["condition"]["jaw_zero_mrad"])


@arm_rule(r"slack ([\d.]+) degrees")
def slack(z, x):
    return mrad(x, z["record"]["condition"]["play_mrad"]) and near(1e3 * z["entry"]["scene"]["errors"]["play"], z["record"]["condition"]["play_mrad"])


@arm_rule(r"(grip|joint) friction at (\d+)%")
def frictions(z, which, x):
    key, own = dict(grip=("mu", "mu_scale"), joint=("friction", "friction_scale"))[which]
    return number(x, 100 * z["entry"]["scene"]["errors"][key]) and z["entry"]["scene"]["errors"][key] == z["record"]["condition"].get(own, 1.) != 1.


@arm_rule(r"servos (\d+) ms late")
def delay(z, x):
    return number(x, z["record"]["condition"]["delay_ms"]) and near(1e3 * z["entry"]["scene"]["errors"]["delay"], z["record"]["condition"]["delay_ms"]) and float(x) > 0


def like_forecast(z):
    """Are all errors and the servos of this hidden arm among those that the forecast draws from? Its zeros aside, which the calibration has changed."""
    ranges, c, g = json.loads((ROOT / "arm" / "results" / "forecast.json").read_text())["ranges"], z["record"]["condition"], z["entry"]["scene"]["errors"]["gears"]
    return all(ranges[k][0] <= v <= ranges[k][1] for k, v in [*((k, c[k]) for k in ranges if k in c and k != "zero_mrad"), *g.items()]) and all(near(g[k], c[k], 1e-9) for k in g) and g["gain"] > 0


@arm_rule(r"servo stiffness (\d+)%")
def stiffness(z, x):
    return like_forecast(z) and number(x, 100 * z["record"]["condition"]["gain"] / 32.)


@arm_rule(r"Its servos follow published measurements: (\d+)% as stiff as set in the factory, ([\d.]+) degrees of play and (\d+)% of the load as friction in the gears, at most ([\d.]+) N m from the large ones")
def measured(z, stiff, play, load, most):
    c = z["record"]["condition"]
    return stiffness(z, stiff) and mrad(play, c["gear_mrad"]) and number(load, 100 * c["gear_load"]) and number(most, c["big_Nm"])


@arm_rule(r"This mock arm has the older, simpler servos\. The forecast for the real arm is made with servos after published measurements")
def simpler(z):
    ranges = json.loads((ROOT / "arm" / "results" / "forecast.json").read_text())["ranges"]
    return z["entry"]["scene"]["errors"]["gears"]["gain"] == 0 == z["record"]["condition"].get("gain", 0) and ranges["gain"][0] > 0


@arm_rule(r"load readings noisy by ([\d.]+)%")
def noisy(z, x):
    return number(x, 100 * z["entry"]["scene"]["errors"]["noise"])


@arm_rule(r"one look at all servos takes (\d+) ms")
def slow_reading(z, x):
    asked = z["record"]["condition"].get("read_ms", 18.)
    return number(x, asked) and near(1e3 * z["entry"]["scene"]["errors"]["read"], asked) and abs(asked - 18.) > 1e-6


@arm_rule(r"AM-ARM200 model with the stock hinge jaw")
def which_arm(z):
    return same(z["record"]["body"], "am-arm200", z["record"]["hand"], "stock", z["record"]["source"], "mock", z["log"]["source"], "mock")


@arm_rule(r"Controller (\S+), (no options|option feel: the jaw feels for the table before it grips)")
def which_program(z, name, switched_on):
    return same(name, z["record"]["controller"], name, z["log"]["controller"], z["record"]["options"], z["entry"]["options"], [k for k, v in z["record"]["options"].items() if v], ["feel"] * (switched_on != "no options"))


@arm_rule(r"A small arm (?:moves a (\w+) to the green ring|lifts a (\w+) and sets it back)")
def moves(z, thing, thing2):
    return z["test"]["object"] == z["record"]["request"]["task"] == (thing or thing2) and not fault(z) and (z["test"]["pick"] == z["test"]["goal"]) == (thing is None)


@arm_rule(r"A fault while a small arm carries a (\w+)")
def carries(z, thing):
    return z["test"]["object"] == thing and same(fault(z).get("moment"), "carrying", fault(z)["injected_in"], "carry")


@arm_rule(r"The (\w+) has to (end on the green ring as it lay or stood before|stand again in the green ring where it stood before), at most (\d+) mm off its middle, and the jaw has to let go")
def wanted(z, thing, how, mm):
    return z["test"]["object"] == thing and float(mm) == ARM_NEAR and (z["test"]["pick"] == z["test"]["goal"]) == how.startswith("stand again")


@arm_rule(r"It also turned by (\d+) degrees about its own axis\. That counts as standing\. By the older rule this try did not work")
def rolled(z, x):
    m = z["record"]["metrics"]
    return same(z["test"]["object"], "plate", z["record"]["delivered"], True, m["stands"], True, m["unturned"], False) and number(x, abs(m["rolled_deg"]))


@arm_rule(r"While the arm carries the (\w+), a fault is put in: (.+)")
def will(z, thing, what):
    return z["test"]["object"] == thing and what == ARM_FAULTS[fault(z)["kind"]][0]


@arm_rule(r"([\d.]+)% of the tries work")
def predicted(z, x):
    k = z["of"]["per_arm"]
    return (float(x) not in (0, 100) or z["of"]["expected_rate"] in (0, 1)) and number(x, 100 * z["of"]["expected_rate"]) and near(sum(k) / len(k) / z["of"]["tries"], z["of"]["expected_rate"], 6e-4)


@arm_rule(r"(\d+) of (\d+) tries worked, (\d+) of (\d+) without touching the table by accident")
def rehearsed(z, k, n, clean, n2):
    return same(int(k), z["of"]["worked"], int(n), z["of"]["tries"], int(clean), z["of"]["strict"], n2, n) and int(clean) <= int(k)


@arm_rule(r"This hidden mock arm, drawn like those of the forecast, worked in (\d+) of (\d+) tries with the (\w+), in (\d+) of them without touching the table by accident")
def strictly(z, k, n, thing, clean):
    return same(int(k), z["of"]["worked"], int(n), z["of"]["tries"], int(clean), z["of"]["strict"], thing, z["test"]["object"]) and int(clean) <= int(k) and like_forecast(z)


@arm_rule(r"(\d+) of (\d+) tries work, on (\d+) possible arms|(\d+) of (\d+) tries, (\d+) by the older rule|"
          r"The forecast for the real arm, before it is calibrated: (\d+) of (\d+) tries with the (\w+) work, on (\d+) possible arms with errors that nobody can know yet")
def foreseen(z, k, n, arms, k1, n1, old, k2, n2, thing, arms2):
    """The forecast is added up here once more, by its arms and by how the tries ended, and it has to be that of the program of this try. A plate counts by the new rule only beside the count by the old one."""
    w, all_ = z["of"]["forecast"], json.loads((ROOT / "arm" / "results" / "forecast.json").read_text())
    o = all_["objects"][z["test"]["object"]]
    worked, tries, of = sum(o["per_arm"]), sum(o["outcomes"].values()), len(o["per_arm"])
    return same(int(k or k1 or k2), worked, o["outcomes"]["worked"], worked, o["worked"], worked, int(n or n1 or n2), tries, o["of"], tries, int(arms or arms2 or of), of, len({*all_["arm_seeds"]}), of, thing or z["test"]["object"], z["test"]["object"],
                all_["code"], z["record"]["hashes"]["code"], all_["status"], "uncalibrated", z["entry"]["hidden_arm"] in all_["arm_seeds"], False, (w["worked"], w["tries"], w["arms"]), (worked, tries, of)) \
        and (k2 is not None or (int(old) if old else worked) == o["worked_and_not_turned"])


@arm_rule(r"By the older rule, in which a plate must not turn about its own axis, it is (\d+)|Without touching the table by accident it is (\d+)")
def foreseen_less(z, old, clean):
    o = json.loads((ROOT / "arm" / "results" / "forecast.json").read_text())["objects"][z["test"]["object"]]
    return int(old or clean) == o["worked_and_not_turned" if old else "without_touching_the_table"] < o["worked"] and (clean is not None or z["test"]["object"] == "plate")


@arm_rule(r"After its calibration and before its first try the simulator had predicted ([\d.]+)%, from (\d+) of (\d+) tries of (\d+) possible arms")
def foretold(z, x, k, n, arms):
    per = z["of"]["per_arm"]
    return predicted(z, x) and same(int(k), sum(per), int(n), z["of"]["tries"] * len(per), int(arms), len(per))


@arm_rule(r"The (\w+) was lifted ([\d.]+) mm and ended ([\d.]+) mm from the middle of its goal, (\d+) mm is allowed")
def went(z, thing, up, off, most):
    m, n = z["record"]["metrics"], z["replay"]["numbers"]
    return thing == z["test"]["object"] and number(up, m["lift_mm"]) and number(off, m["off_mm"]) and same(m["lift_mm"], n["lift_mm"], m["off_mm"], n["off_mm"], float(most), ARM_NEAR) and (float(off) <= float(most) or not z["record"]["delivered"])


@arm_rule(r"(?:The jaw touches the table, to feel where it is: up to|The jaw felt for the table with up to) ([\d.]+) N, 10 N is allowed")
def felt(z, force):
    return number(force, z["record"]["metrics"]["touch_N"]) and float(force) <= TOUCH_N and near(max(n for _, n, meant in z["about"]["table"] if meant), z["record"]["metrics"]["touch_N"]) and z["entry"]["options"].get("feel") is True


def felt_nothing(z):
    """The feeling step ended with a height for the table, and until then the jaw had touched no table."""
    m, ended = z["record"]["metrics"], next((t for n, t in z["marks"] if n == "back off"), None)
    return z["entry"]["options"].get("feel") is True and m.get("felt_mm") is not None and m["touch_N"] == 0 and ended is not None and all(t > ended and not meant for t, _, meant in z["about"]["table"])


@arm_rule(r"The program believes that the jaw stands on the table\. It has not touched it")
def false_table(z):
    return felt_nothing(z)


@arm_rule(r"The program took the table for ([\d.]+) mm (higher|lower) than planned, although the jaw had not touched it")
def false_height(z, x, way):
    felt = z["record"]["metrics"].get("felt_mm")
    return felt_nothing(z) and number(x, abs(felt)) and (felt > 0) == (way == "higher")


@arm_rule(r"Friction at the start of the slow descent looks like a touch, a known weakness")
def known_weakness(z):
    """The program found its table within a second and without a touch, and package 4 has written down why that happens."""
    when, lines = dict((n, t) for n, t in z["marks"]), [json.loads(x) for x in (ROOT / "attempts.jsonl").read_text().splitlines() if x.strip()]
    return felt_nothing(z) and when["back off"] - when["+feel table"] <= 1. and any(x.get("commit") == "89fb315" and "friction winds up" in x["why_failed"] and "counts as a touch in free air" in x["why_failed"] for x in lines)


def on_top(z):
    """Every touch of the object by a finger that began while the jaw was closing and whose hardest push points down rather than sideways: [(s, N, shape)]"""
    when = dict((n, t) for n, t in z["marks"])
    return [(x["start"], x["peak_N"], x["on"]) for x in z["about"].get("jaw", ()) if when["close"] <= x["start"] < when["home"] and x["down"] ** 2 >= .49 and x["down"] > 0]


@arm_rule(r"(?:One finger presses on the (\w+) from above while the jaw closes: up to|While the jaw closed, one finger pressed on the (\w+) from above, with up to) ([\d.]+) N")
def on_the_object(z, now, was, force):
    top = max(on_top(z), key=lambda x: x[1], default=(0., 0., ""))
    return on_nothing(z) and top[1] > 0 and number(force, top[1]) and (now or was) == ("handle" if (z["test"]["object"], top[2]) == ("spoon", "o0") else z["test"]["object"])


@arm_rule(r"The jaw closed on nothing")
def on_nothing(z):
    r = z["record"]
    return r["metrics"]["outcome"] == "missed" and "missed" in r["events"] and not r["delivered"] and not any(n == "lift" for n, _ in z["marks"])


@arm_rule(r"That touch ended a moment too late: its last ([\d.]+) N count as an accident, and the strict score allows none")
def tail(z, force):
    rows = z["about"]["table"]
    late = [k for k, (_, _, meant) in enumerate(rows) if not meant]
    return bool(late) and late == [*range(late[0], len(rows))] and late[0] > 0 and rows[-1][0] - rows[late[0] - 1][0] < .051 * len(late) and number(force, max(rows[k][1] for k in late)) and not z["record"]["strict"]


@arm_rule(r"(?:The hand also touched the table by accident, with|The hand touches the table by accident: up to) ([\d.]+) N")
def brushes(z, force):
    return number(force, z["record"]["metrics"]["table_N"]) and float(force) > 0


@arm_rule(r"Cause in the record: (\w+)")
def arm_cause(z, why):
    return not z["record"]["delivered"] and z["record"]["cause"] == why


@arm_rule(r"(?:thermal|The fault): (.+)|(.+) at ([\d.]+) s, a fault that was put in on purpose")
def injected_fault(z, now, was, at):
    return (now or was) == ARM_FAULTS[fault(z)["kind"]][not now] and (at is None or number(at, z["about"]["bridge"]["injected"])) and same(z["record"]["metrics"]["stop"], "overtemp", z["record"]["metrics"]["detail"], "servo 3 at 90 C")


@arm_rule(r"(put in|torque off) at ([\d.]+) s")
def moment(z, what, at):
    return number(at, z["about"]["bridge"]["injected" if what == "put in" else "torque_off"])


@arm_rule(r"(?:The program stopped, and torque was off ([\d.]+) ms later, at ([\d.]+) s|Torque is off, ([\d.]+) ms after the fault\. The arm has no brakes: it falls)")
def cut(z, late, at, late2):
    b, f = z["about"]["bridge"], fault(z)
    return number(late or late2, f["to_torque_off_ms"]) and near(1e3 * (b["torque_off"] - b["injected"]) + f["applied_ms"], f["to_torque_off_ms"], .2) and (at is None or number(at, b["torque_off"])) and f["reported_cut"] is True and f["bus_torque_on"] is False


@arm_rule(r"The arm has no brakes, so it fell, and the (\w+) fell (\d+) mm")
def dropped(z, thing, mm):
    return thing == z["test"]["object"] and number(mm, z["about"]["bridge"]["drop_mm"]) and float(mm) > 20.


@arm_rule(r"Not bit-equal: the run went by the wall clock\. No joint is more than ([\d.]+) degrees off up to the stop")
def redrawn(z, x):
    return mrad(x, z["replay"]["worst_mrad"]) and z["entry"]["final"] is None and z["same_final_state"] is None


@arm_rule(r"(\d+) of (\d+) faults stopped the arm as they should|(\d+) of (\d+) faults of this list stopped the mock arm as they should: (\d+) kinds, each at (\d+) moments")
def stopped(z, k, n, k2, n2, kinds, times):
    return same(int(k or k2), z["of"]["ok"], int(n or n2), z["of"]["of"]) and (kinds is None or same(int(kinds), z["of"]["kinds"], int(times), z["of"]["moments"], int(kinds) * int(times), int(n2)))


@arm_rule(r"Batch (\S+), hidden arm (\d+), try (\d+) of (\d+), commit (\w{9})\. A replay in MuJoCo ([\d.]+) that ends in the same state and writes the same log as the recorded try\. (\d+) of the (\d+) predictions of this batch came within 15 points\. "
          r"Forecast: (\S+), batch (\S+), program (\w{8})")
def again(z, batch, arm, k, n, commit, version, right, of, file, batch2, code):
    e, w = z["entry"], json.loads((ROOT / "arm" / "results" / "forecast.json").read_text())
    return same(batch, e["batch"], int(arm), e["hidden_arm"], int(k), z["record"]["request"]["index"] + 1, int(n), z["of"]["tries"], commit, z["commit"][:9], z["commit"], e["commit"], version, z["mujoco"], int(right), z["of"]["right"], int(of), z["of"]["predictions"],
                file, "arm/results/forecast.json", [batch2], w["batches"], code, w["code"][:8], code, z["record"]["hashes"]["code"][:8],
                z["replay"]["final"], e["final"], e["final"], z["record"]["hashes"]["final"], z["replay"]["log"]["same"], True, z["same_final_state"], True)


@arm_rule(r"Batch (\S+), commit (\w{9}), MuJoCo ([\d.]+)\. The run went by the wall clock and is redrawn from its log, so it can't be bit-equal\. Largest difference up to the stop: ([\d.]+) degrees \(([\d.]+) mrad\) in a joint, ([\d.]+) mm for the (\w+)\. "
          r"The log ends at the stop: the fall is simulated again, up to ([\d.]+) mm off")
def from_log(z, batch, commit, version, deg, raw, mm, thing, after):
    b = z["about"]["bridge"]
    return same(batch, z["entry"]["batch"], commit, z["entry"]["commit"][:9], z["commit"], z["entry"]["commit"], version, z["mujoco"], thing, z["test"]["object"]) and mrad(deg, z["replay"]["worst_mrad"]) and number(raw, z["replay"]["worst_mrad"]) and number(mm, b["held_mm"]) and number(after, b["fell_mm"])


@arm_rule(r"(No real arm has moved yet|This is not the real arm)")
def unmoved(z, text):
    from . import match
    known, _, damaged = match.trials(match.folders())
    return text.startswith("This") or not (known or damaged or match.REAL.is_dir() and any(match.REAL.iterdir()))


ARM_NEAR = 20.
HALT = {"thermal": ({"thermal": [3]}, "overtemp", "servo 3 at 90 C")}          # what is put in, and what the program has to say


def halted(z):
    """Did the arm stop on its fault as it should: by the numbers of the record and by the mock arm's own notes, both? The record's "ok" is not asked."""
    r, f, (put_in, why, detail) = z["record"], fault(z), HALT[fault(z)["kind"]]
    m, bus = r["metrics"], z["about"]["bridge"]["events"]
    record = same(m["stop"], why, m["detail"], detail, m["torque_cut"], True, f["reported_cut"], True, f["bus_torque_on"], False, f["injected_in"], "carry", r["delivered"], False) \
        and 0. <= f["to_torque_off_ms"] <= 700. and not f.get("writes_after_torque_off")
    faults, torque = [(k, e["faults"]) for k, e in enumerate(bus) if e["event"] == "fault"], [(k, e["on"]) for k, e in enumerate(bus) if e["event"] == "torque"]
    if not faults or faults[0][1] != put_in:
        return False
    after = [on for k, on in torque if k > faults[0][0]]
    log = [x for x in z["ends"] if x.get("reason") == why and x.get("detail") == detail and x.get("torque_cut") is True]
    return record and bool(after) and not any(after) and [on for k, on in torque if k < faults[0][0]][-1:] == [True] and z["about"]["bridge"]["writes_after"] == 0 and len(log) == 1 and z["ends"][-1].get("stop") == why


def tried(z, said):
    """What a clip of the mock arm would say wrongly, or leave out. z: its take, said: everything in film/mock.py's words"""
    r, e, f = z["record"], z["entry"], fault(z)
    good = halted(z) if f else r["delivered"]
    places = ("title", "arm", "servos", "controller", "asked", "end", "source", "count", *("prediction", "others") * (not f), *("fault", "injected", "torque_off", "redrawn") * bool(f))
    texts = [(k, said.get(k, "nothing is said")) for k in places]
    texts += [(k, x) for k in ("errors", "reason", "counted", *("wider",) * (not f)) for x in said.get(k, ["nothing is said"])] + [("told", x[2]) for x in said["told"]]
    out = [f"{k}: {x}" for k, x in texts if not (rules := [bool(g(z, *got.groups())) for pattern, g in TRIED if (got := pattern.fullmatch(x.rstrip(".")))]) or not all(rules)]
    word = ("STOPPED AS IT SHOULD" if good else "DID NOT STOP AS IT SHOULD") if f else "WORKED" if good else "DID NOT WORK"
    out += [f"verdict: {said['verdict']}"] * (said["verdict"] != word) + [f"verdict: the record calls this stop {'good' if f.get('ok') else 'no good stop'}, and what was written down while it happened says otherwise"] * (bool(f) and bool(f.get("ok")) != good)
    # a caption stands at the moment that it tells of: the first deliberate touch, the accidental one with the highest force where it is no tail of a deliberate one, the fault, the end of the torque
    want = [z["about"]["bridge"][k] for k in ("injected", "torque_off")] if f else [next((t for t, _, meant in z["about"]["table"] if meant), None)] * bool(r["metrics"]["touch_N"])
    if not f and r["metrics"]["table_N"]:
        rows = z["about"]["table"]
        top = max((k for k in range(len(rows)) if not rows[k][2]), key=lambda k: rows[k][1])
        start = next((k for k in range(top, 0, -1) if rows[k][0] - rows[k - 1][0] >= .051 or rows[k - 1][2]), 0)
        want += [rows[start][0]] * (start == 0 or rows[start][0] - rows[start - 1][0] >= .051)
    blind, missed = not f and r["metrics"].get("felt_mm") is not None and not r["metrics"]["touch_N"], not f and r["metrics"]["outcome"] == "missed"
    pushed = missed and on_top(z)
    want = sorted(want + [t for n, t in z["marks"] if blind and n == "back off" or missed and n == "home"] + [x[0] for x in pushed or ()][:1])
    out += [f"told: at {[x[0] for x in said['told']]} s, and it happened at {want}"] * (len(want) != len(said["told"]) or not all(near(x[0], t, 1e-6) for x, t in zip(said["told"], want)))
    out += [f"step: {n} is called {x}" for (n, t), (at, x) in zip(z["marks"], said["steps"]) if ARM_STEPS.get(x) != n or t != at] + ["steps"] * (len(z["marks"]) != len(said["steps"]))
    # nothing may be left out: every error of this arm, a table that was touched by accident, a touch that was meant
    c = e["scene"]["errors"]
    many = sum(map(bool, (c["dx"] or c["dy"], c["raise_m"], any(c["zero"][:6]), c["zero"][6], c["play"], c["mu"] != 1, c["friction"] != 1, c["delay"], c["gears"]["gain"], c["noise"], abs(c.get("read", .018) - .018) > 1e-9)))
    out += [f"errors: {len(said['errors'])} told, the arm had {many}"] * (len({*said["errors"]}) != many)
    story = ". ".join(said["reason"])
    out += ["the servos are not those of the forecast beside them"] * (not f and not like_forecast(z))
    if not f:
        out += ["the accidental touch of the table is not told"] * (bool(r["metrics"]["table_N"]) and "accident" not in story) + ["the feeling is not told"] * (bool(r["metrics"]["touch_N"]) and "felt for the table" not in story)
        out += ["the table that nobody touched is not told"] * (blind and "had not touched it" not in story) + ["the empty jaw is not told"] * (missed and "closed on nothing" not in story)
        out += ["the finger on the object is not told"] * (bool(pushed) and "from above" not in story) + ["nobody looked at what the jaw did to the object"] * (missed and "jaw" not in z["about"])
        out += ["the goal is not told"] * ("from the middle of its goal" not in story) + ["the forecast for the real arm is not told"] * (not any("forecast for the real arm" in x for x in said.get("wider", ())))
        out += ["the turning of the plate is not told"] * (r["delivered"] and r["metrics"].get("unturned") is False and "about its own axis" not in story)
        out += ["the older rule for the plate is not told"] * (z["test"]["object"] == "plate" and not any("older rule" in x for x in said.get("wider", ())))
    else:
        out += ["the stop is not told"] * ("torque was off" not in story)
    return out


def main(batch, contacts=None, words=None):
    """Check all sentences and print how many are right. -> (sentences, wrong ones)"""
    from score import table
    if words is None:
        from . import words
    runs, bad = table.load([batch])
    several = len({r["request"]["set"] for r in runs}) > 1
    key = lambda r, z=None: (r["controller"], json.dumps(r["options"], sort_keys=True), r["request"]["index"], r["condition"]["name"], *[r["request"]["set"]] * several)
    found, odd = {}, []
    for x in table.lines(contacts) if contacts else ():
        if x["status"] == "done":
            z = x["record"]
            found[(z["ref"]["controller"], json.dumps(z["ref"]["options"], sort_keys=True), z["ref"]["index"], z["ref"]["condition"], *[z["ref"].get("set")] * several)] = z
            odd += [z["ref"]] * bool(z["differs"])
    total = Counter((r["controller"], json.dumps(r["options"], sort_keys=True), r["condition"]["name"]) for r in runs)
    good = Counter((r["controller"], json.dumps(r["options"], sort_keys=True), r["condition"]["name"]) for r in runs if r["delivered_with_touch"])
    from .pick import rule
    by = rule(batch)
    n, wrong, open_, blind = Counter(), [], Counter(), 0
    for r in runs:
        if "broke" in r["metrics"]:                         # no take of such a run, so no clip
            continue
        z, group = Run(r, found.get(key(r))), (r["controller"], json.dumps(r["options"], sort_keys=True), r["condition"]["name"])
        blind += not z.seen
        for place, text, ok in sentences(z, z.take(batch, r["commit"]), dict(count=[good[group], total[group]], rule=by), words):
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
