"""Draws clips from takes: one run, two runs side by side, or many at once. Reads only the saved positions; nothing is simulated here.

Every frame says SIMULATED, the task, the room, the controller, the errors and the speed. What went wrong is marked where and when it
happened, if the picture shows that place, and the picture stops at the first such moment. The end card gives verdict, cause and count.
"""
import io
import json
import os
from pathlib import Path
import re
from types import SimpleNamespace

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco as mj
from PIL import Image, ImageColor, ImageDraw
import numpy as np

from rig import record as records

from . import MUJOCO, SIM, claim, clip, look, named, no_real, pick, proof, safe, shoot, view, words
from .board import drawing
from .clip import AMBER, FPS, GREEN, GREY, H, INK, NAVY, RED, TEAL, W, WHITE, face, put

HOLD = 1.5              # s the picture stops at the first event
CARD, LONGEST = 4., 16. # s of end card: at least, and at most
READ = 6.5              # words a second, for somebody who has just seen what the card is about
LAST = 1.               # s of the last picture before the card
RING = 2.5              # s of the run that a ring stays


class Take(dict):
    """take.json with the model and the positions. A take that is not the run of its record is refused here as well."""
    look = None             # the model for the eye, for a hand whose printed parts are drawn (film/look.py)

    def __init__(self, folder):
        folder = Path(folder)
        if not (folder / "take.json").exists():
            raise SystemExit(f"No take in {folder}. Make it first: python -m film shoot")
        super().__init__(json.loads((folder / "take.json").read_text()))
        r = records.check(self["record"])
        if r["source"] != "sim" or "values" not in self.get("compared", ()) or r["executed"] and self["same_final_state"] is not True or self["mujoco"] != MUJOCO or mj.__version__ != MUJOCO:
            raise SystemExit(f"{folder} is not a replay that was compared with its whole record and has its final state. Make it again: python -m film shoot")
        z = self.load(folder)
        self.look = look.of(self.m, r["hand"])
        self["touches"] = []
        name = lambda k: self.m.geom(int(k)).name if k >= 0 else ""
        self["touches"] = [(row[0], name(row[1]), name(row[2]), row[3:].tolist()) for row in z["touches"]]
        self.moments = words.moments(self) if r["executed"] else []
        self.steps = words.steps(self) if r["executed"] else []
        self.first = next((z for z in self.moments if z["bad"]), None) or next((z for z in self.moments if z["caught"]), None)          # what fell and was caught fails no run, and a viewer sees it
        for z in self.moments:
            z["at"] = [self.place(z["t"], x) for x in z["at"]]
            z["part"] = next((b for t, _, b, _ in self["touches"] if z["missed"] and b in words.unseen(r) and abs(t - z["t"]) < .03), "")
        self.marked = [z for z in self.moments if (z["bad"] or z["caught"]) and z["at"]]

    def load(self, folder):
        """The model and the positions, if the files are those that the replay left. -> all that is in take.npz"""
        for name, digest in self["files"].items():
            if shoot.sha(folder / name) != digest:
                raise SystemExit(f"{folder / name} was changed")
        self.m = mj.MjModel.from_binary_path(str(folder / "model.mjb"))
        self.m.vis.global_.offwidth, self.m.vis.global_.offheight, self.m.vis.quality.offsamples = W, H, 4
        self.m.vis.quality.shadowsize, self.m.vis.map.shadowclip = 8192, 4.5 / self.m.stat.extent       # sharp shadows, for the eye only
        look.unseen(self.m)
        self.v, z = mj.MjData(self.m), np.load(folder / "take.npz")
        self.t, self.q, self.end, self.shown = z["t"], z["q"], float(z["t"][-1]), -1
        return z

    def place(self, t, what):
        """-> (point, whose) of a place, of the article, or of a hand: there it is the point between the fingertips"""
        v = self.at(t)
        if what == "article":
            return np.mean([v.geom_xpos[self.m.geom(n).id] for n in self["about"]["article"]], axis=0).tolist(), what
        return (v.site(what + "tcp").xpos.tolist(), what) if isinstance(what, str) else (list(what), "")

    @property
    def grip(self):
        return next((t for name, t in self["about"]["phases"] if name == "Grip"), 0.)

    def at(self, t):
        """Positions of the last tick at or before t, ready to draw."""
        k = max(0, int(np.searchsorted(self.t, t + 1e-6, side="right")) - 1)
        if k != self.shown:
            self.shown, self.v.qpos[:] = k, self.q[k]
            mj.mj_kinematics(self.m, self.v)
            mj.mj_comPos(self.m, self.v)
            mj.mj_camlight(self.m, self.v)
            mj.mj_tendon(self.m, self.v)
        return self.v

    def step(self, t):
        """What the robot is trying at this time, in words."""
        return next((text for at, text in reversed(self.steps) if at <= t + 1e-6), "")


def tone(z):
    """The colour of what happened: red for what fails a run (and for the events of the mock arm, which don't say), amber for what fails none and is no part of the plan, else teal."""
    return RED if z.get("bad", True) else AMBER if z.get("caught") else TEAL


def ring(scene, center):
    """The goal, drawn into the picture only: a green ring of 90 mm on the table."""
    n = 28
    for k in range(n):
        a, b = 2 * np.pi * k / n, 2 * np.pi * (k + .7) / n
        g = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array([.1, .85, .45, 1.], dtype=np.float32))
        mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, .0022, center + .045 * np.array([np.cos(a), np.sin(a), .06]), center + .045 * np.array([np.cos(b), np.sin(b), .06]))
        g.emission = .5
        scene.ngeom += 1


def tint(scene, geom):
    """The part that the robot had not seen turns reddish while the ring is there. In the picture only."""
    for g in scene.geoms[:scene.ngeom]:
        if g.objtype == mj.mjtObj.mjOBJ_GEOM and g.objid == geom:
            g.matid, g.rgba = -1, (*(.45 * g.rgba[:3] + .55 * np.array(ImageColor.getrgb(RED)) / 255.), 1.)


def bare():
    """Draw things only: MuJoCo also draws its measuring points (sites), for example a small grey ball between the fingers."""
    out = mj.MjvOption()
    out.sitegroup[:] = 0
    return out


class Eye:
    """One camera on one take, with a ring on the table where the object has to go. cuts: (from, to, another camera), see cuts()"""

    def __init__(self, take, cam, width, height, cuts=()):
        self.take, self.cam, self.size, self.cuts = take, cam, (width, height), cuts
        self.look = take.look
        self.r, self.bare, self.seen = mj.Renderer(self.look.m if self.look else take.m, height=height, width=width), bare(), {}
        about = take["about"]
        self.ring = None if about["furniture"] else np.array(about["goal"])

    def camera(self, t):
        return next((cam for a, b, cam in self.cuts if a <= t < b), self.cam)

    def spots(self, z, cam):
        """The places of an event that this camera shows."""
        if (id(z), id(cam)) not in self.seen:
            self.seen[id(z), id(cam)] = [x for x in z["at"] if view.shows(self.take, z["t"], [x], cam, self.size)]
        return self.seen[id(z), id(cam)]

    def now(self, t):
        """The event on show: the newest of the last RING seconds whose place this picture shows."""
        return next((z for z in reversed(self.take.marked) if 0 <= t + 1e-6 - z["t"] < RING and self.spots(z, self.camera(t))), None)

    def picture(self, t, event=None, long=RING):
        """The picture at a time of the run, with red rings where this event happened, for ``long`` seconds. No ring where the place cannot be
        seen: it would lie around something else."""
        cam = self.camera(t)
        now = min(t, self.take.end)
        v = self.take.at(now)
        self.r.update_scene(self.look.at(v) if self.look else v, camera=cam, scene_option=self.bare)
        self.dress(self.r.scene)
        on = event and 0 <= t + 1e-6 - event["t"] < long
        if on and event.get("part"):                # a cabinet that fills half the picture looks like a wall
            part = self.take.m.geom(event["part"]).id
            tint(self.r.scene, self.look.id[part] if self.look else part)
        out = Image.fromarray(self.r.render())
        if on:
            for point, _ in self.spots(event, cam):
                self.mark(out, view.project(point, cam, *self.size), f"{event['missed']} the robot had not seen" if event["missed"] and self.size[0] > W // 3 else "", tone(event))
        return out

    def dress(self, scene):
        """What is drawn into the picture only."""
        if self.ring is not None:
            ring(scene, self.ring)

    def mark(self, picture, spot, label="", color=RED):
        draw, (x, y), r = ImageDraw.Draw(picture), spot, round(.055 * self.size[1])
        for k, shade in ((5, INK), (0, color)):
            draw.ellipse((x - r - k, y - r - k, x + r + k, y + r + k), outline=shade, width=6 + k // 2)
        if label:
            wide, (w, h) = draw.textlength(label, font=face(28, True)) + 28, self.size
            middle = min(max(8, x - wide / 2), w - wide - 8)
            places = (x + r + 14, y - 19), (x - r - 14 - wide, y - 19), (middle, max(STEPS, y + r + 14)), (middle, y - r - 14 - 39)
            pill(draw, *next(((a, b) for a, b in places if 8 <= a <= w - wide - 8 and STEPS <= b <= h - PLACE), places[2]), label, 28, color)

    def close(self):
        self.r.close()


def cuts(take, cam, size):
    """The other camera, for the first thing that went wrong and for every contact with a part the camera missed, where ``cam`` does not
    show the place. -> [(from, to, camera)] in seconds of the run"""
    out = []
    for z in take.marked:
        if (z is take.first or z["missed"]) and not view.shows(take, z["t"], z["at"], cam, size) and (got := view.other(take, z["t"], z["at"], size)):
            out.append((z["t"] - view.BEFORE, z["t"] + view.AFTER, got[0]))
    return out


def told_cuts(takes_cuts):
    """For the note of a clip: when another camera was on, and where it stood."""
    return [dict(from_s=round(a, 2), to_s=round(b, 2), azimuth=c.azimuth, elevation=c.elevation, distance=round(c.distance, 3)) for a, b, c in takes_cuts]


def shown(eyes, take, t):
    """One event at a time: the one that gets the rings and the sentence under the picture. The first that went wrong, once it has happened, when no
    picture shows a newer one. eyes: the large picture first"""
    return next((z for z in (eye.now(t) for eye in eyes) if z), take.first if take.first and t >= take.first["t"] - 1e-6 else None)


STEPS, PLACE = 72, 104  # px at the top of a picture for the name of the step, and at its bottom for the words about the camera and a label above them


def elsewhere(draw, eye, t, x=20):
    """Says that the picture jumped to another camera, in its lower left corner, where no ring is hidden by the words."""
    if eye.camera(t) is not eye.cam:
        pill(draw, x, 128 + eye.size[1] - 58, "Another camera, to show this place", 28, INK, AMBER)


def speed_text(speed):
    return "real time" if speed == 1 else f"{speed:g}x real time"


def pill(draw, x, y, text, size, fill, color=INK, pad=14):
    wide = draw.textlength(text, font=face(size, True))
    draw.rounded_rectangle((x, y, x + wide + 2 * pad, y + round(1.38 * size)), radius=10, fill=fill)
    draw.text((x + pad, y + round(.1 * size)), text, font=face(size, True), fill=color)
    return x + wide + 2 * pad


def header(draw, title, second, right, below="", also=(), says="SIMULATED"):
    """The two lines on top of every frame. says: what it is, also: more words like that"""
    x = pill(draw, 24, 16, says, 38, AMBER)
    for word in also:
        x = pill(draw, x + 12, 16, word, 38, AMBER)
    wide = draw.textlength(right, font=face(36, True))
    put(draw, x + 26, 18, title, 40, bold=True, width=W - x - 26 - wide - 60)
    draw.text((W - 24, 20), right, font=face(36, True), fill=TEAL, anchor="ra")
    wide = draw.textlength(below, font=face(30)) if below else 0
    try:
        put(draw, 24, 82, second, 30, GREY, width=W - 72 - wide)
    except ValueError:                              # many switches: two lines of the smallest letters, and where those of plant/candidate8.py don't go into them, how many more there are
        put(draw, 24, 68, few_names(draw, second, W - 72 - wide), clip.LEAST, GREY, width=W - 72 - wide, most=2, step=1.1)
    if below:
        draw.text((W - 24, 82), below, font=face(30), fill=GREY, anchor="ra")


def few_names(draw, text, width):
    """The second line of a header, with as many names of switches as go into two lines of the smallest letters. What stands behind them stays."""
    who, _, rest = text.partition(" + ")
    parts = rest.split(", ")
    n = next((k for k, x in enumerate(parts) if x not in words.STEPS), len(parts))
    for k in range(n, 0, -1):
        some = f"{who} + {', '.join(parts[:k])}" + f" and {n - k} more" * (k < n) + "".join(f", {x}" for x in parts[n:])
        try:
            clip.lines(draw, some, clip.LEAST, width, most=2)
            return some
        except ValueError:
            pass
    return text


def verdict_words(r):
    return ("DELIVERED", GREEN) if r["delivered_with_touch"] else ("FAILED", RED)


def sign(draw, x, y, r, good):
    """A tick or a cross in a disc, so that the verdict does not hang on colour alone."""
    draw.ellipse((x - r, y - r, x + r, y + r), fill=GREEN if good else RED, outline=INK, width=max(2, r // 12))
    w = max(4, round(.2 * r))
    if good:
        draw.line([(x - .45 * r, y + .02 * r), (x - .1 * r, y + .38 * r), (x + .5 * r, y - .36 * r)], fill=INK, width=w, joint="curve")
    else:
        for s in (-1, 1):
            draw.line([(x - .38 * r, y - .38 * r * s), (x + .38 * r, y + .38 * r * s)], fill=INK, width=w)


class Clock:
    """Clip time against run time: the speed, and one stop at the first event."""

    def __init__(self, end, speed, stop=None):
        self.end, self.speed, self.stop = end, speed, stop if stop is not None and stop < end else None

    def __iter__(self):
        """(time of the run, is the picture standing still)"""
        n, held = 0, self.stop is None
        while (t := n / FPS * self.speed) <= self.end + 1e-9:
            if not held and t >= self.stop:
                held = True
                for _ in range(round(HOLD * FPS)):
                    yield t, True
            yield t, False
            n += 1
        yield self.end, False


def bar(draw, takes_t, end, first, y, x0=24, x1=W - 24, phases=()):
    """The run as a line, with the phases and the first event."""
    at = lambda t: x0 + (x1 - x0) * min(1., t / max(end, 1e-6))
    draw.rounded_rectangle((x0, y, x1, y + 14), radius=7, fill="#2c4656")
    draw.rounded_rectangle((x0, y, max(x0 + 8, at(takes_t)), y + 14), radius=7, fill=TEAL)
    for _, t in phases:
        draw.line((at(t), y - 3, at(t), y + 17), fill=NAVY, width=3)
    if first and takes_t >= first["t"] - 1e-6:
        x = at(first["t"])
        draw.polygon([(x, y - 14), (x + 21, y + 7), (x, y + 28), (x - 21, y + 7)], fill=tone(first), outline=INK)


def card(picture, rows, good, gap=24, most=5, top=262, whole=False):
    """End card over the last picture. rows: (text, size, colour, bold). most: lines that one of them may take. top: px, where the first one begins. whole: the smallest letters go over the whole width, below the sign"""
    dark = Image.blend(picture, Image.new("RGB", picture.size, INK), .84)
    dark.paste(picture.crop((0, 0, W, 128)), (0, 0))
    draw = ImageDraw.Draw(dark)
    draw.rectangle((1291, 128, W, H), fill=INK)
    draw.rectangle((0, 951, W, H), fill=INK)
    sign(draw, 210, top + 68, 92, good)
    y = top
    for text, size, color, bold in rows:
        x, right = (60, 60) if whole and size == clip.LEAST and y > top + 180 else (350, 120)
        y = put(draw, x, y, text, size, color, bold, width=W - x - right, most=most) + gap
    if y > H:
        raise ValueError(f"The end card is {y} px high")
    return dark


def full_card(picture, rows, good):
    """card, with smaller letters below the verdict where there are more words than room, then with less space, and at last with the small ones over the whole width: a run of plant/candidate7.py has seven sentences about what was assumed."""
    for less, gap, top, *whole in [*((n, 24, 262) for n in range(0, 13, 2)), (12, 14, 262), (12, 6, 150), (12, 10, 150, True), (12, 6, 150, True)]:
        try:
            return card(picture, [rows[0], *((text, max(clip.LEAST, size - less), *more) for text, size, *more in rows[1:])], good, gap, top=top, whole=bool(whole))
        except ValueError as why:
            wrong = why
    raise wrong


def fit(draw, x, y, text, size, color, width, low):
    """Bold text that ends above ``low``, in smaller letters where it has to."""
    while size >= clip.LEAST:
        rows, used = clip.lines(draw, text, size, width, True)
        if y + len(rows) * round(used * 1.28) <= low:
            return put(draw, x, y, text, used, color, True, width, len(rows))
        size -= 2
    raise ValueError(f"No room for: {text}")


def who(draw, r, size, width, most, bold=False):
    """The controller and what is added to it: in plain words where they fit, else with the names of the switches, as many as fit. What the robot has to go by stays in plain words."""
    try:
        clip.lines(draw, words.controller(r), size, width, bold, most)
        return words.controller(r)
    except ValueError:
        return fewer(draw, words.controller(r, True), width, most, bold)


def fewer(draw, text, width, lines=3, bold=True):
    """The names of the switches as far as they go into so many lines of the smallest letters, and how many more there are."""
    names = text.split(", ")
    for most in range(len(names), 0, -1):
        some = ", ".join(names[:most]) + f" and {len(names) - most} more" * (most < len(names))
        try:
            clip.lines(draw, some, clip.LEAST, width, bold, lines)
            return some
        except ValueError:
            continue
    raise ValueError(f"No room for: {text}")


def told_who(draw, x, y, r, width):
    """The controller under one half of a pair, in two lines. A robot with more switches than fit there gets three of the smallest letters, which take 12 px more, and says how many more there are where those
    don't hold them all. -> y below it"""
    text = who(draw, r, 34, width, 3, True)
    try:
        return put(draw, x, y, text, 34, bold=True, width=width, most=2)
    except ValueError:
        return put(draw, x, y, fewer(draw, text, width), clip.LEAST, bold=True, width=width, most=3)


def told_added(draw, r):
    """The line under a grid: what was added to the controller, in plain words. Where not all of them fit, the first ones and how many more there are."""
    for most in range(len(words.switches(r["options"])), 0, -1):
        text = words.added(r, most)
        try:
            clip.lines(draw, text + ".", 28, W - 48, False, 1)
            return text
        except ValueError:
            pass
    return ""


# --- one run -----------------------------------------------------------------------------------
CLOSE, WIDE = (1290, 822), (590, 442)
LOW = 958               # px: no word beside the picture stands lower, because the mark on the line of the run begins at 962


def side(draw, r, shown):
    """The column beside the picture. It ends above LOW, where the line of the run and its mark begin: with many switches it names fewer of them, so that there is always room for what went wrong. -> y below it"""
    x, wide, n = 1314, WIDE[0] - 8, len(words.switches(r["options"]))
    many, most = n > 3, 3 + (n > 3) + (n > 19)           # plant/candidate6.py has 19, plant/candidate7.py 24 and plant/candidate8.py 26, whose newest names stand last

    def written(d, rows, shown):
        y = put(d, x, 128 + WIDE[1] + 14, "Controller", 26, TEAL, True)
        y = put(d, x, y, who(d, r, 26 if many else 30, wide, rows), 26 if many else 30, width=wide, most=rows) + 10 - 6 * many
        y = put(d, x, y, "What is off, unknown to the robot", 26, TEAL, True)
        y = put(d, x, y, words.errors(r["condition"]).split(": ", 1)[-1], 26 if many else 28, width=wide, most=5) + 10 - 4 * many
        if shown:
            y = put(d, x, y, "What went wrong" if shown[0]["bad"] else "What happened", 26, tone(shown[0]), True)
            for z in shown[:max(1, (LOW - y) // 33)]:
                y = put(d, x, y, f"{z['t']:.1f} s: {z['short']}", 26, width=wide)
        return y
    sheet = ImageDraw.Draw(Image.new("RGB", (W, H)))
    rows = next((k for k in range(most, 1, -1) if written(sheet, k, [dict(t=0., short="hit it", bad=True)]) <= LOW), 2)
    return written(draw, rows, shown)


def ran(refs):
    """What the runs of a clip are called. Nobody has scored a run whose card says "not scored yet"."""
    return "recorded" if any(ref.get("unscored") for ref in refs) else "scored"


def owes(records, refs):
    """For the note beside a film: what its cards have to say about a hand that nobody has built, about what the simulation of the robot as drawn leaves out, and about a count of the development set, if they show
    one. film/check.py asks for all three."""
    said = dict(unbuilt=[words.unbuilt(r) for r in records], left_out=[words.left_out(r) for r in records], developed=[words.developed(r, ref) for r, ref in zip(records, refs)])
    return {k: next(filter(None, x)) for k, x in said.items() if any(x)}


def last_card(take, ref):
    """Rows of the end card: verdict, what went wrong, the cause in the record, the count, where the run comes from. With a checked claim the count stands on the next card, see counted, and what the robot as drawn owes the viewer on a second card, see about."""
    r, label = take["record"], ref.get("label", "")
    word, color = verdict_words(r)
    how = f"A replay in MuJoCo {MUJOCO} that ends in the same state as the {ran([ref])} run." if r["executed"] else "The planner refused, so this is a still picture of the start."
    rows = [(word, 96, color, True), (words.reason(r, take.moments), 44, WHITE, False)] + [(words.cause(r) + "." + words.often(ref), 40, AMBER, True)] * (r["cause"] != "none")
    more = [words.given(r), words.ruled(r, ref), words.developed(r, ref), words.beyond(ref), *(() if ref.get("verified") or words.designed(r) else (*words.assumed(r), words.sensor(r))), *(() if words.designed(r) else (words.drawn(r), words.unbuilt(r)))]
    return rows + [(words.told(ref, r["condition"]) + ".", 40, WHITE, True)] * (not ref.get("verified")) + [(x + ".", 32, WHITE, False) for x in more if x] + [(words.source(take, "" if ref["count"][1] else label) + f". {how} Not a real robot.", 28, GREY, False)]


def counted(take, ref):
    """The second card of one run, where a claim was checked: the count of the set that the programs were developed on, small, and below it the checked count with its limits. -> what film/pairs.py asks for"""
    r = take["record"]
    heads = [(words.told(ref, r["condition"]) + ".", 32, GREY)] + [(words.tuned([take]) + ".", 32, GREY)] * bool(words.tuned([take]))
    return heads, ref["verified"], [x + "." for x in words.assumed(r)]


def about(r):
    """The second card of the robot as drawn: what the film shows of it, what its simulation leaves out, and what its controller takes for true. No count of it stands anywhere without these."""
    return [words.unbuilt(r), *re.split(r"\. (?=The wrists)", words.drawn(r)), words.sensor(r), words.left_out(r), *words.assumed(r)]


def page(last, title, texts):
    """A card of sentences, one below the other, over the whole width and in letters as large as they can be."""
    dark = Image.new("RGB", (W, H), INK)
    dark.paste(last.crop((0, 0, W, 128)), (0, 0))
    pen = ImageDraw.Draw(dark)

    def written(d, size, gap):
        y = put(d, 90, 170, title, 52, AMBER, True, width=W - 180) + gap
        for text in texts:
            d.ellipse((92, y + .45 * size, 104, y + .45 * size + 12), fill=TEAL)
            y = put(d, 130, y, text + ".", size, WHITE, width=W - 220, most=4) + gap
        return y
    size = next((n for n in range(40, clip.LEAST - 1, -2) if written(ImageDraw.Draw(dark.copy()), n, 16) <= H - 30), None)
    if size is None:
        raise ValueError("The card about the robot has more words than room")
    written(pen, size, 16)
    return dark


def single(take, ref, out, speed=1., watch=None, stills=None):
    label = ref.get("label", "")
    cams = [view.choose([take], CLOSE[0] / CLOSE[1]), view.choose([take], WIDE[0] / WIDE[1], wide=True, least=2.)]
    away = cuts(take, cams[0][0], CLOSE)
    eyes = [Eye(take, cam, *size, more) for (cam, _, _), size, more in zip(cams, (CLOSE, WIDE), (away, ()))]
    r, first = take["record"], take.first
    end = take.end if r["executed"] else 3.
    title, second = words.TASKS[r["request"]["task"]], f"{words.room(r).capitalize()}, {r['controller']} controller, {words.errors(r['condition'], True)}" + f", {label}" * bool(label)

    def frame(t, still):
        picture, draw = clip.canvas()
        so_far, event = [z for z in take.moments if z["t"] <= t + 1e-6], shown(eyes, take, t)
        for eye, at in zip(eyes, ((0, 128), (1314, 128))):
            picture.paste(eye.picture(t, event), at)
        if r["executed"]:
            header(draw, title, second, "picture stopped" if still else speed_text(speed), f"{t:.1f} s of {end:.1f} s")
            bar(draw, t, end, first, 976, phases=take["about"]["phases"])
        else:
            header(draw, title, second, "still picture")
        side(draw, r, [z for z in so_far if z["bad"] or z.get("caught")])
        for n, text in enumerate(reversed(words.robot(r))):             # on the picture that shows the whole robot
            pill(draw, 1324, 530 - 40 * n, text, clip.lines(draw, text, 26, WIDE[0] - 48, True, 1)[1], INK, WHITE)
        elsewhere(draw, eyes[0], t)
        pill(draw, 20, 146, f"Step: {take.step(t)}" if r["executed"] else "The robot does not move", 34, INK, WHITE)
        z = event or (so_far[-1] if so_far else None)
        if z:
            put(draw, 24, 1010, f"{z['t']:.1f} s: {z['text']}", 40, tone(z), True, width=W - 48)
        elif not r["executed"]:
            put(draw, 24, 1010, f"{words.reason(r, [])} {words.cause(r)}.", 40, RED, True, width=W - 48)
        else:
            put(draw, 24, 1012, words.asked(r), 32, GREY, width=W - 48)
        return picture

    from . import pairs
    rows, more = last_card(take, ref), dict(sensor=words.sensor(r), **owes([r], [ref]))
    if ref.get("verified"):
        result = counted(take, ref)
        more = dict(second=lambda p: pairs.result(p, *result), second_s=reading(pairs.says(*result), RESULT_S), card_says=[x[0] for x in rows] + pairs.says(*result), **owes([r], [ref]))
    elif words.designed(r):
        more.update(second=lambda p: page(p, ROBOT, about(r)), second_s=reading(about(r), RESULT_S), card_says=[x[0] for x in rows] + [ROBOT, *about(r)])
    clock = Clock(end, speed, first and first["t"])
    try:
        return roll(out, clock, frame, lambda p: full_card(p, rows, r["delivered_with_touch"]), watch, stills, event=first and first["t"], card_s=reading([x[0] for x in rows[:-1]]),
                    cameras=[dict(azimuth=c.azimuth, elevation=c.elevation, distance=round(c.distance, 3), seen=round(s, 3), tried=n) for c, s, n in cams], other_camera=told_cuts(away), **more)
    finally:
        for eye in eyes:
            eye.close()


ROBOT = "The robot in this film: as drawn, and simulated only"


def reading(texts, most=LONGEST):
    """How long an end card stays, by its words"""
    return round(min(most, max(CARD, len(" ".join(texts).split()) / READ)), 1)


def roll(out, clock, frame, ending, watch, stills=None, event=None, card_s=CARD, last_s=LAST, second=None, second_s=None, **more):
    """Frames, last picture, end card, and after it a second one if there is one, for second_s seconds. With ``stills`` (seconds of the clip) only those pictures are drawn, as PNG files. last_s: how long the last picture stays before the card"""
    times, second_s = list(clock), second_s or 0.
    event_at = next((n / FPS for n, (t, _) in enumerate(times) if event is not None and t >= event - 1e-6), None)
    if stills is not None:
        names = []
        for s in stills:
            n = round(s * FPS)
            picture = frame(*times[min(n, len(times) - 1)])
            if n >= len(times) + last_s * FPS:
                picture = second(picture) if second and n >= len(times) + (last_s + card_s) * FPS else ending(picture)
            names.append(safe(SIM / "stills" / f"{Path(out).stem}-try-{s:06.2f}.png"))
            names[-1].parent.mkdir(parents=True, exist_ok=True)
            picture.save(names[-1])
            if watch:
                watch.look()
        return names, dict(event_at=event_at, seconds=len(times) / FPS + last_s + card_s + second_s * bool(second), **more)
    with clip.Writer(out, watch=watch) as film:
        for t, still in times:
            picture = frame(t, still)
            film.put(picture)
        film.put(picture, round(last_s * FPS))
        at = film.t
        film.put(ending(picture), round(card_s * FPS))
        if second:
            film.put(second(picture), round(second_s * FPS))
    return film, dict(event_at=[] if event_at is None else [round(event_at, 2)], card_at=round(at, 2), **more)


# --- two runs of one request ---------------------------------------------------------------------
HALF = (948, 640)
TOGETHER = .1           # s: when both runs go wrong this close together, the picture stops at the later one, with both marked


def pair(takes, refs, out, speed=1., watch=None, stills=None):
    a, b = (z["record"] for z in takes)
    if any(a["request"][k] != b["request"][k] for k in records.IDENTITY) or a["condition"] != b["condition"]:
        raise SystemExit("A pair shows two runs of the same request under the same errors")
    cam, seen, tried = view.choose(takes, HALF[0] / HALF[1])
    away = [z for take in takes for z in cuts(take, cam, HALF)]         # both halves look from the same place at any time
    eyes = [Eye(z, cam, *HALF, away) for z in takes]
    end = max(z.end if z["record"]["executed"] else 3. for z in takes)
    firsts = [z.first["t"] for z in takes if z.first]
    stop = max((t for t in firsts if t - min(firsts) <= TOGETHER), default=None)
    title = words.TASKS[a["request"]["task"]]
    injected = words.injected(a["condition"])
    second = f"{words.room(a).capitalize()}, the same request twice" + (f" with the same {words.errors(a['condition'], True)}" if injected else ", no errors injected")

    def frame(t, still):
        picture, draw = clip.canvas()
        header(draw, title, second, "picture stopped" if still else speed_text(speed), f"{t:4.1f} s")
        for n, (take, ref, eye) in enumerate(zip(takes, refs, eyes)):
            x, r, first, event = n * (W - HALF[0]), take["record"], take.first, shown([eye], take, t)
            picture.paste(eye.picture(t, event), (x, 128))
            elsewhere(draw, eye, t, x + 20)
            step = "The robot does not move" if not r["executed"] else f"Step: {take.step(t)}"
            pill(draw, x + 20, 146, step, clip.lines(draw, step, 30, HALF[0] - 68, True, 1)[1], INK, WHITE)
            y = told_who(draw, x + 20, 128 + HALF[1] + 14, r, HALF[0] - 40)
            y = put(draw, x + 20, y, ref.get("label") or "not labelled", 28, GREY, width=HALF[0] - 40)
            bar(draw, min(t, take.end), max(take.end, 1e-3), first, y + 14, x + 20, x + HALF[0] - 20, take["about"]["phases"])
            over = t >= take.end - 1e-6
            if over:
                word, color = verdict_words(r)
                sign(draw, x + 60, y + 86, 32, r["delivered_with_touch"])
                draw.text((x + 110, y + 60), word, font=face(44, True), fill=color)
            z = event or next((z for z in reversed(take.moments) if z["t"] <= t + 1e-6), None)          # a touch that is meant is no event, but clip 3 is about it
            if z and (z["bad"] or z.get("caught") or not over):
                fit(draw, x + (420 if over else 20), y + 44, f"{z['t']:.1f} s: {z['text']}", 32, tone(z), HALF[0] - (440 if over else 40), H - 46)
        put(draw, 20, H - 44, "The robot is not told: " + ", ".join(injected) if injected else "Nothing is off that the robot is not told.", 28, GREY, width=W - 40)
        return picture

    said = [x for take, ref in zip(takes, refs) for r in [take["record"]] for x in (words.controller(r), words.reason(r, take.moments), words.cause(r), words.told(ref, r["condition"]))]

    def ending(last):
        dark = Image.blend(last, Image.new("RGB", last.size, INK), .82)
        dark.paste(last.crop((0, 0, W, 128)), (0, 0))
        draw = ImageDraw.Draw(dark)
        draw.rectangle((0, 129 + HALF[1], W, H), fill=INK)

        owed = [[x for x in (words.ruled(r, ref), words.developed(r, ref), *words.assumed(r), words.sensor(r), words.drawn(r), words.unbuilt(r)) if x] for take, ref in zip(takes, refs) for r in [take["record"]]]

        def column(draw, n, less, small=True, brief=False):
            """One run, with letters that are ``less`` px smaller. small: with the sentences that it owes. brief: with as many names of switches as two lines hold, and 2 with less space between. -> the y below it"""
            gap = 6 if brief == 2 else 14
            take, ref = takes[n], refs[n]
            x, r = n * (W - HALF[0]) + 40, take["record"]
            word, color = verdict_words(r)
            sign(draw, x + 56, 234, 56, r["delivered_with_touch"])
            y = put(draw, x + 140, 196, word, 66, color, True)
            name = who(draw, r, 34 - less, 860, 3, True)
            name = name if name == words.controller(r) else words.controller(r, True)
            name = fewer(draw, name, 860, 2) if brief else name
            y = put(draw, x, y + 20 + gap, name, 34 - less, bold=True, width=860, most=max(3, len(clip.lines(draw, name, clip.LEAST, 860, True)[0]))) + gap        # the 19 steps of round 6 need a fourth line, and all of round 7 a fifth
            y = put(draw, x, y, words.reason(r, take.moments), 36 - less, width=860, most=7) + gap
            if r["cause"] != "none":
                y = put(draw, x, y, words.cause(r) + ".", 34 - less, AMBER, True, width=860, most=3) + gap
            y = put(draw, x, y, words.told(ref, r["condition"]) + ".", 34 - less, WHITE, True, width=860, most=3) + gap
            for more in owed[n] * small:
                y = put(draw, x, y, more + ".", 28 - less // 2, WHITE, width=860, most=3) + 14
            return put(draw, x, y, words.source(take, "" if ref["count"][1] else ref.get("label", "")) + ".", 26, GREY, width=860, most=4)

        def both(draw, less, small, brief=False):
            """The two columns. small: with their sentences, else those stand below over the whole width, each once and with the half that it belongs to. -> the y below everything"""
            y = max(column(draw, n, less, small, brief) for n in (0, 1)) + 14 * (not small)
            for x in dict.fromkeys(owed[0] + owed[1]) if not small else ():
                y = put(draw, 40, y, f"{'' if x in owed[0] and x in owed[1] else 'Left: ' if x in owed[0] else 'Right: '}{x}.", clip.LEAST, WHITE, width=W - 80, most=2)
            return y
        how = next((x for x in ((k, small, brief) for small, brief in ((True, False), (False, False), (False, True), (False, 2)) for k in range(0, 11, 2)) if both(ImageDraw.Draw(dark.copy()), *x) <= H - 74), None)
        if how is None:
            raise ValueError("The end card has more words than room")
        both(draw, *how)
        put(draw, 40, H - 60, f"Replays in MuJoCo {MUJOCO} that end in the same states as the {ran(refs)} runs. Not a real robot.", 28, GREY)
        return dark
    try:
        return roll(out, Clock(end, speed, stop), frame, ending, watch, stills, event=stop, card_s=reading(said),
                    cameras=[dict(azimuth=cam.azimuth, elevation=cam.elevation, distance=round(cam.distance, 3), seen=round(seen, 3), tried=tried)], other_camera=told_cuts(away), sensor=next(filter(None, (words.sensor(z["record"]) for z in takes)), ""), **owes([a, b], refs))
    finally:
        for eye in eyes:
            eye.close()


# --- many runs at once -----------------------------------------------------------------------------
def shape(n):
    """Columns and rows of a grid."""
    cols = next(c for c in range(1, 9) if c * max(1, round(.6 * c)) >= n)
    return cols, -(-n // cols)


def heading(r, label):
    """The second line over a grid. What the controller is told stands there in every grid. The steps that a label calls "four added steps" are said in words below the pictures."""
    short = words.errors(r["condition"], True)
    return f"{words.controller(r, label=label)}, {short}" if label and words.added(r) else f"{words.controller(r, True)}, {short}" + f", {label}" * bool(label)


class Tile:
    """One run in a small picture. It is drawn on its own and kept in memory as JPEG pictures, so that many runs can go at once."""

    def __init__(self, take, cam, size, times, speed, watch=None, keep=None):
        """times: of the film's pictures, in seconds of the run. keep: numbers of the pictures that are needed, for stills; None for all"""
        self.take, self.speed, self.size, self.pictures = take, speed, size, []
        self.stop, eye = take.end if take["record"]["executed"] else 0., Eye(take, cam, *size)
        for n, t in enumerate(times):
            if t > self.stop + speed / FPS and self.pictures and self.pictures[-1] is not None:
                break                               # it stands still from here on
            if keep is not None and n not in keep and n < self.stop / speed * FPS - 1:
                self.pictures.append(None)
                continue
            image = eye.picture(t, take.first, 1.5 * speed)       # the one that the tile names
            data = io.BytesIO()
            image.save(data, "JPEG", quality=93, subsampling=0)
            self.pictures.append(data.getvalue())
            if watch:
                watch.look()
        eye.close()

    def at(self, t):
        """-> (the picture with its verdict or the first thing that went wrong, colour, is it over)"""
        image, r, first = Image.open(io.BytesIO(self.pictures[min(round(t / self.speed * FPS), len(self.pictures) - 1)])), self.take["record"], self.take.first
        good = r["delivered_with_touch"]
        if t >= self.stop - 1e-6:
            strip(ImageDraw.Draw(image), self.size, good, "" if good else words.short(r, self.take.moments))
            return image, GREEN if good else RED, True
        if first and t >= first["t"]:
            put_low(ImageDraw.Draw(image), self.size, first["short"], tone(first))
            return image, AMBER, False
        return image, WHITE, False


def grid(takes, refs, out, speed=1., watch=None, stills=None):
    """All start together. With the counts of a checked claim the film ends with a card of its own (film/pairs.py), else with lines below the last picture."""
    if len({(z["record"]["controller"], json.dumps(z["record"]["options"], sort_keys=True), z["record"]["condition"]["name"]) for z in takes}) != 1:
        raise SystemExit("A grid shows one controller under one set of errors")
    cols, rows = shape(len(takes))
    old = words.OLD.get(refs[0].get("rule"), "")
    done, of = refs[0].get("whole", (0, 0))
    verified = refs[0].get("verified")
    r0, owed = takes[0]["record"], owes([z["record"] for z in takes], refs)
    rooms = refs[0].get("rooms") or {}
    more = [] if verified else [x for x in (old, f"Of all {of} requests of this list {done} were delivered, {refs[0].get('aside')}" * bool(of), f"Of the {of} it delivered{words.apart(rooms.get('whole'))[1:]}" * bool(of and rooms.get("whole")), owed.get("developed"), *words.assumed(r0), words.sensor(r0), words.drawn(r0), owed.get("unbuilt")) if x]
    top, foot, name = 128, 134 + 34 * len(more), 42
    wide, high = W // cols, (H - top - foot) // rows
    size = (wide - 8) // 2 * 2, (high - name - 8) // 2 * 2
    end, cams, tiles = max([3., *(z.end for z in takes if z["record"]["executed"])]), [], []
    clock = Clock(end, speed)
    times = [t for t, _ in clock]
    keep = None if stills is None else {min(round(s * FPS), len(times) - 1) for s in stills}
    for take in takes:
        cam, seen, tried = view.choose([take], size[0] / size[1], low=.2)       # most of the verdict's strip
        cams.append(dict(azimuth=cam.azimuth, elevation=cam.elevation, distance=round(cam.distance, 3), seen=round(seen, 3), tried=tried))
        tiles.append(Tile(take, cam, size, times, speed, watch, keep))
    label = refs[0].get("label", "")
    kinds = {z["record"]["request"]["familiar"] for z in takes}
    where = "familiar rooms" if kinds == {True} else "unfamiliar rooms" if kinds == {False} else "familiar and unfamiliar rooms"
    good = sum(z["record"]["delivered_with_touch"] for z in takes)
    title = f"{len(takes)} household tasks at once, {where}"
    added, second = told_added(clip.canvas()[1], r0), heading(r0, label)

    def frame(t, still):
        picture, draw = clip.canvas()
        header(draw, title, second, speed_text(speed), f"{t:4.1f} s")
        over = [0, 0]
        for k, tile in enumerate(tiles):
            x, y, r = k % cols * wide + 4, top + k // cols * high, tile.take["record"]
            text, small = words.NOUNS[r["request"]["task"]], "familiar" if r["request"]["familiar"] else "unfamiliar"
            image, color, done = tile.at(t)
            if done:
                over[not r["delivered_with_touch"]] += 1
            picture.paste(image, (x, y + name))
            draw.rectangle((x - 1, y + name - 1, x + size[0], y + name + size[1]), outline=color if color != WHITE else "#2c4656", width=3)
            draw.text((x + 4, y + 5), text, font=face(28, True), fill=color)
            draw.text((x + size[0] - 4, y + 8), small, font=face(26), fill=GREY, anchor="ra")
        put(draw, 24, H - foot + 6, f"delivered {over[0]}, failed {over[1]}, still running {len(takes) - sum(over)}", 40, bold=True)
        if added:
            put(draw, 24, H - 84, f"{added}.", 28, WHITE, width=W - 48)
        put(draw, 24, H - 48, f"batch {refs[0]['batch']}, commit {takes[0]['commit'][:9]}, MuJoCo {MUJOCO}. The green rings are the goals, drawn into the picture.", 28, GREY)
        return picture

    def ending(last):
        """The marks stay in view: only the lines below the tiles change."""
        if verified:
            from . import pairs
            return pairs.result(last, heads, verified, small)
        draw = ImageDraw.Draw(last)
        draw.rectangle((0, H - foot, W, H), fill=INK)
        done, of = refs[0]["count"]
        text = f"{good} of these {len(takes)} delivered"
        if of != len(takes) and of:
            text += f"; {done} of the first {of} requests{words.apart(rooms.get('count'), True)}"
        put(draw, 24, H - foot + 2, text, 42, bold=True, width=W - 48)
        if line := words.although(takes):
            put(draw, 24, H - 84, line, 28, GREY, width=W - 48)
        for k, line in enumerate(more):
            put(draw, 24, H - 84 - 34 * (len(more) - k), f"{line}.", 28, WHITE, width=W - 48)
        put(draw, 24, H - 48, f"Every request is shown, failures too. The replays end in the same states as the {ran(refs)} runs. Not a real robot.", 30, GREY, width=W - 48)
        return last
    small = [x + "." for x in (*words.assumed(r0), words.drawn(r0), words.unbuilt(r0), old, f"Every request is shown, failures too. {(words.tuned(takes) + '. ').lstrip('. ')}Replays in MuJoCo {MUJOCO} that end in the same states as the {ran(refs)} runs of batch {refs[0]['batch']}, commit {takes[0]['commit'][:9]}") if x]
    if verified and refs[0]["count"][1] != 2 * len(takes):
        raise SystemExit("The card of a grid with a checked claim speaks of familiar and unfamiliar rooms, and the count is not over both")
    heads, more_ = [(f"{good} of these {len(takes)} delivered", 64, WHITE), (f"{refs[0]['count'][0]} of the first {refs[0]['count'][1]} requests{words.apart(rooms.get('count')) or ', familiar and unfamiliar rooms'}", 40, GREY)], dict(sensor=words.sensor(r0), card_s=reading(more), **owed)
    if verified:
        from . import pairs
        more_ = dict(last_s=3., card_s=reading(pairs.says(heads, verified, small), RESULT_S), card_says=pairs.says(heads, verified, small), **owed)
    return roll(out, clock, frame, ending, watch, stills, cameras=cams, **more_)


RESULT_S = 30.          # s: the longest that a card of many sentences stays, the one with a checked claim or the one about the robot as drawn
STRIP = 74              # px, the verdict of a tile with its reason


def strip(draw, size, good, why):
    """The verdict of a tile along its lower edge, so that the end state stays in view."""
    high = STRIP if why else 44
    y = size[1] - high
    draw.rectangle((0, y, *size), fill=GREEN if good else RED)
    draw.text((50, y + 4), "delivered" if good else "failed", font=face(30, True), fill=INK)
    sign(draw, 26, y + 22, 17, good)
    if why:
        put(draw, 10, y + 39, why, 28, INK, width=size[0] - 16)


def put_low(draw, size, text, color=RED):
    wide = draw.textlength(text, font=face(26, True))
    draw.rectangle((0, size[1] - 38, min(size[0], wide + 20), size[1]), fill=INK)
    draw.text((8, size[1] - 36), text, font=face(26, True), fill=color)


# --- command ---------------------------------------------------------------------------------------
KINDS = dict(single=(1, 1), pair=(2, 2), grid=(2, 40), pairs=(4, 12))


def place(name, own, a):
    """Where a film goes. own: the clip of film/shots.json that it shows, or None. No film takes the name of another clip, because film/reel.py finds them by name;
    none calls itself real, because all that is drawn here is simulated; and none is drawn over a finished one unless a.replace says so."""
    plan, out = pick.shots(), SIM / f"{named(name)}.mp4"
    if name != own and name in (*plan["clips"], plan.get("reel", {}).get("name")):
        raise SystemExit(f"{name} is the name of a clip in film/shots.json: choose another --name")
    no_real(name)
    return safe(out) if a.stills else clip.free(out, a.replace)


def main(a):
    a = SimpleNamespace(**dict(dict(name=None, replace=False), **vars(a)))
    if a.clip and (kind := pick.shots()["clips"].get(a.clip, {}).get("kind")) in ("arm", "design"):
        from . import design, mock
        return dict(arm=mock, design=design)[kind].main(a)
    want = dict(draw=None, grid="grid", pair="pair")[a.do]
    if a.clip and a.run or not (a.clip or a.run):
        raise SystemExit("Name a clip of film/shots.json, or runs with --run")
    if a.clip:
        z = pick.picked(a.clip)
        pick.fixed()
        name, kind, speed, by = a.name or a.clip, z["kind"], z["speed"], pick.how(z)
        who = pick.shots()["who"]
        rule, often, rooms = pick.rule(*z["results"]), pick.common(pick.shots()["clips"][a.clip]), pick.apart(a.clip, pick.shots())
        refs = [dict(r, **{k: v for k, v in (("rooms", rooms.get(r["who"])),) if v}, label=who[r["who"]].get("label", ""), aside=pick.aside(who[r["who"]], r["condition"]), often=often, rule=rule) for row in z["runs"] for r in row]
        if (path := pick.shots()["clips"][a.clip].get("verified")):         # the counts of the claim that separate agents have checked, beside those of these requests
            verified = claim.read(path, refs[0]["controller"])
            if false := proof.verified(verified, claim.sentences(verified)):
                raise SystemExit("The card would say of the claim what its list does not bear out:\n  " + "\n  ".join(false))
            refs = [dict(r, verified=verified) for r in refs]
        if kind == "grid" and refs[0]["aside"]:             # a limit of the whole count: the card gives both
            whole = pick.count(pick.by_one_rule({"": pick.runs(who[refs[0]["who"]], z["condition"])}, rule)[""], 10**6)
            refs = [dict(r, whole=whole) for r in refs]
    else:
        refs = [dict(r, options=shoot.find(r)[1]["options"], count=[0, 0], label="") for r in map(shoot.parse, a.run)]
        rule = pick.rule(*{r["batch"] for r in refs})
        kind = want or ("single" if len(refs) == 1 else "pair" if len(refs) == 2 else "grid")
        name, speed, by = a.name or "by-hand-" + a.run[0].replace("/", "-"), a.speed, "by hand"
        labels = {who["batch"]: who["label"] for who in pick.shots()["who"].values() if who.get("batch")}
        for r in refs:
            r["rule"] = rule
            try:
                every = pick.by_one_rule({"": pick.runs(r, r["condition"])}, rule)[""]
                r["count"], r["rooms"] = pick.count(every, 10**6), dict(count=pick.by_rooms(every, 10**6))
            except pick.Waits:
                pass
            r["label"] = ", ".join(filter(None, ("picked by hand", labels.get(r["batch"]))))
    least, most = KINDS[kind]
    if want not in (None, kind) or not least <= len(refs) <= most:
        raise SystemExit(f"{name} is a {kind} of {len(refs)} runs")
    takes = [Take(shoot.folder(r)) for r in refs]
    for take, r in zip(takes, refs):
        if r.get("final", take["record"]["hashes"].get("final")) != take["record"]["hashes"].get("final"):
            raise SystemExit(f"The take of request {r['index']} is not the run that was picked")
    if kind != "single" and any(words.designed(z["record"]) for z in takes):
        raise SystemExit("The robot as drawn is filmed one run at a time: only then there is a card for all that its simulation leaves out")
    out, stills = place(name, a.clip, a), [float(x) for x in a.stills.split(",")] if a.stills else None
    for take, r in zip(takes, refs):
        if false := proof.clip(take, r):
            raise SystemExit(f"Request {r['index']}: the clip would say what its record does not bear out, or what film/proof.py has no rule for:\n  " + "\n  ".join(false))
    with drawing(pick.shots()["quiet"]) as watch:
        from . import pairs
        film, more = single(takes[0], refs[0], out, speed, watch, stills) if kind == "single" else dict(pair=pair, grid=grid, pairs=pairs.film)[kind](takes, refs, out, speed, watch, stills)
    board = dict(peak_gpu_c=watch.peak_c, least_free_mib=watch.least_free, waited_s=watch.held)
    if stills:
        return print(*film, json.dumps(dict(more, board=board)), sep="\n")
    more.update({k: refs[0].pop(k) for k in ("verified",) if k in refs[0]})
    runs = [dict({k: v for k, v in r.items() if k != "verified"}, final=t["record"]["hashes"].get("final"), same_final_state=t["same_final_state"], commit=t["commit"], delivered_with_touch=t["record"]["delivered_with_touch"],
                 cause=t["record"]["cause"], first_event=t.first and {k: t.first[k] for k in ("t", "text")}) for r, t in zip(refs, takes)]
    note = film.note(simulated=True, clip=a.clip or name, kind=kind, speed=speed, picked=by, runs=runs, board=board, **more)
    return print(json.dumps({k: note[k] for k in ("file", "seconds", "bytes", "event_at", "card_at", "board")}))
