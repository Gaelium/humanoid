"""Draws clips from takes: one run, two runs side by side, or many at once. Reads only the saved positions; nothing is simulated here.

Every frame says SIMULATED, the task, the room, the controller, the errors and the speed. The first thing that went wrong is marked
where and when it happened, and the picture stops there for a moment. The end card gives verdict, cause and count.
"""
import io
import json
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco as mj
from PIL import Image, ImageDraw
import numpy as np

from rig import record as records

from . import MUJOCO, SIM, clip, pick, shoot, view, words
from .board import drawing
from .clip import AMBER, FPS, GREEN, GREY, H, INK, NAVY, RED, TEAL, W, WHITE, face, put

HOLD = 1.5              # s the picture stops at the first event
CARD = 4.               # s of end card
LAST = 1.               # s of the last picture before the card


class Take(dict):
    """take.json with the model and the positions. A take that is not the run of its record is refused here as well."""

    def __init__(self, folder):
        folder = Path(folder)
        if not (folder / "take.json").exists():
            raise SystemExit(f"No take in {folder}. Make it first: python -m film shoot")
        super().__init__(json.loads((folder / "take.json").read_text()))
        r = records.check(self["record"])
        if r["source"] != "sim" or r["executed"] and self["same_final_state"] is not True or self["mujoco"] != MUJOCO or mj.__version__ != MUJOCO:
            raise SystemExit(f"{folder} is not a replay with the final state of its record")
        for name, digest in self["files"].items():
            if shoot.sha(folder / name) != digest:
                raise SystemExit(f"{folder / name} was changed")
        self.m = mj.MjModel.from_binary_path(str(folder / "model.mjb"))
        self.m.vis.global_.offwidth, self.m.vis.global_.offheight, self.m.vis.quality.offsamples = W, H, 4
        self.m.vis.quality.shadowsize, self.m.vis.map.shadowclip = 8192, 4.5 / self.m.stat.extent       # sharp shadows, for the eye only
        self.v = mj.MjData(self.m)
        z = np.load(folder / "take.npz")
        self.t, self.q, self["touches"] = z["t"], z["q"], []
        name = lambda k: self.m.geom(int(k)).name if k >= 0 else ""
        self["touches"] = [(row[0], name(row[1]), name(row[2]), row[3:].tolist()) for row in z["touches"]]
        self.moments = words.moments(self) if r["executed"] else []
        self.first = next((z for z in self.moments if z["bad"]), None)
        self.end = float(self.t[-1])
        self.shown = -1
        for z in self.moments:
            if z["at"] == "article":
                z["at"] = np.mean([self.at(z["t"]).geom_xpos[self.m.geom(n).id] for n in self["about"]["article"]], axis=0).tolist()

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

    def phase(self, t):
        return next((name for name, at in reversed(self["about"]["phases"]) if at <= t + 1e-6), "")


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


class Eye:
    """One camera on one take, with a ring on the table where the object has to go."""

    def __init__(self, take, cam, width, height):
        self.take, self.cam, self.size = take, cam, (width, height)
        self.r = mj.Renderer(take.m, height=height, width=width)
        about = take["about"]
        self.ring = None if about["furniture"] else np.array(about["goal"])

    def picture(self, t):
        self.r.update_scene(self.take.at(t), camera=self.cam)
        if self.ring is not None:
            ring(self.r.scene, self.ring)
        return Image.fromarray(self.r.render())

    def mark(self, picture, at, label=""):
        """A red ring around a place."""
        spot = view.project(at, self.cam, *self.size)
        if spot and 0 <= spot[0] < self.size[0] and 0 <= spot[1] < self.size[1]:
            draw, (x, y), r = ImageDraw.Draw(picture), spot, round(.055 * self.size[1])
            for k, color in ((5, INK), (0, RED)):
                draw.ellipse((x - r - k, y - r - k, x + r + k, y + r + k), outline=color, width=6 + k // 2)
        return picture

    def close(self):
        self.r.close()


def speed_text(speed):
    return "real time" if speed == 1 else f"{speed:g}x real time"


def pill(draw, x, y, text, size, fill, color=INK, pad=14):
    wide = draw.textlength(text, font=face(size, True))
    draw.rounded_rectangle((x, y, x + wide + 2 * pad, y + round(1.38 * size)), radius=10, fill=fill)
    draw.text((x + pad, y + round(.1 * size)), text, font=face(size, True), fill=color)
    return x + wide + 2 * pad


def header(draw, title, second, right, below=""):
    """The two lines on top of every frame."""
    x = pill(draw, 24, 16, "SIMULATED", 38, AMBER)
    wide = draw.textlength(right, font=face(36, True))
    put(draw, x + 26, 18, title, 40, bold=True, width=W - x - 26 - wide - 60)
    draw.text((W - 24, 20), right, font=face(36, True), fill=TEAL, anchor="ra")
    wide = draw.textlength(below, font=face(30)) if below else 0
    put(draw, 24, 82, second, 30, GREY, width=W - 72 - wide)
    if below:
        draw.text((W - 24, 82), below, font=face(30), fill=GREY, anchor="ra")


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


def source(take, label):
    ref = take["ref"]
    return f"{label + ', ' if label else ''}batch {ref['batch']}, request {ref['index']} of {take['record']['request']['set']}, commit {take['commit'][:9]}"


def told(ref, r):
    done, of = ref["count"]
    return f"{done} of {of} requests delivered by this controller with these errors" + (f" ({ref['label']})" if ref.get("label") else "") if of else "There is no count yet: the batch is not finished"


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
        draw.polygon([(x, y - 14), (x + 21, y + 7), (x, y + 28), (x - 21, y + 7)], fill=RED, outline=INK)


def card(picture, rows, good):
    """End card over the last picture. rows: (text, size, colour, bold)"""
    dark = Image.blend(picture, Image.new("RGB", picture.size, INK), .84)
    dark.paste(picture.crop((0, 0, W, 128)), (0, 0))
    draw = ImageDraw.Draw(dark)
    draw.rectangle((1291, 128, W, H), fill=INK)
    draw.rectangle((0, 951, W, H), fill=INK)
    sign(draw, 210, 330, 92, good)
    y = 262
    for n, (text, size, color, bold) in enumerate(rows):
        y = put(draw, 350, y, text, size, color, bold, width=W - 350 - 120, most=4) + (26 if n < len(rows) - 1 else 0)
    return dark


# --- one run -----------------------------------------------------------------------------------
CLOSE, WIDE = (1290, 822), (590, 442)


def side(draw, take, t, shown, label):
    """The column beside the picture."""
    x, y, wide, r = 1314, 128 + WIDE[1] + 22, WIDE[0] - 8, take["record"]
    y = put(draw, x, y, "Controller", 26, TEAL, True)
    y = put(draw, x, y, words.controller(r), 30, width=wide, most=3) + 10
    y = put(draw, x, y, "What is off, unknown to the robot", 26, TEAL, True)
    y = put(draw, x, y, words.errors(r["condition"]).split(": ", 1)[-1], 28, width=wide, most=5) + 10
    if shown:
        y = put(draw, x, y, "What went wrong", 26, RED, True)
        for z in shown[:max(1, (960 - y) // 34)]:
            y = put(draw, x, y, f"{z['t']:.1f} s: {z['short']}", 26, width=wide)


def single(take, ref, out, speed=1., watch=None, stills=None):
    label = ref.get("label", "")
    cams = [view.choose([take], CLOSE[0] / CLOSE[1]), view.choose([take], WIDE[0] / WIDE[1], wide=True, least=2.)]
    eyes = [Eye(take, cam, *size) for (cam, _, _), size in zip(cams, (CLOSE, WIDE))]
    r, first = take["record"], take.first
    end = take.end if r["executed"] else 3.
    title, second = words.TASKS[r["request"]["task"]], f"{words.room(r).capitalize()}, {r['controller']} controller, {words.errors(r['condition'], True)}" + f", {label}" * bool(label)

    def frame(t, still):
        picture, draw = clip.canvas()
        shown = [z for z in take.moments if z["t"] <= t + 1e-6]
        for eye, at in zip(eyes, ((0, 128), (1314, 128))):
            image = eye.picture(t)
            if first and first["at"] and 0 <= t - first["t"] < 2.5:
                eye.mark(image, first["at"])
            picture.paste(image, at)
        if r["executed"]:
            header(draw, title, second, "picture stopped" if still else speed_text(speed), f"{t:.1f} s of {end:.1f} s")
            bar(draw, t, end, first, 976, phases=take["about"]["phases"])
        else:
            header(draw, title, second, "still picture")
        side(draw, take, t, [z for z in shown if z["bad"]], label)
        pill(draw, 20, 146, f"Step: {words.phase(take.phase(t))}" if r["executed"] else "The robot does not move", 34, INK, WHITE)
        z = first if first and t >= first["t"] - 1e-6 else shown[-1] if shown else None
        if z:
            put(draw, 24, 1010, f"{z['t']:.1f} s: {z['text']}", 40, RED if z["bad"] else TEAL, True, width=W - 48)
        elif not r["executed"]:
            put(draw, 24, 1010, words.reason(r, []), 40, RED, True, width=W - 48)
        elif not take["about"]["furniture"]:
            noun = words.THINGS.get(r["request"]["task"], words.NOUNS[r["request"]["task"]])
            put(draw, 24, 1012, f"The {noun} has to end on the green ring. The ring is only drawn into the picture, the robot does not see it.", 32, GREY, width=W - 48)
        else:
            put(draw, 24, 1012, words.WANTED[r["request"]["task"]], 32, GREY, width=W - 48)
        return picture

    word, color = verdict_words(r)
    rows = [(word, 96, color, True), (words.reason(r, take.moments), 44, WHITE, False), (told(ref, r) + ".", 40, WHITE, True),
            (source(take, "" if ref["count"][1] else label) + f". A replay in MuJoCo {MUJOCO} that ends in the same state as the scored run. Not a real robot.", 28, GREY, False)]
    if not r["executed"]:
        rows[3] = (source(take, "" if ref["count"][1] else label) + ". The planner refused, so this is a still picture of the start. Not a real robot.", 28, GREY, False)
    clock = Clock(end, speed, first and first["t"])
    try:
        return roll(out, clock, frame, lambda p: card(p, rows, r["delivered_with_touch"]), watch, stills, event=first and first["t"],
                    cameras=[dict(azimuth=c.azimuth, elevation=c.elevation, distance=round(c.distance, 3), seen=round(s, 3), tried=n) for c, s, n in cams])
    finally:
        for eye in eyes:
            eye.close()


def roll(out, clock, frame, ending, watch, stills=None, event=None, **more):
    """Frames, last picture, end card. With ``stills`` (seconds of the clip) only those pictures are drawn, as PNG files."""
    times = list(clock)
    event_at = next((n / FPS for n, (t, _) in enumerate(times) if event is not None and t >= event - 1e-6), None)
    if stills is not None:
        names = []
        for s in stills:
            n = round(s * FPS)
            picture = frame(*times[min(n, len(times) - 1)])
            if n >= len(times) + LAST * FPS:
                picture = ending(picture)
            names.append(SIM / "stills" / f"{Path(out).stem}-try-{s:06.2f}.png")
            names[-1].parent.mkdir(parents=True, exist_ok=True)
            picture.save(names[-1])
            if watch:
                watch.look()
        return names, dict(event_at=event_at, seconds=len(times) / FPS + LAST + CARD, **more)
    with clip.Writer(out, watch=watch) as film:
        for t, still in times:
            picture = frame(t, still)
            film.put(picture)
        film.put(picture, round(LAST * FPS))
        at = film.t
        film.put(ending(picture), round(CARD * FPS))
    return film, dict(event_at=[] if event_at is None else [round(event_at, 2)], card_at=round(at, 2), **more)


# --- two runs of one request ---------------------------------------------------------------------
HALF = (948, 640)


def pair(takes, refs, out, speed=1., watch=None, stills=None):
    a, b = (z["record"] for z in takes)
    if any(a["request"][k] != b["request"][k] for k in records.IDENTITY) or a["condition"] != b["condition"]:
        raise SystemExit("A pair shows two runs of the same request under the same errors")
    cam, seen, tried = view.choose(takes, HALF[0] / HALF[1])
    eyes = [Eye(z, cam, *HALF) for z in takes]
    end = max(z.end if z["record"]["executed"] else 3. for z in takes)
    firsts = [z.first["t"] for z in takes if z.first]
    title = words.TASKS[a["request"]["task"]]
    second = f"{words.room(a).capitalize()}, the same request twice with the same {words.errors(a['condition'], True)}"

    def frame(t, still):
        picture, draw = clip.canvas()
        header(draw, title, second, "picture stopped" if still else speed_text(speed), f"{t:4.1f} s")
        for n, (take, ref, eye) in enumerate(zip(takes, refs, eyes)):
            x, r, first = n * (W - HALF[0]), take["record"], take.first
            image = eye.picture(min(t, take.end))
            if first and first["at"] and 0 <= t - first["t"] < 2.5:
                eye.mark(image, first["at"])
            picture.paste(image, (x, 128))
            y = put(draw, x + 20, 128 + HALF[1] + 14, words.controller(r), 34, bold=True, width=HALF[0] - 40, most=2)
            y = put(draw, x + 20, y, ref.get("label") or "not labelled", 28, GREY, width=HALF[0] - 40)
            bar(draw, min(t, take.end), max(take.end, 1e-3), first, y + 22, x + 20, x + HALF[0] - 20, take["about"]["phases"])
            over = t >= take.end - 1e-6
            if over:
                word, color = verdict_words(r)
                sign(draw, x + 60, y + 104, 32, r["delivered_with_touch"])
                draw.text((x + 110, y + 78), word, font=face(44, True), fill=color)
            if first and t >= first["t"] - 1e-6:
                put(draw, x + (420 if over else 20), y + 66, f"{first['t']:.1f} s: {first['text']}", 32, RED, True, width=HALF[0] - (440 if over else 40), most=3)
        put(draw, 20, H - 44, "The robot is not told: " + words.errors(a["condition"]).split(": ", 1)[-1], 28, GREY, width=W - 40)
        return picture

    def ending(last):
        dark = Image.blend(last, Image.new("RGB", last.size, INK), .82)
        dark.paste(last.crop((0, 0, W, 128)), (0, 0))
        draw = ImageDraw.Draw(dark)
        draw.rectangle((0, 129 + HALF[1], W, H), fill=INK)
        for n, (take, ref) in enumerate(zip(takes, refs)):
            x, r = n * (W - HALF[0]) + 40, take["record"]
            word, color = verdict_words(r)
            sign(draw, x + 56, 300, 56, r["delivered_with_touch"])
            y = put(draw, x + 140, 262, word, 66, color, True)
            y = put(draw, x, y + 40, words.controller(r), 34, bold=True, width=860, most=3) + 14
            y = put(draw, x, y, words.reason(r, take.moments), 36, width=860, most=6) + 14
            y = put(draw, x, y, told(ref, r) + ".", 34, WHITE, True, width=860, most=3) + 14
            put(draw, x, y, source(take, "" if ref["count"][1] else ref.get("label", "")) + ".", 26, GREY, width=860, most=4)
        put(draw, 40, H - 60, f"Replays in MuJoCo {MUJOCO} that end in the same states as the scored runs. Not a real robot.", 28, GREY)
        return dark
    try:
        return roll(out, Clock(end, speed, min(firsts, default=None)), frame, ending, watch, stills, event=min(firsts, default=None),
                    cameras=[dict(azimuth=cam.azimuth, elevation=cam.elevation, distance=round(cam.distance, 3), seen=round(seen, 3), tried=tried)])
    finally:
        for eye in eyes:
            eye.close()


# --- many runs at once -----------------------------------------------------------------------------
def shape(n):
    """Columns and rows of a grid."""
    cols = next(c for c in range(1, 9) if c * max(1, round(.6 * c)) >= n)
    return cols, -(-n // cols)


def grid(takes, refs, out, speed=1., watch=None, stills=None):
    """All start together. Each tile is drawn on its own and kept in memory as JPEG pictures, then the tiles are put together."""
    if len({(z["record"]["controller"], json.dumps(z["record"]["options"], sort_keys=True), z["record"]["condition"]["name"]) for z in takes}) != 1:
        raise SystemExit("A grid shows one controller under one set of errors")
    cols, rows = shape(len(takes))
    top, foot, name = 128, 112, 42
    wide, high = W // cols, (H - top - foot) // rows
    size = (wide - 8) // 2 * 2, (high - name - 8) // 2 * 2
    ends = [z.end if z["record"]["executed"] else 0. for z in takes]
    end, times, cams, tiles = max([3., *ends]), None, [], []
    clock = Clock(end, speed)
    times = [t for t, _ in clock]
    if stills is not None:
        keep = {min(round(s * FPS), len(times) - 1) for s in stills}
    for take, stop in zip(takes, ends):
        cam, seen, tried = view.choose([take], size[0] / size[1], low=.2)       # most of the verdict's strip
        cams.append(dict(azimuth=cam.azimuth, elevation=cam.elevation, distance=round(cam.distance, 3), seen=round(seen, 3), tried=tried))
        eye, tile, first = Eye(take, cam, *size), [], take.first
        for n, t in enumerate(times):
            if t > stop + speed / FPS and tile and tile[-1] is not None:
                break                               # it stands still from here on
            if stills is not None and n not in keep and n < stop / speed * FPS - 1:
                tile.append(None)
                continue
            image = eye.picture(min(t, stop))
            if first and first["at"] and 0 <= t - first["t"] < 1.5 * speed:
                eye.mark(image, first["at"])
            data = io.BytesIO()
            image.save(data, "JPEG", quality=93, subsampling=0)
            tile.append(data.getvalue())
            if watch:
                watch.look()
        eye.close()
        tiles.append(tile)
    r0, label = takes[0]["record"], refs[0].get("label", "")
    kinds = {z["record"]["request"]["familiar"] for z in takes}
    where = "familiar rooms" if kinds == {True} else "unfamiliar rooms" if kinds == {False} else "familiar and unfamiliar rooms"
    good = sum(z["record"]["delivered_with_touch"] for z in takes)
    title = f"{len(takes)} household tasks at once, {where}"
    second = f"{words.controller(r0)}, {words.errors(r0['condition'], True)}" + f", {label}" * bool(label)

    def frame(t, still):
        picture, draw = clip.canvas()
        header(draw, title, second, speed_text(speed), f"{t:4.1f} s")
        over = [0, 0]
        for k, (take, tile, stop) in enumerate(zip(takes, tiles, ends)):
            x, y, r = k % cols * wide + 4, top + k // cols * high, take["record"]
            image = Image.open(io.BytesIO(tile[min(round(t / speed * FPS), len(tile) - 1)]))
            done, first = t >= stop - 1e-6, take.first
            ok, color = r["delivered_with_touch"], WHITE
            text, small = words.NOUNS[r["request"]["task"]], "familiar" if r["request"]["familiar"] else "unfamiliar"
            if done:
                over[not ok] += 1
                color = GREEN if ok else RED
                strip(ImageDraw.Draw(image), size, ok, "" if ok else words.short(r, take.moments))
            elif first and t >= first["t"]:
                d = ImageDraw.Draw(image)
                put_low(d, size, first["short"])
                color = AMBER
            picture.paste(image, (x, y + name))
            draw.rectangle((x - 1, y + name - 1, x + size[0], y + name + size[1]), outline=color if color != WHITE else "#2c4656", width=3)
            draw.text((x + 4, y + 5), text, font=face(28, True), fill=color)
            draw.text((x + size[0] - 4, y + 8), small, font=face(26), fill=GREY, anchor="ra")
        put(draw, 24, H - foot + 6, f"delivered {over[0]}, failed {over[1]}, still running {len(takes) - sum(over)}", 40, bold=True)
        put(draw, 24, H - 48, f"batch {refs[0]['batch']}, commit {takes[0]['commit'][:9]}, MuJoCo {MUJOCO}. The green rings are the goals, drawn into the picture.", 28, GREY)
        return picture

    def ending(last):
        """The marks stay in view: only the lines below the tiles change."""
        draw = ImageDraw.Draw(last)
        draw.rectangle((0, H - foot, W, H), fill=INK)
        done, of = refs[0]["count"]
        text = f"{good} of these {len(takes)} delivered"
        if of != len(takes) and of:
            text += f"; {done} of the first {of} requests"
        put(draw, 24, H - foot + 4, text, 44, bold=True, width=W - 48)
        put(draw, 24, H - 48, "Every request is shown, failures too. The replays end in the same states as the scored runs. Not a real robot.", 30, GREY, width=W - 48)
        return last
    return roll(out, clock, frame, ending, watch, stills, cameras=cams)


STRIP = 74              # px, the verdict of a tile with its reason


def strip(draw, size, good, why):
    """The verdict of a tile along its lower edge, so that the end state stays in view."""
    high = STRIP if why else 44
    y = size[1] - high
    draw.rectangle((0, y, *size), fill=GREEN if good else RED)
    draw.text((52, y + 4), "delivered" if good else "failed", font=face(30, True), fill=INK)
    sign(draw, 26, y + high // 2, 18, good)
    if why:
        put(draw, 52, y + 39, why, 28, INK, width=size[0] - 58)


def put_low(draw, size, text):
    wide = draw.textlength(text, font=face(26, True))
    draw.rectangle((0, size[1] - 38, min(size[0], wide + 20), size[1]), fill=INK)
    draw.text((8, size[1] - 36), text, font=face(26, True), fill=RED)


# --- command ---------------------------------------------------------------------------------------
KINDS = dict(single=(1, 1), pair=(2, 2), grid=(2, 40))


def main(a):
    want = dict(draw=None, grid="grid", pair="pair")[a.do]
    if a.clip and a.run or not (a.clip or a.run):
        raise SystemExit("Name a clip of film/shots.json, or runs with --run")
    if a.clip:
        z = pick.picked(a.clip)
        pick.fixed()
        name, kind, speed, by = a.clip, z["kind"], z["speed"], dict(rule=z["rule"], commit=z["rules_commit"], date=z["rules_date"])
        who = pick.shots()["who"]
        refs = [dict(r, label=who[r["who"]].get("label", "")) for row in z["runs"] for r in row]
    else:
        refs = [dict(shoot.parse(x), count=[0, 0], label="") for x in a.run]
        kind = want or ("single" if len(refs) == 1 else "pair" if len(refs) == 2 else "grid")
        name, speed, by = a.name or "by-hand-" + a.run[0].replace("/", "-"), a.speed, "by hand"
        labels = {who["batch"]: who["label"] for who in pick.shots()["who"].values() if who.get("batch")}
        for r, take in zip(refs, map(Take, map(shoot.folder, refs))):
            try:
                r["count"] = pick.count(pick.runs(dict(r, options=take["record"]["options"]), r["condition"]), 10**6)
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
    out, stills = SIM / f"{name}.mp4", [float(x) for x in a.stills.split(",")] if a.stills else None
    with drawing(pick.shots()["quiet"]) as watch:
        film, more = single(takes[0], refs[0], out, speed, watch, stills) if kind == "single" else dict(pair=pair, grid=grid)[kind](takes, refs, out, speed, watch, stills)
    board = dict(peak_gpu_c=watch.peak_c, least_free_mib=watch.least_free, waited_s=watch.held)
    if stills:
        return print(*film, json.dumps(dict(more, board=board)), sep="\n")
    runs = [dict(r, final=t["record"]["hashes"].get("final"), same_final_state=t["same_final_state"], commit=t["commit"], delivered_with_touch=t["record"]["delivered_with_touch"],
                 cause=t["record"]["cause"], first_event=t.first and {k: t.first[k] for k in ("t", "text")}) for r, t in zip(refs, takes)]
    note = film.note(simulated=True, clip=name, kind=kind, speed=speed, picked=by, runs=runs, board=board, **more)
    return print(json.dumps({k: note[k] for k in ("file", "seconds", "bytes", "event_at", "card_at", "board")}))
