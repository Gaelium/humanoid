"""One film file: 1920 x 1080, 30 frames a second, H.264 that a phone plays, written to a .partial file first, with a JSON note beside it.

The writer follows robot/film.py (Capture: stream to the encoder, rename when complete, note with hash); colours and fonts are from there.
"""
import datetime
from functools import lru_cache
import json
import os
from pathlib import Path
import re
import subprocess

from PIL import Image, ImageDraw
import numpy as np

from . import MOST, ROOT, SIM, WORK, encoder, named, safe

ff = encoder()
from robot.film import AMBER, GREY, NAVY, TEAL, WHITE, font     # noqa: E402  it imports the encoder itself

RED, GREEN, INK = "#ff6b5e", "#4ee1a0", "#0d202e"
W, H, FPS = 1920, 1080, 30
LEAST = 26              # px, the smallest letters on a 1080p picture that a phone still shows


@lru_cache(maxsize=None)
def face(size, bold=False):
    return font(size, "Bold" if bold else "Regular")


def lines(draw, text, size, width, bold=False, most=9):
    """Text broken to a width; smaller letters if it needs more than ``most`` lines. -> (lines, size). Never cuts a word off."""
    while True:
        out = [""]
        for word in re.findall(r"\d[\d.]* (?:N|mm|s|degrees)\b\S*|\S+", text):       # a number stays with its unit
            longer = (out[-1] + " " + word).strip()
            if draw.textlength(longer, font=face(size, bold)) <= width or not out[-1]:
                out[-1] = longer
            else:
                out.append(word)
        if len(out) <= most and max(draw.textlength(x, font=face(size, bold)) for x in out) <= width:
            return out, size
        size -= 2
        if size < LEAST:
            raise ValueError(f"No room for: {text}")


def put(draw, x, y, text, size, color=WHITE, bold=False, width=None, most=1, anchor="la", step=1.28):
    """Write text and return the y below it."""
    rows, size = lines(draw, text, size, width or W, bold, most)
    for row in rows:
        draw.text((x, y), row, font=face(size, bold), fill=color, anchor=anchor)
        y += round(size * step)
    return y


def free(path, replace=False):
    """The path, if a film may be drawn there: a finished one gives way only when that was said, and it is kept (Writer)."""
    if Path(path).exists() and not replace:
        raise SystemExit(f"{path} is a finished film. --name NAME puts the new one beside it, --replace takes its place and moves it to older/")
    return safe(path)


class Writer:
    def __init__(self, path, size=(W, H), watch=None):
        self.path, self.size, self.n, self.watch = safe(path), size, 0, watch
        self.partial, self.notes = safe(self.path.with_name(self.path.stem + ".partial.mp4")), safe(self.path.with_suffix(".json"))

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if size()["bytes"] > MOST - 200_000_000:
            raise SystemExit(f"{SIM} is close to its {MOST / 1e9:.0f} GB")
        self.out = ff.write_frames(str(self.partial), self.size, fps=FPS, codec="libx264", quality=None, macro_block_size=2,
                                   output_params=["-crf", "20", "-threads", "2", "-movflags", "+faststart"])
        self.out.send(None)
        return self

    def put(self, picture, times=1):
        if self.watch:
            self.watch.look()
        data = np.ascontiguousarray(picture)
        if data.shape != (self.size[1], self.size[0], 3) or data.dtype != np.uint8:
            raise ValueError(f"A frame of {data.shape}")
        for _ in range(times):
            self.out.send(data)
        self.n += times

    @property
    def t(self):
        return self.n / FPS

    def __exit__(self, kind, value, trace):
        self.out.close()
        if kind is not None or not self.n:
            self.partial.unlink(missing_ok=True)
            return
        if self.path.is_file():                             # no film is ever deleted: the older one goes to older/, not before the new one is whole
            n, moves = 1, aside(self.path)
            while any(new.exists() for _, new in moves):    # two of one second
                n += 1
                moves = [(old, new.with_name(f"{new.stem}-{n}{new.suffix}")) for old, new in aside(self.path)]
            for old, new in moves:
                new.parent.mkdir(exist_ok=True)
                old.rename(new)
        self.partial.replace(self.path)

    def note(self, **more):
        from .shoot import sha
        out = dict(format="film-clip/1", file=self.path.name, sha256=sha(self.path), bytes=self.path.stat().st_size, frames=self.n, seconds=round(self.t, 3), fps=FPS,
                   size=list(self.size), drawn_by=drawn_by(), made=datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"), **more)
        self.notes.write_text(json.dumps(out, indent=1).replace(f"{WORK}/", "") + "\n")          # files are named from the folder of the worktrees: a note goes along with its film, and nobody has to see a home folder
        return out


def drawn_by():
    """Commit of the code that drew, with a mark when film/ was changed since."""
    git = lambda *a: subprocess.run(["git", "-C", str(ROOT), *a], capture_output=True, text=True).stdout.strip()
    return git("rev-parse", "HEAD") + "+changes" * bool(git("status", "--porcelain", "--", "film"))


def probe(path):
    """Length, picture size as it is seen, and time of recording of a film, from the encoder's own reading of the file. Changes nothing."""
    ask = lambda *more: subprocess.run([ff.get_ffmpeg_exe(), "-nostdin", "-hide_banner", "-i", str(path), *more], capture_output=True, text=True, errors="replace").stderr
    said = ask()
    length = re.search(r"Duration: (\d+):(\d+):([\d.]+)", said)
    if not length and "Video:" in said:                     # a bare stream (.hevc) has no length written down: read it through
        length = (re.findall(r"time=(\d+):(\d+):([\d.]+)", ask("-threads", "2", "-f", "null", "-")) or [None])[-1]
        length = length and dict(enumerate(length, 1))
    made = re.search(r"com\.apple\.quicktime\.creationdate\s*:\s*(\S+)", said) or re.search(r"creation_time\s*:\s*(\S+)", said)
    picture = re.search(r"Video:.*?(\d{2,5})x(\d{2,5})", said)
    turned = re.search(r"rotation of (-?[\d.]+) degrees|rotate\s*:\s*(-?\d+)", said)       # a phone held upright writes a lying picture and this
    sides = picture and [int(picture[1]), int(picture[2])]
    if sides and turned and round(float(turned[1] or turned[2]) / 90) % 2:
        sides.reverse()
    at = None
    if made:
        text = re.sub(r"([+-]\d\d)(\d\d)$", r"\1:\2", made.group(1).replace("Z", "+00:00"))
        text = re.sub(r"\.(\d+)", lambda z: "." + z.group(1)[:6].ljust(6, "0"), text)
        at = datetime.datetime.fromisoformat(text)
        at = at if at.tzinfo else at.replace(tzinfo=datetime.timezone.utc)
    return dict(seconds=length and round(int(length[1]) * 3600 + int(length[2]) * 60 + float(length[3]), 2), recorded=at,
                size=sides)


def opens(path, at=0.):
    """Does a picture come out of this film, from second ``at`` on?"""
    video = frames(path, at)
    try:
        return next(video, None) is not None
    except Exception:                                       # whatever the encoder says about a broken file
        return False
    finally:
        video.close()


def whole(path, seconds):
    """Is the film there to its end? One look at its last second as a rule. Some formats (.mts) cannot be entered so late, when the last whole
    picture lies further back. Then the film is read through, and it is whole if that gives as many seconds as it should have."""
    if seconds <= 2. or opens(path, seconds - 1.):
        return True
    said = subprocess.run([ff.get_ffmpeg_exe(), "-nostdin", "-hide_banner", "-threads", "2", "-i", str(path), "-map", "0:v:0", "-f", "null", "-"], capture_output=True, text=True, errors="replace").stderr
    at = re.findall(r"time=(\d+):(\d+):([\d.]+)", said)
    return bool(at) and int(at[-1][0]) * 3600 + int(at[-1][1]) * 60 + float(at[-1][2]) > seconds - 1.


def frames(path, start=0., seconds=None, size=None, fps=FPS):
    """Pictures of a film from ``start`` on, at ``fps``, fitted into size with bars if the shape differs."""
    more = ["-r", str(fps)]
    if size:
        w, h = size
        more += ["-vf", f"scale={w}:{h}:force_original_aspect_ratio=decrease,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2:color=0x122431"]
    before = ["-threads", "2"] + (["-ss", f"{start:.3f}"] if start else []) + (["-t", f"{seconds:.3f}"] if seconds else [])
    video = ff.read_frames(str(path), input_params=before, output_params=more)
    meta = next(video)
    w, h = size or meta["size"]
    try:
        for raw in video:
            yield np.frombuffer(raw, np.uint8).reshape(h, w, 3)
    finally:
        video.close()


def look(path, at=None):
    """Stills of a clip for somebody to look at: start, middle, first event, the last picture before the end card, and the end."""
    path = Path(path)
    note = json.loads(path.with_suffix(".json").read_text())
    if at is None:
        last = note["seconds"] - 1 / FPS
        at = sorted({.2, round(.5 * last, 2), *(round(x, 2) for x in note.get("event_at", [])[:1]), round(note.get("card_at", last) - .3, 2), round(last - .1, 2)})
    out = []
    for t in at:
        name = safe(SIM / "stills" / f"{path.stem}-{t:06.2f}.png")
        name.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(next(frames(path, max(0., t), .5))).save(name)
        out.append(name)
    return out


def aside(film):
    """Where a finished film and its note go when they make room: older/, under their name and the time at which they were made. -> [(old path, new path)]"""
    note = film.with_suffix(".json")
    try:
        made = datetime.datetime.fromisoformat(json.loads(note.read_text())["made"])
    except (OSError, ValueError, KeyError):
        made = datetime.datetime.fromtimestamp(film.stat().st_mtime, datetime.timezone.utc)
    return [(safe(old), safe(film.parent / "older" / f"{film.stem}-{made:%Y%m%d-%H%M%S}{old.suffix}")) for old in (note, film) if old.is_file()]


def away(names):
    """Put finished films aside, with their notes: into the folder older/, under their name and the time at which they were made. Nothing is deleted or written over.
    A clip of the mock arm takes its pick along: the tries come from the committed list film/clip6.json, and a new list is a new pick. So does a clip whose requests ran again because the code is newer:
    then film/shots.json names another batch by now, and gives the reason under "again". No other pick ever changes."""
    from . import pick
    plan, moves = pick.shots(), []
    renewed = lambda z: any("again" in who and who["batch"] not in z.get("results", [who["batch"]]) for who in (plan["who"][n] for n in plan["clips"].get(z.get("clip"), {}).get("of", ())))
    for name in names:
        film = SIM / f"{named(name)}.mp4"
        if not film.is_file():
            raise SystemExit(f"No finished film {name} in {SIM}")
        for old, new in aside(film):
            if new.exists():
                raise SystemExit(f"{new} is there already")
            moves.append((old, new))
        chosen = SIM / "picks" / f"{name}.json"
        if chosen.is_file() and ((z := json.loads(chosen.read_text())).get("kind") == "arm" or renewed(z)):
            moves.append((safe(chosen), safe(new.with_name(f"{new.stem}-pick.json"))))
    for old, new in moves:
        new.parent.mkdir(exist_ok=True)
        old.rename(new)
        print(f"{old} -> {new}")


def size():
    """Bytes of all that this package made."""
    files = [p for d, _, names in os.walk(SIM) for p in (Path(d) / n for n in names) if p.is_file()]
    films = [p for p in files if p.suffix == ".mp4"]
    return dict(folder=str(SIM), bytes=sum(p.stat().st_size for p in files), files=len(files), films=len(films), film_bytes=sum(p.stat().st_size for p in films))


def canvas(color=NAVY, size=(W, H)):
    picture = Image.new("RGB", size, color)
    return picture, ImageDraw.Draw(picture)
