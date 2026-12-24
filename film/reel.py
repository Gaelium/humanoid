"""Joins clips with title cards, as film/shots.json says. Only clips whose requests a rule picked get in, and only with the hash
of their note. Follows scripts/reel.py (cards, cuts at true speed) and scripts/paired_cut.py (checks before the first frame)."""
import json

from PIL import ImageDraw

from . import SIM, clip, pick, shoot
from .clip import FPS, GREY, H, TEAL, W, put


def cut(note, want):
    """-> (first second, length) of a clip. {"end": s}: the last s seconds. {"event": [a, b]}: from a before the first event to b after it.
    {"start": s}: the first s seconds."""
    (kind, value), = want.items()
    if kind == "event":
        if not note["event_at"]:
            raise SystemExit(f"{note['clip']} has no event to cut around")
        first = max(0., note["event_at"][0] - value[0])
        return first, min(note["seconds"], note["event_at"][0] + value[1]) - first
    if kind not in ("end", "start"):
        raise ValueError(f"Unknown cut {want}")
    length = min(value, note["seconds"])
    return (note["seconds"] - length if kind == "end" else 0.), length


def title(name, text):
    from .draw import pill
    picture, draw = clip.canvas()
    pill(draw, 120, 250, "SIMULATED", 44, clip.AMBER)
    y = put(draw, 120, 360, name, 84, bold=True, width=W - 240, most=2)
    put(draw, 120, y + 30, text, 46, GREY, width=W - 240, most=4)
    ImageDraw.Draw(picture).rectangle((120, H - 170, 420, H - 162), fill=TEAL)
    return picture


def parts(plan):
    """-> ([(part, note, first, length)], [(clip, why it is missing)])"""
    ready, missing = [], []
    for p in plan["parts"]:
        path = SIM / f"{p['clip']}.mp4"
        note = json.loads(path.with_suffix(".json").read_text()) if path.exists() and path.with_suffix(".json").exists() else None
        why = "not drawn yet" if note is None else "its requests were picked by hand" if note["picked"] == "by hand" else f"the film of that name shows {note['clip']}" if note["clip"] != p["clip"] else None
        if not why and shoot.sha(path) != note["sha256"]:
            why = "the file was changed after it was drawn"
        if why:
            missing.append((p["clip"], why))
        else:
            ready.append((p, note, *cut(note, p["cut"])))
    return ready, missing


def main(drop_missing=False, replace=False):
    plan = pick.shots()["reel"]
    commit, date = pick.fixed()
    ready, missing = parts(plan)
    for name, why in missing:
        print(f"{name}: {why}")
    if not ready or missing and not drop_missing:
        raise SystemExit(f"{len(missing)} of {len(plan['parts'])} clips are missing: no reel" + "; --drop-missing makes a short one" * bool(ready))
    total = sum(length + plan["card_s"] for *_, length in ready)
    if not missing and not plan["least_s"] <= total <= plan["most_s"]:
        raise SystemExit(f"The reel would be {total:.0f} s long, the plan says {plan['least_s']} to {plan['most_s']} s: change the cuts in film/shots.json")
    name, said = plan["name"] + "-short" * bool(missing), []
    with clip.Writer(clip.free(SIM / f"{name}.mp4", replace)) as film:
        for p, note, first, length in ready:
            film.put(title(p["title"], p["text"]), round(plan["card_s"] * FPS))
            at, n = film.t, 0
            for picture in clip.frames(SIM / note["file"], first, length, (W, H)):
                film.put(picture)
                n += 1
            if abs(n - length * FPS) > 3:
                raise SystemExit(f"{note['file']} gave {n} pictures for {length:.2f} s")
            said.append(dict(clip=p["clip"], sha256=note["sha256"], from_s=round(first, 2), length_s=round(n / FPS, 2), at_s=round(at, 2)))
    note = film.note(simulated=True, clip=name, kind="reel", picked=dict(commit=commit, date=date), parts=said, missing=[m for m, _ in missing], event_at=[])
    print(json.dumps({k: note[k] for k in ("file", "seconds", "bytes", "missing")}))
