"""Joins pieces of clips with title cards, as film/shots.json says. Only clips whose requests a rule picked get in, and only with the hash
of their note. Follows scripts/reel.py (cards, cuts at true speed) and scripts/paired_cut.py (checks before the first frame).

The words of the cards stand in film/shots.json with names in place of numbers, for example {newest} of {of}. ``numbers`` reads them from the files of the repo, and film/check.py does so
again behind a finished reel. Every frame says SIMULATED: the cards and the clips themselves, and over a clip of the model, which says that nothing is built yet, the word is put here.
"""
import json

from PIL import Image, ImageDraw

from control import force

from . import SIM, claim, clip, pick, shoot
from .clip import AMBER, FPS, GREY, H, TEAL, W, face, put

BY = "Gaelium, 2026"
STAMP = 1344, 1008                      # where a frame of film/design.py has room


def hand(plan, v):
    """The hand that did the jobs, in the words of the cards. The reel begins with the newest design, so somebody who sees it would take the runs and the checked count for that one's: SystemExit unless all of them have the
    older hand. v: the checked claim"""
    seen = [v["hand"]]
    for p in plan["parts"]:
        path = SIM / f"{p['clip']}.json"
        if path.is_file() and (note := json.loads(path.read_text()))["kind"] not in ("arm", "design"):
            seen += [shoot.find({k: r[k] for k in ("batch", "controller", "index", "condition", "options", "set") if k in r})[1]["hand"] for r in note["runs"]]
    return "an older hand" * bool(claim.older(*seen))


def numbers():
    """What the cards may name, by the names that film/shots.json uses: the checked claim of the camera controller, how hard that one grips a cup, the hand of all runs, and the present forecast for the real arm."""
    from arm import trial
    from . import mock
    v = claim.read(pick.shots()["reel"]["verified"])
    out = dict(hand=hand(pick.shots()["reel"], v), of=v["of"], original=v["original"], earlier=v["earlier"], newest=v["newest"], missed=v["of"] - v["newest"], missed_unfamiliar=v["rooms"]["newest"][1][1] - v["rooms"]["newest"][1][0], limit=f"{v['limit_N']:.0f}", squeeze=f"{force.MOST:g}")
    arms = set()
    for thing in ("block", "spoon"):
        z = mock.forecast(mock.FORECAST, thing, dict(hashes=dict(code=trial.plays_hash())))
        out.update({thing: z["worked"], f"{thing}_tries": z["tries"]})
        arms.add(z["arms"])
    out["arms"], = arms                                     # both counts are of the same imagined arms, or the card needs other words
    return dict(out, still=mock.still_no_arm())


def cards(plan):
    """-> [(title, text)] of the parts and of the end, with their numbers"""
    kinds = pick.shots()["clips"]
    first = next((n for n, p in enumerate(plan["parts"]) if kinds.get(p["clip"], {}).get("kind") == "design"), None)
    if first is not None and not any("{hand}" in p["text"] for p in plan["parts"][first:]):
        raise SystemExit("The reel shows the newest design, and no card says that its jobs were done with {hand}")
    n = numbers()
    return [(p["title"].format(**n), p["text"].format(**n)) for p in (*plan["parts"], plan["end"])]


def cut(note, want):
    """-> (first second, length) of a clip. {"end": s}: the last s seconds. {"event": [a, b]}: from a before the first event to b after it.
    {"start": s}: the first s seconds. {"card": [a, b]}: from a before its end card to b after that one came. {"span": [a, b]}: from second a to second b."""
    (kind, value), = want.items()
    if kind in ("event", "card"):
        at = (note["event_at"] or [None])[0] if kind == "event" else note.get("card_at")
        if at is None:
            raise SystemExit(f"{note['clip']} has no {kind} to cut around")
        first = max(0., at - value[0])
        return first, min(note["seconds"], at + value[1]) - first
    if kind == "span":
        return value[0], min(note["seconds"], value[1]) - value[0]
    if kind not in ("end", "start"):
        raise ValueError(f"Unknown cut {want}")
    length = min(value, note["seconds"])
    return (note["seconds"] - length if kind == "end" else 0.), length


def cuts(note, want):
    """One cut, or several of the same clip one after the other. -> [(first second, length)]"""
    return [cut(note, x) for x in (want if isinstance(want, list) else [want])]


def title(name, text, last=False):
    from .draw import pill
    picture, draw = clip.canvas()
    pill(draw, 120, 230, "SIMULATED", 44, AMBER)
    y = put(draw, 120, 340, name, 84, bold=True, width=W - 240, most=2)
    put(draw, 120, y + 30, text, 50, GREY, width=W - 240, most=6 if last else 4)
    draw.rectangle((120, H - 150, 420, H - 142), fill=TEAL)
    draw.text((W - 120, H - 172), BY, font=face(34), fill=GREY, anchor="ra")
    return picture


def stamped(picture, note):
    """A frame of the reel: with the word SIMULATED where the clip itself has other words in that place"""
    if note.get("kind") != "design":
        return picture
    from .draw import pill
    out = Image.fromarray(picture)
    pill(ImageDraw.Draw(out), *STAMP, "SIMULATED", 38, AMBER)
    return out


def parts(plan):
    """-> ([(part, note, [(first, length), ...])], [(clip, why it is missing)])"""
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
            ready.append((p, note, cuts(note, p["cut"])))
    return ready, missing


def main(drop_missing=False, replace=False):
    plan = pick.shots()["reel"]
    commit, date = pick.fixed()
    ready, missing = parts(plan)
    for name, why in missing:
        print(f"{name}: {why}")
    if not ready or missing and not drop_missing:
        raise SystemExit(f"{len(missing)} of {len(plan['parts'])} clips are missing: no reel" + "; --drop-missing makes a short one" * bool(ready))
    total = sum(length for *_, pieces in ready for _, length in pieces) + sum(p.get("card_s", plan["card_s"]) for p, *_ in ready) + plan["end_s"]
    if not missing and not plan["least_s"] <= total <= plan["most_s"]:
        raise SystemExit(f"The reel would be {total:.0f} s long, the plan says {plan['least_s']} to {plan['most_s']} s: change the cuts in film/shots.json")
    name, said, words = plan["name"] + "-short" * bool(missing), [], cards(plan)
    told = [words[plan["parts"].index(p)] for p, *_ in ready] + [words[-1]]
    with clip.Writer(clip.free(SIM / f"{name}.mp4", replace)) as film:
        for (p, note, pieces), card in zip(ready, told):
            film.put(title(*card), round(p.get("card_s", plan["card_s"]) * FPS))
            for first, length in pieces:
                at, n = film.t, 0
                for picture in clip.frames(SIM / note["file"], first, length, (W, H)):
                    film.put(stamped(picture, note))
                    n += 1
                if abs(n - length * FPS) > 3:
                    raise SystemExit(f"{note['file']} gave {n} pictures for {length:.2f} s")
                said.append(dict(clip=p["clip"], sha256=note["sha256"], from_s=round(first, 2), length_s=round(n / FPS, 2), at_s=round(at, 2)))
        card_at = film.t
        film.put(title(*told[-1], last=True), round(plan["end_s"] * FPS))
    note = film.note(simulated=True, clip=name, kind="reel", picked=dict(commit=commit, date=date), parts=said, cards=[list(x) for x in told], numbers=numbers(), missing=[m for m, _ in missing], event_at=[], card_at=round(card_at, 2))
    print(json.dumps({k: note[k] for k in ("file", "seconds", "bytes", "missing")}))
