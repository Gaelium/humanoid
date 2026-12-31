"""Several requests, each played by two controllers side by side, and the card with the counts of a claim that separate agents have checked.

All runs start together. Both runs of a request are seen from the same place, chosen by the rule of film/view.py for the two of them.
"""
from PIL import Image, ImageDraw

from rig import record as records

from . import MUJOCO, claim, clip, draw, view, words
from .clip import GREEN, GREY, H, INK, RED, TEAL, W, WHITE, face, put

COLUMNS, GAP = 2, 16                # pairs beside each other, and px between them
TOP, FOOT, NAME = 128, 116, 42      # px of the lines above, of those below, and of the name over a pair
FACES = 38                          # px, the height of a bar
PLACES = (610, 760), (1020, 1160), (1422, 1562)         # px from left to right of the bars for all rooms, familiar ones and unfamiliar ones


def once(verified, small):
    """The small sentences without those that the checked claim says in larger letters: how hard its controller grips is told once."""
    return [x for x in small if x.rstrip(".") not in claim.sentences(verified)]


def says(heads, verified, small):
    """All that this card says, for the note beside the film: film/check.py asks whether something is missing"""
    return [x[0] for x in heads] + claim.sentences(verified) + once(verified, small)


def result(last, heads, verified, small):
    """The card at the end: how the runs in the pictures went, and below it, by a name of its own, the checked claim with its limits. heads: (text, size, colour), small: sentences"""
    small = once(verified, small)
    for step, more in ((1.2, 4), (1.1, 1)):             # the small sentences closer together where there are many, as with plant/candidate8.py
        _, y = card(last, heads, verified, small, 0, step, more)
        if y <= H - 12:
            return card(last, heads, verified, small, min(40, (H - 30 - y) // 6), step, more)[0]
    raise ValueError(f"The card with the checked claim is {y} px high")


def level(d, heads, width):
    """The heads below the first large one in letters of one size: a line each if they fit, else two. -> (size, lines)"""
    for most in (1, 2):
        try:
            return min([clip.lines(d, text, size, width, most=most)[1] for text, size, _ in heads if size <= 44], default=44), most
        except ValueError:
            if most == 2:
                raise


def card(last, heads, verified, small, gap, step=1.2, more=4):
    """gap: px more at each of the six places where one thing ends. step, more: how far the lines and the ends of the small sentences are apart. -> (picture, the y below the last line)"""
    dark = Image.new("RGB", (W, H), INK)
    dark.paste(last.crop((0, 0, W, TOP)), (0, 0))
    d, x, y, s = ImageDraw.Draw(dark), 90, 146 + gap, claim.said(verified)
    same, most = level(d, heads, W - 2 * x)
    for text, size, color in heads:
        y = put(d, x, y, text, size if size > 44 else same, color, size > 44, width=W - 2 * x, most=most, step=1.2) + 2
    y += 12 + gap // 2
    d.rectangle((x, y, W - x, y + 3), fill=TEAL)
    y = put(d, x, y + 18 + gap // 2, s["head"] + ".", 40, TEAL, True, width=W - 2 * x) + gap // 2
    for name, (left, right) in zip(("all rooms", "familiar rooms", "unfamiliar rooms"), PLACES):
        d.text((left, y), name, font=face(clip.LEAST), fill=GREY)
    y += 28
    for side, color in zip(claim.SIDES, (GREY, "#5f8fa0", TEAL)):
        y += 7
        d.text((x, y - 2), claim.CALLED[side], font=face(34, True), fill=WHITE)
        for (left, right), (n, of) in zip(PLACES, ([verified[side], verified["of"]], *verified["rooms"][side])):
            d.rounded_rectangle((left, y, right, y + FACES), radius=8, fill="#2c4656")
            d.rounded_rectangle((left, y, left + round((right - left) * n / of), y + FACES), radius=8, fill=color)
            d.text((right + 12, y - 3), f"{n} of {of}", font=face(36, True), fill=color)
        y += FACES + gap // 4
    y = put(d, x, y + 9, s["note"] + ".", 28, GREY, width=W - 2 * x) + 10 + gap
    for text in s["limits"]:
        d.ellipse((x + 2, y + 15, x + 14, y + 27), fill=clip.AMBER)
        y = put(d, x + 34, y, text + ".", 32, WHITE, width=W - 2 * x - 34, most=2) + 4 + gap // 4
    y += 8 + gap
    for text in small:
        y = put(d, x, y, text, clip.LEAST, GREY, width=W - 2 * x, most=3, step=step) + more
    return dark, y


def film(takes, refs, out, speed=1., watch=None, stills=None):
    """takes: the two runs of the first request, then those of the next one, and so on"""
    both = [*zip(takes[::2], takes[1::2])]
    for a, b in both:
        a, b = a["record"], b["record"]
        if any(a["request"][k] != b["request"][k] for k in records.IDENTITY) or a["condition"] != b["condition"]:
            raise SystemExit("A pair shows two runs of the same request under the same errors")
    labels = [r["label"] for r in refs[:2]]
    if len(takes) % 2 or any([r["label"] for r in refs[n:n + 2]] != labels for n in range(0, len(refs), 2)) or len({(z["record"]["controller"], z["record"]["condition"]["name"]) for z in takes}) != 1:
        raise SystemExit("This film shows the same two versions of one controller under the same errors, one pair after the other")
    rows = -(-len(both) // COLUMNS)
    wide, high = (W - GAP * (COLUMNS - 1)) // COLUMNS, (H - TOP - FOOT) // rows
    size = (wide - 8) // 4 * 2, (high - NAME - 6) // 2 * 2
    end, tiles, cams = max([3., *(z.end for z in takes if z["record"]["executed"])]), [], []
    clock = draw.Clock(end, speed)
    times = [t for t, _ in clock]
    keep = None if stills is None else {min(round(s * clip.FPS), len(times) - 1) for s in stills}
    for pair in both:
        cam, seen, tried = view.choose(pair, size[0] / size[1], low=.2)
        cams.append(dict(azimuth=cam.azimuth, elevation=cam.elevation, distance=round(cam.distance, 3), seen=round(seen, 3), tried=tried))
        tiles += [draw.Tile(take, cam, size, times, speed, watch, keep) for take in pair]
    r0 = takes[0]["record"]
    title = f"{len(both)} household tasks, before and after"
    left, right = (words.sees(z["record"]) for z in takes[:2])         # the newer version may take more pictures than the older one
    second = f"Left: {labels[0]}. Right: {labels[1]}. " + (f"Both {words.sees(r0, True)}" if left == right else f"Left {left}, right {right}") + f", {words.errors(r0['condition'], True)}"

    def frame(t, still):
        picture, d = clip.canvas()
        draw.header(d, title, second, draw.speed_text(speed), f"{t:4.1f} s")
        over = [[0, 0], [0, 0]]
        for k, (a, b) in enumerate(zip(tiles[::2], tiles[1::2])):
            x, y, r = k % COLUMNS * (wide + GAP), TOP + k // COLUMNS * high, a.take["record"]
            end = put(d, x + 4, y + 2, words.TASKS[r["request"]["task"]], 28, WHITE, True, width=wide - 260)
            d.text((x + wide - 6, y + 6), words.room(r), font=face(26), fill=GREY, anchor="ra")
            for n, tile in enumerate((a, b)):
                left, low = x + n * (size[0] + 8), y + NAME
                image, color, done = tile.at(t)
                over[n][not tile.take["record"]["delivered_with_touch"]] += done
                picture.paste(image, (left, low))
                d.rectangle((left - 1, low - 1, left + size[0], low + size[1]), outline=color if color != WHITE else "#2c4656", width=3)
                draw.pill(d, left + 6, low + 6, labels[n].split()[0], 26, INK, (GREY, TEAL)[n], pad=8)
        for n, (good, bad) in enumerate(over):
            x, name = n * (wide + GAP) + 24, labels[n].split()[0]
            x = d.textlength(name + "   ", font=face(36, True)) + put_at(d, x, H - FOOT + 10, name, (GREY, TEAL)[n])
            for text, color in ((f"{good} delivered", GREEN), (f"{bad} failed", RED), (f"{len(both) - good - bad} running", GREY)):
                put_at(d, x, H - FOOT + 10, text, color)
                x += d.textlength(text + "   ", font=face(36, True))
        put(d, 24, H - 44, f"The green rings are the goals, drawn into the picture. Replays in MuJoCo {MUJOCO} of recorded runs, not a real robot.", 28, GREY, width=W - 48)
        return picture

    heads = [(f"{name[:1].upper()}{name[1:]}: {sum(z['record']['delivered_with_touch'] for z in takes[n::2])} of these {len(both)} delivered, {refs[n]['count'][0]} of the first {refs[n]['count'][1]} requests{words.apart((refs[n].get('rooms') or {}).get('count'), True)}", 36, (GREY, WHITE)[n]) for n, name in enumerate(labels)]
    source = " and ".join(f"{refs[n]['batch']}, commit {takes[n]['commit'][:9]}" for n in (0, 1))
    small = [x + "." for x in (*words.assumed(takes[1]["record"]), f"These are the first {len(both)} requests of the set, failures too. {(words.tuned(takes) + '. ').lstrip('. ')}Replays in MuJoCo {MUJOCO} that end in the same states as the {draw.ran(refs)} runs of batches {source}")]
    return draw.roll(out, clock, frame, lambda last: result(last, heads, refs[0]["verified"], small), watch, stills, cameras=cams, last_s=3., card_s=draw.reading(says(heads, refs[0]["verified"], small), draw.RESULT_S), card_says=says(heads, refs[0]["verified"], small))


def put_at(d, x, y, text, color):
    d.text((x, y), text, font=face(36, True), fill=color)
    return x