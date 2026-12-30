"""The counts of a claim that separate agents have checked, for the cards that show them beside the counts of the development set.

A film shows runs of the development set, on which the controllers were built. What a stranger may take home is another number: that of requests which nobody had run before.
It is read from the result file of the claim (score/results/*.json) every time and never typed in, and so is the hand of its runs. What the wrist with its force sensor weighs changes with every drawing, so no card gives the grams: ``heavier`` says how many times,
in words that stay true as long as they follow from the files of the hand. ``read`` refuses a comparison that the claim did not win, and one that STATUS.md does not call
verified, with these very numbers in its first table. film/check.py reads it again behind every finished film, and film/proof.py counts the runs of the list (*.csv) once more.
"""
import csv
from functools import lru_cache
import json
import re

from score import verdict

from . import ROOT, words

SIDES = dict(original=("base", "base"), earlier=("round4", "p3h-r4"), newest=("candidate", "p3j-r6"))        # the bars of the card: what the claim calls a side, and the name in backticks that its row has in STATUS.md
CALLED = dict(original="original controller", earlier="earlier checked controller", newest="newest checked controller")         # "newest" alone would be wrong: plant/candidate7.py is newer, and nobody has checked it
ROOMS = dict(same=True, item=True, room=False, both=False)      # the column cell of the list: is the room a familiar one? (score/sets.py: the object, the room or both are new)
OLDER = "broad"                                             # the hand of these runs. Another one needs its own words
SEVERAL = 3, 10                                             # "several times as heavy" is said from this many times up to less than that many: twice is not several, and ten times would be said too little
GRAMS = re.compile(r"Each hand has a force sensor, .* weighs (\d+) g as drawn, (\d+) g (?:here|in the simulation)")          # the cards drawn before 28 December 2026


@lru_cache(maxsize=None)
def hands(batch):
    """The hands of all runs of a finished list, from its rows"""
    from . import pick
    with open(pick.table_path(batch)) as rows:
        return tuple(sorted({x for row in rows for x in re.findall(r'"body": ?"\w+", ?"hand": ?"(\w+)"', row)}))


def older(*seen):
    """Were all these runs made with the older simulated hand, and is that not the one that film/shots.json calls the newest design? Else the words of the cards would be wrong."""
    from . import pick
    if {*seen} != {OLDER} or pick.shots()["who"]["new"]["hand"] == OLDER:
        raise SystemExit(f"The cards say that these runs have an older hand than the one to be printed, and they have {', '.join(sorted({*seen})) or 'none'}: film/claim.py needs other words")
    return OLDER


def wrist():
    """g of the part of the wrist that tilts: (with the force sensor as it is drawn, in the simulated robot). SystemExit when the files of the hand don't say it: then the fault is theirs and not that of a film."""
    from hardware.hand import cell
    try:
        drawn = cell.built()["pitching"]["g"]
    except (OSError, ValueError, KeyError, TypeError):
        drawn = None
    if not isinstance(drawn, (int, float)) or not drawn > 0.:
        raise SystemExit(f"hardware/hand/manifest.json gives no weight for the part of the wrist that tilts (wrist, pitching, g{'' if drawn is None else f': {drawn!r}'}), and the cards compare that weight with the simulated one")
    return float(drawn), float(cell.SIMULATED)


def heavier():
    """What the cards say of that weight, without a number. Else, once it is not true any more, the words would be wrong."""
    drawn, simulated = wrist()
    if not SEVERAL[0] <= drawn / simulated < SEVERAL[1]:
        raise SystemExit(f"The cards say that the wrist as designed is several times as heavy as in the simulation, and it is {drawn:g} g against {simulated:g} g, not from {SEVERAL[0]} up to less than {SEVERAL[1]} times: film/claim.py needs other words")
    return "As designed, the tilting part of the wrist is several times as heavy as simulated"           # not "as drawn": a stranger takes that for the drawing that he sees


def missing(x, texts):
    """[] when one of the texts of a finished card says x. An older card gives the wrist in grams instead, and that is true for as long as they are the grams of today."""
    if any(x in text for text in texts):
        return []
    grams = x.startswith("Each hand has a force sensor") and next(filter(None, map(GRAMS.search, texts)), None)
    if not grams:
        return [f"its card does not say: {x}"]
    told, now = tuple(map(int, grams.groups())), tuple(map(round, wrist()))
    return [f"its card gives the wrist {told[0]} g as drawn and {told[1]} g in the simulation, today it is {now[0]} g and {now[1]} g. Drawn again, it gives no number"] * (told != now)


def table(apart=False):
    """The first table of STATUS.md, the one with the scores of the newest claim: {name in backticks: {column: the first number there}}. What stands in later tables says nothing here. apart: the two numbers in brackets behind
    it instead, familiar and unfamiliar rooms, where a cell has them."""
    rows, begun = [], False
    for line in (ROOT / "STATUS.md").read_text().splitlines():
        if line.startswith("|"):
            begun = True
            rows.append([x.replace("*", "").strip() for x in line.strip().strip("|").split("|")])
        elif begun:
            break
    head = rows[0] if rows else []
    got = (lambda x: (n := re.match(r"\d+ \((\d+) \+ (\d+)\)", x)) and [int(n[1]), int(n[2])]) if apart else lambda x: (n := re.match(r"\d+", x)) and int(n[0])
    return {name[1]: {column: n for column, x in zip(head[1:], row[1:]) if (n := got(x)) is not None} for row in rows[2:] if (name := re.search(r"`([\w-]+)`", row[0]))}


def rooms(path, controller):
    """{side of the cards: [[delivered, of] in familiar rooms, [delivered, of] in unfamiliar ones]} as a first build, from the rows of the list beside the result file"""
    out = {k: [[0, 0], [0, 0]] for k in SIDES}
    with open((ROOT / path).with_suffix(".csv")) as rows:
        for r in csv.DictReader(rows):
            for k, (side, _) in SIDES.items():
                if (r["side"], r["controller"], r["condition"]) == (side, controller, "firstbuild"):
                    z = out[k][not ROOMS[r["cell"]]]
                    z[0], z[1] = z[0] + int(r["delivered_with_touch"]), z[1] + 1
    return out


def read(path, controller="camera"):
    """The claim of the newest checked controller against the original one and against the one before it, all on the same requests as a first build. -> dict(file, sets, of, original, earlier, newest, rooms, ...)"""
    if controller != "camera":
        raise SystemExit(f"{path} has no claim for {controller}: it is about the controller that sees")
    z, found = json.loads((ROOT / path).read_text()), {}
    for x in z["comparisons"]:
        if x["condition"] == "firstbuild" and x["by"] == "touch" and x["rooms"] == "all" and x["number"] in z["stands"]:
            found[x["against"]] = x
    against = [found.get(SIDES[k][0]) for k in ("original", "earlier")]
    if None in against or len({(x["b"], x["n"]) for x in against}) != 1:
        raise SystemExit(f"{path} has no claim that stands for a first build against {SIDES['original'][0]} and {SIDES['earlier'][0]}")
    (old, before), n = against, against[0]["n"]
    counts, page = dict(original=old["a"], earlier=before["a"], newest=old["b"]), table()
    told = {k: page.get(name, {}).get("First build") for k, (_, name) in SIDES.items()}
    if "**Verified gain, in simulation only:**" not in " ".join((ROOT / "STATUS.md").read_text().split()) or told != counts:
        raise SystemExit(f"STATUS.md does not call {', '.join(f'{v} ({k})' for k, v in counts.items())} of {n} verified as a first build: its first table says {told}")
    by, page = rooms(path, controller), table(apart=True)
    if any([sum(x) for x in zip(*by[k])] != [counts[k], n] or page.get(SIDES[k][1], {}).get("First build", [x[0] for x in by[k]]) != [x[0] for x in by[k]] for k in SIDES):
        raise SystemExit(f"The counts by rooms do not fit together: the list of {path} says {by}, its result {counts} of {n}, and STATUS.md {page}")
    return dict(file=path, hand=older(*(h for b in z["batches"] for h in hands(b))), sets=z["sets"], batches=z["batches"], controller=controller, condition="firstbuild", of=n, **counts, rooms=by, limit_N=verdict.TOUCH_N)


def said(v):
    """The sentences of the cards. Every number in them comes from ``read`` or from the code that the controller ran, and film/proof.py knows each of them."""
    return dict(head=f"The checked result: {v['of']} other requests that nobody had run before",
                note="Counted again, and a part of the runs repeated, by separate agents. The same errors as here",
                limits=["Simulated only, with an older hand than the one to be printed. No real robot has done any of this", words.ASSUMED["force"],
                        f"A light fingertip touch on the table, up to {v['limit_N']:.0f} N, is allowed: that is how the hand finds the table",
                        f"Each hand has a force sensor, and the simulated one is perfect. A real one is not. {heavier()}"])


def sentences(v):
    s = said(v)
    return [s["head"], s["note"], *s["limits"], *bars(v)]


def bars(v):
    """What stands beside the three bars: the whole count, and the same by rooms, because nearly all that still fails is in unfamiliar ones."""
    return [f"{CALLED[k]}: {v[k]} of {v['of']}{words.apart(v['rooms'][k])}" for k in SIDES]
