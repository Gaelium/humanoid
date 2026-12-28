"""The counts of a claim that separate agents have checked, for the cards that show them beside the counts of the development set.

A film shows runs of the development set, on which the controllers were built. What a stranger may take home is another number: that of requests which nobody had run before.
It is read from the result file of the claim (score/results/*.json) every time and never typed in, and so is the hand of its runs. What the wrist with its force sensor weighs changes with every drawing, so no card gives the grams: ``heavier`` says how many times,
in words that stay true as long as they follow from the files of the hand. ``read`` refuses a comparison that the claim did not win, and one that STATUS.md does not call
verified, with these very numbers. film/check.py reads it again behind every finished film, and film/proof.py counts the runs of the list (*.csv) once more.
"""
from functools import lru_cache
import json
import re

from score import verdict

from . import ROOT, words

BESIDE = dict(original="base", newest="candidate")          # what film/shots.json calls a side, and what the claim calls it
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


def read(path, controller="camera"):
    """The claim of the newest controller against the original one. -> dict(file, set, of, original, newest, ...)"""
    z = json.loads((ROOT / path).read_text())
    x = next((x for x in z["comparisons"] if x["controller"] == controller and x["against"] == "base"), None)
    if x is None or x["number"] not in z["stands"] or x["condition"] != "firstbuild" or x["by"] != "touch":
        raise SystemExit(f"{path} has no claim that stands for {controller} against the original controller")
    status = (ROOT / "STATUS.md").read_text()
    row = lambda name: next((re.findall(r"\d+", " ".join(line.split("|")[4:5])) for line in status.splitlines() if line.startswith(f"| {controller}, {name}")), [])
    told = [row(name)[:1] for name in ("original", "newest")]                        # the column of a first build
    if "**Verified gain, in simulation only:**" not in " ".join(status.split()) or told != [[str(x["a"])], [str(x["b"])]]:
        raise SystemExit(f"STATUS.md does not call {x['a']} against {x['b']} of {x['n']} verified for {controller}: it says {told}")
    return dict(file=path, hand=older(*(h for b in z["batches"] for h in hands(b))), set=z["set"], batch=z["batches"][0], controller=controller, condition=x["condition"], of=x["n"], original=x["a"], newest=x["b"], limit_N=verdict.TOUCH_N)


def said(v):
    """The sentences of the cards. Every number in them comes from ``read``, and film/proof.py knows each of them."""
    return dict(head=f"The checked result: {v['of']} other requests that nobody had run before",
                note="Counted again, and a part of the runs repeated, by separate agents. The same errors as here",
                limits=["Simulated only, with an older hand than the one to be printed. No real robot has done any of this",
                        f"A light fingertip touch on the table, up to {v['limit_N']:.0f} N, is allowed: that is how the hand finds the table",
                        f"Each hand has a force sensor, and the simulated one is perfect. A real one is not. {heavier()}"])


def sentences(v):
    s = said(v)
    return [s["head"], s["note"], *s["limits"], *bars(v)]


def bars(v):
    """What stands beside the two bars."""
    return [f"original controller: {v['original']} of {v['of']}", f"newest controller: {v['newest']} of {v['of']}"]
