"""The counts of a claim that separate agents have checked, for the cards that show them beside the counts of the development set.

A film shows runs of the development set, on which the controllers were built. What a stranger may take home is another number: that of requests which nobody had run before.
It is read from the result file of the claim (score/results/*.json) every time and never typed in, and so are the hand of its runs and what the wrist with its force sensor weighs. ``read`` refuses a comparison that the claim did not win, and one that STATUS.md does not call
verified, with these very numbers. film/check.py reads it again behind every finished film, and film/proof.py counts the runs of the list (*.csv) once more.
"""
from functools import lru_cache
import json
import re

from score import verdict

from . import ROOT, words

BESIDE = dict(original="base", newest="candidate")          # what film/shots.json calls a side, and what the claim calls it
OLDER = "broad"                                             # the hand of these runs. Another one needs its own words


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
    """g of the part of the wrist that tilts: (with the force sensor as it is drawn, in the simulated robot)"""
    from hardware.hand import cell
    return round(cell.built()["pitching"]["g"]), round(cell.SIMULATED)


def read(path, controller="camera"):
    """The claim of the newest controller against the original one. -> dict(file, set, of, original, newest, ...)"""
    z = json.loads((ROOT / path).read_text())
    x = next((x for x in z["comparisons"] if x["controller"] == controller and x["against"] == "base"), None)
    if x is None or x["number"] not in z["stands"] or x["condition"] != "firstbuild" or x["by"] != "touch":
        raise SystemExit(f"{path} has no claim that stands for {controller} against the original controller")
    status = (ROOT / "STATUS.md").read_text()
    row = lambda name: next((re.findall(r"\d+", " ".join(line.split("|")[4:5])) for line in status.splitlines() if line.startswith(f"| {controller}, {name}")), [])
    told = [row(name)[:1] for name in ("original", "newest")]                        # the column of a first build
    if "**Verified gain, in simulation only:**" not in status or told != [[str(x["a"])], [str(x["b"])]]:
        raise SystemExit(f"STATUS.md does not call {x['a']} against {x['b']} of {x['n']} verified for {controller}: it says {told}")
    drawn, simulated = wrist()
    return dict(file=path, hand=older(*(h for b in z["batches"] for h in hands(b))), wrist_g=drawn, simulated_g=simulated, set=z["set"], batch=z["batches"][0], controller=controller, condition=x["condition"], of=x["n"], original=x["a"], newest=x["b"], limit_N=verdict.TOUCH_N)


def said(v):
    """The sentences of the cards. Every number in them comes from ``read``, and film/proof.py knows each of them."""
    return dict(head=f"The checked result: {v['of']} other requests that nobody had run before",
                note="Counted again, and a part of the runs repeated, by separate agents. The same errors as here",
                limits=["Simulated only, with an older hand than the one to be printed. No real robot has done any of this",
                        f"A light fingertip touch on the table, up to {v['limit_N']:.0f} N, is allowed: that is how the hand finds the table",
                        f"Each hand has a force sensor, and the simulated one is perfect. A real one is not. The part of the wrist that tilts weighs {v['wrist_g']} g as drawn, {v['simulated_g']} g in the simulation"])


def sentences(v):
    s = said(v)
    return [s["head"], s["note"], *s["limits"], *bars(v)]


def bars(v):
    """What stands beside the two bars."""
    return [f"original controller: {v['original']} of {v['of']}", f"newest controller: {v['newest']} of {v['of']}"]
