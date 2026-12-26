"""What went wrong first in the runs that the injected errors spoil: delivered with touch without errors, not delivered with them.

    python -m score.why BATCH [BATCH ...] [--condition firstbuild] [--against none] [--out FILE]

Every such failure gets the group of the FIRST thing in time that went wrong, and its line shows all of them in order, because the first is often not the
only one. It reads records, also old ones, and runs nothing. A line ASSUMED is that of score/table.py.

    fingertip on table unfelt   a pad, strip or nose on the supporting surface that is no deliberate touch: above verdict.TOUCH_N, or for LONG seconds. Also a
                                deliberate touch above that limit
    hand on furniture           any other forbidden contact with something fixed: worktop, cabinet, panel, lip, shelf, rack
    hand on object              the same with the article or with one that stands beside it (neighbor0 is a canister), or the article was moved more than
                                press.MOVED_MM before the grip, or tipped over before it. Fingertips may touch the article, so such a push has no contact in the record. It
                                is dated at the grip, the latest it can have been, and at the tip if that came first
    lost grip                   the article wasn't held as planned after the grip began: the first loss of a run that ended with "slip", "acquire", "pair" or "drop",
                                or fingers of one hand that met on nothing
    wrong end place             nothing of all that, but the article didn't end where it should, or it was set down or let go elsewhere and pushed there (score/way.py)
    something else              the rest, a program that broke for example

A forbidden contact counts here as it does in the verdict: above verdict.HIT_N, however short, or for 20 ms (the accident of the record). "First" is no proof of a
cause: a hand 10 mm off can touch the cabinet lightly and lose the article for another reason.
"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re

from . import press, verdict
from .observe import TIP

GROUPS = ("fingertip on table unfelt", "hand on furniture", "hand on object", "lost grip", "wrong end place", "something else")
TABLE, ROOM, OBJECT, LOST, END, ELSE = GROUPS
LONG = .015             # s from the first to the last look of a contact that was seen at four ticks in a row
SUPPORT = ("surface", "draining_board", "basin")
# The names that robot/home_room.py gives to the parts of an article.
ARTICLE = re.compile(r"(bar|bottom|box_body|bristle|button|cap|foot|front|grip|handle|jar|long|neck|post|scoop|scour|short|sponge|stem|stock|toy|tray|wall)-?\d*")
FINGER = re.compile(r"[ab][lr](pad|strip|nose|tip|carrier)?|[ab]carrier")
LOSS, PLACE = {"slip", "acquire", "pair", "drop"}, {"place", "stable", "lift", "reorient", "open", "work", "slip", "drop"}


def place_of(part, thing, kind=None):
    """The group of a forbidden contact. ``kind`` as in score/grazes.py, or None when only the names are known."""
    if thing in SUPPORT and part[2:] in TIP:
        return TABLE
    if kind == "robot" or kind is None and FINGER.fullmatch(thing):
        return LOST if FINGER.fullmatch(part) and FINGER.fullmatch(thing) and part[0] == thing[0] else ELSE
    return OBJECT if kind == "article" or thing.startswith("neighbor") or ARTICLE.fullmatch(thing) else ROOM


def moments(r):
    """[(time, group, words)] of all that went wrong, in order."""
    m, at = r["metrics"], r["event_s"]
    seen, out, spans = m.get("observed") or {}, [], []
    grip = (seen.get("windows") or {}).get("grip")
    for z in seen.get("touches") or ():
        spans += [(z["start"], z["end"] + .3)] if not z["deliberate"] else []
        if z["peak_N"] > verdict.TOUCH_N or not z["deliberate"] and z["end"] - z["start"] >= LONG:
            out.append((z["start"], TABLE, f"{z['geom']} on the support, {z['peak_N']:.0f} N in {z['phase']}"))
    for z in m.get("hits") or ():
        spans.append((z["start"], z["end"] + .3))
        out.append((z["start"], place_of(z["part"], z["thing"], z["kind"]), f"{z['part']} on {z['thing']}, {z['peak_N']:.0f} N in {z['phase']}"))
    t, z = seen.get("accident_s"), m.get("accident")
    if t is not None and not any(a - .1 < t < b for a, b in spans):         # an accident that no touch or hit above explains
        if z:
            out.append((t, place_of(z["part"], z["thing"], z["kind"]), f"{z['part']} on {z['thing']}, {z['peak_N']:.0f} N, 20 ms or longer, in {z['phase']}"))
        elif pair := m.get("interference"):     # an old record: the first forbidden contact of the run, which need not be the one of the accident
            out.append((t, place_of(*pair), f"{pair[0]} on {pair[1]} by the old record, 20 ms or longer"))
    moved, tip = m.get("prior_mm") or 0., at.get("tip")
    if grip is not None and tip is not None and tip < grip:
        out.append((tip, OBJECT, "article tipped before the grip"))
    if grip is not None and moved > press.MOVED_MM:
        out.append((grip, OBJECT, f"article moved {moved:.0f} mm before the grip"))
    way = m.get("way") or {}
    if verdict.pushed(r):
        z, far = way["push"], max(way["pushed_mm"], way["slid_mm"], way["dragged_mm"])
        out.append((z["t"] if z else way["from_s"], END, f"scraped along something in {way['scrapes']} pieces of its way" if not z and way["scrapes"] > verdict.SCRAPES else
                    f"set down elsewhere and {'dragged' if not z or z['held'] else 'pushed'} {far:.0f} mm over its support" + (f" by {z['part']}" if z and z["part"] else "")))
    if verdict.far(r):
        out.append((seen["at_release"]["t"], END, f"let go {seen['at_release']['off_mm']:.0f} mm from its goal"))
    if verdict.bore(r):
        z = max(m["press"]["parts"].values(), key=lambda p: p["peak_N"])
        out.append((z["t"], ELSE, f"the {r['request']['task']} was pressed on its support with {verdict.tool_N(r):.0f} N in {z['phase']}"))
    lost = LOSS & set(r["events"])
    if lost:
        first = m.get("first_loss")
        out.append((first[0] if first else min(at.get(e, m.get("end_s", 0.)) for e in lost), LOST, f"not held as planned{f' in {first[1]}' if first else ''} ({', '.join(sorted(lost))})"))
    wrong = PLACE & set(r["events"])
    if wrong:
        off = m.get("end_mm")
        out.append((max(at.get(e, 0.) for e in wrong), END, f"end state wrong ({', '.join(sorted(wrong))}{'' if off is None else f', {off:.0f} mm off'})"))
    return sorted(out, key=lambda x: (x[0], GROUPS.index(x[1])))


def first(r):
    """-> (group, moments) of a run that failed."""
    if "broke" in r["metrics"] or not r["executed"]:
        return ELSE, [(0., ELSE, "refused: " + str(r["refusal"]) if not r["executed"] else "the program broke")]
    all_ = moments(r)
    return (all_[0][1], all_) if all_ else (ELSE, [(r["metrics"].get("end_s", 0.), ELSE, "events " + ", ".join(r["events"]))])


def spoiled(runs, condition="firstbuild", against="none"):
    """-> ([(run, group, moments)], how many the errors had a chance to spoil). ``runs``: of one or more batches."""
    from . import table
    at = defaultdict(dict)
    for r in runs:
        at[table.who(r), r["request"]["set"], r["request"]["index"]][r["condition"]["name"]] = r
    both = [z for z in at.values() if condition in z and against in z and z[against]["delivered_with_touch"]]
    return [(z[condition], *first(z[condition])) for z in both if not z[condition]["delivered_with_touch"]], len(both)


def main():
    from . import table
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--condition", default="firstbuild")
    ap.add_argument("--against", default="none", help="the condition without the errors")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    try:
        runs, _ = table.load(a.batches, table.ODD)
    except ValueError as error:
        raise SystemExit(str(error))
    out, taken = [], table.assumed(runs)
    for x in taken:
        print(f"ASSUMED: {x}")
    for who in sorted({table.who(r) for r in runs}):
        found, n = spoiled([r for r in runs if table.who(r) == who], a.condition, a.against)
        if not n:
            print(f"{who}: no request with {a.condition} and {a.against}")
            continue
        count = Counter(g for _, g, _ in found)
        print(f"{who}, simulated: {len(found)} of the {n} requests delivered with {a.against} fail with {a.condition}. What went wrong first: "
              + (", ".join(f"{g} {count[g]}" for g in GROUPS if count[g]) or "nothing"))
        for g in GROUPS:
            for r, _, all_ in sorted((x for x in found if x[1] == g), key=lambda x: x[0]["request"]["index"]):
                print(f"  {g:26s} {r['request']['task']} {r['request']['index']}: " + "; then ".join(f"{t:.2f} s {w}" for t, _, w in all_[:4]) + f"; and {len(all_) - 4} more" * (len(all_) > 4))
                out.append(dict(who=who, condition=a.condition, task=r["request"]["task"], index=r["request"]["index"], group=g, moments=[dict(t=t, group=k, what=w) for t, k, w in all_]))
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(dict(simulated=True, assumes=taken, failures=out), indent=1) + "\n")


if __name__ == "__main__":
    main()
