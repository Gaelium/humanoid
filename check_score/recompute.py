"""Independent recomputation of the verdicts of package 2, from raw events and metrics. Does not import score/verdict.py.

    python check_score/recompute.py BATCH [BATCH ...]     simq batches (../simq/results/BATCH.jsonl)
    python check_score/recompute.py csv                   the owner's 443 rows

Written from the owner text in CLAUDE.md and the gate limits in robot/home.py, not from score/verdict.py. End-state gates
are recomputed from the measured numbers (end_mm, tilt_deg, ...), not only read from the event list.
"""
from collections import Counter
import csv
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT.parent / "simq" / "results"
DISH = {"plate", "bowl"}
TURNED = {"cup", "mug", "plate", "bowl"}            # robot.home_layout.DISHES, checked in main
WIPE = {"scrubber", "palmbrush"}
LOADED = {"plate", "bowl", "spoon"}                 # fable.compare.LOADED, checked in main
LIMIT = 10.                                         # N per hand


def endstate(task, m):
    """Names of failed end-state gates from the numbers alone; None where a number is not in the record."""
    bad = set()
    if task in ("drawer", "cupboard"):
        if m["open_result"] < (120. if task == "drawer" else 24.):
            bad.add("open")
    else:
        if m["end_mm"] > 25.:
            bad.add("place")
        if m["tilt_deg"] > 12. or m["speed_m_s"] > .05 or m["supported_s"] < .25 - 1e-6:
            bad.add("stable")
        if task in TURNED and m["heading_deg"] > 10.:
            bad.add("reorient")
        if task in WIPE and (m["stroke_mm"] < 120. or m["peak_scrub_N"] > 30.):
            bad.add("work")
    if not m["free"]:
        bad.add("hands")                            # a pad still on the article in the last 0.3 s
    return bad


def touches(seen):
    """(all touches deliberate, highest peak of a deliberate one, first time) from the list and the phase record."""
    phases, stop = seen["phases"], seen["windows"]["stop"]
    spans = [(a[1], b[1]) for a, b in zip(phases, phases[1:] + [["", stop]]) if a[0].startswith("+feel")]
    good, rest = [], []
    for z in seen["touches"]:
        ok = any(a - 1e-6 <= z["start"] < b and z["end"] <= b + .3 + .0051 for a, b in spans)
        (good if ok else rest).append(z)
    return good, rest


def judge(r):
    """(with_touch, delivered, strict, cause, notes)"""
    m, ev, task, notes = r["metrics"], set(r["events"]), r["request"]["task"], []
    if not r["executed"]:
        return False, False, False, "seeing" if r["refusal"] == "not_seen" else "refusing", notes
    if ev & {"solver", "error"}:
        return False, False, False, "simulation", notes
    seen = m["observed"]
    bad = endstate(task, m)
    listed = ev & {"place", "stable", "reorient", "open", "work"}
    if listed != bad - {"hands"}:
        notes.append(f"events {sorted(listed)} against numbers {sorted(bad)}")
    if ("release" in ev) != (not m["free"] or m["retreat_mm"] < 60.):
        notes.append("release event against free and retreat")
    fell = seen["drop"] is not None
    right = not bad and "tip" not in ev and not fell
    delivered = right and "collision" not in ev
    good, rest = touches(seen)
    peak = max((z["peak_N"] for z in good), default=None)
    if peak != seen["feel_N"]:
        notes.append(f"deliberate peak {peak} against {seen['feel_N']}")
    touch = delivered or (right and bool(good) and seen["accident_s"] is None and peak <= LIMIT)
    load = task not in LOADED or (m.get("peak_N") is not None and m["peak_N"] <= 10.)
    strict = delivered and not ev and m["screen_mm"] >= 0. and load
    # The first accident cannot be later than the collision event of the old monitor, nor missing beside it.
    if "collision" in ev and not good and seen["accident_s"] != r["event_s"]["collision"]:
        notes.append(f"collision at {r['event_s']['collision']} but accident at {seen['accident_s']}")
    if "collision" not in ev and seen["accident_s"] is not None:
        notes.append("accident without a collision event")
    return touch, delivered, strict, "none" if delivered else why(r, m, ev, seen, bad, good, peak), notes


def why(r, m, ev, seen, bad, good, peak):
    """My own reading of the documented causes: what the first physical thing to go wrong was, and in which stage."""
    if m.get("pose") and not m["pose"]["meets"]:
        return "seeing"
    if m.get("interference") and m["interference"][1] in (m.get("unseen") or ()):
        return "seeing"
    w = seen["windows"]
    times = []
    if seen["drop"]:
        times.append(seen["drop"]["t"])
    if "tip" in ev:
        times.append(r["event_s"]["tip"])
    if "collision" in ev and seen["accident_s"] is not None:
        times.append(seen["accident_s"])
    if "collision" in ev and good and (peak > LIMIT or not times and not bad):
        times.append(min(z["start"] for z in good))
    if bad:
        if ev & {"park", "disturb"}:
            times.append(w["grip"] - 1e-3)          # the article or the base was not where the grasp needed it
        elif "acquire" in ev or m["first_loss"] and m["first_loss"][0] <= w["take"] + .15:
            times.append(w["grip"] + 1e-3)
        elif m["first_loss"] or ev & {"slip", "pair", "shared", "lift", "work", "open"} or moved(seen):
            times.append(w["release"] - 1e-3)
        else:
            times.append(w["release"] + 1e-3)
    t = min(times)
    return "reaching" if t < w["grip"] else "gripping" if t < w["take"] else "carrying" if t < w["release"] else "releasing"


def moved(seen):
    a = seen["at_release"] or {}
    return (a.get("off_mm") or 0.) > 25. or (a.get("tilt_deg") or 0.) > 12.


def batches(names):
    n = differ = noted = jobs = 0
    counts, short, steppers = Counter(), [], Counter()
    for name in names:
        last = {}
        for line in (RESULTS / f"{name}.jsonl").read_text().splitlines():
            x = json.loads(line)
            last[x["job"]] = x
        for x in last.values():
            jobs += 1
            if x["status"] != "done":
                print(name, "JOB", x["status"], x["params"], (x.get("error") or "")[-150:])
                continue
            for r in x["record"]["runs"]:
                n += 1
                mine = judge(r)
                theirs = tuple(r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause"))
                key = r["controller"], r["condition"]["name"]
                steppers[r["stepper"] if r["executed"] else "refused"] += 1
                counts[(*key, "n")] += 1
                for k, v in zip(("touch", "delivered", "strict"), mine):
                    counts[(*key, k)] += v
                if r["executed"] and r["metrics"].get("observed"):
                    s = r["metrics"]["observed"]
                    hard = [z for z in s["touches"] if z["peak_N"] > LIMIT]
                    if hard and r["delivered_with_touch"]:
                        short.append((name, r["request"]["index"], r["request"]["task"], r["condition"]["name"], [(z["phase"], round(z["end"] - z["start"], 3), round(z["peak_N"], 1)) for z in hard]))
                if mine[:4] != theirs:
                    differ += 1
                    print("DIFFERS", name, r["request"]["index"], r["request"]["task"], *key, "mine", mine[:4], "theirs", theirs, r["events"],
                          r["event_s"], r["metrics"].get("first_loss"), r["metrics"]["observed"]["accident_s"], r["metrics"]["observed"]["drop"], r["metrics"]["observed"]["windows"])
                if mine[4]:
                    noted += 1
                    print("NOTE", name, r["request"]["index"], r["request"]["task"], *key, mine[4])
    print(f"{n} runs from {jobs} jobs: {n - differ} equal in all four fields, {differ} differ, {noted} with an inconsistency; steppers {dict(steppers)}")
    for k in dict.fromkeys(k[:2] for k in counts):
        print("  ", *k, "with touch", counts[(*k, "touch")], "delivered", counts[(*k, "delivered")], "strict", counts[(*k, "strict")], "of", counts[(*k, "n")])
    print(len(short), "headline successes with a fingertip touch above the limit that was shorter than 20 ms:")
    for z in short:
        print("  ", *z)


def owner():
    rows = list(csv.DictReader(open(ROOT / "score" / "error_test_runs.csv")))
    strict = end = 0
    table = Counter()
    for x in rows:
        ev = set(x["events"].replace(";", " ").replace("|", " ").split())
        s = not ev
        right = not ev & {"place", "stable", "reorient", "open", "work", "release", "solver", "error", "drop"}  # tip apart, as in the CSV
        strict += s == (x["strict_pass"] == "1")
        end += right == (x["end_state_right"] == "1") or print("END STATE", x["task"], x["cell"], x["condition"], x["index"], sorted(ev), x["end_state_right"], x["end_mm"]) is not None
        if x["task"] not in ("drawer", "cupboard") and x["end_mm"] and (float(x["end_mm"]) > 25.) != ("place" in ev):
            print("PLACE", x)
        table[x["condition"], "n"] += 1
        table[x["condition"], "strict"] += s
        table[x["condition"], "delivered"] += right and not ev & {"collision", "tip"}
    print(f"{len(rows)} rows: strict equal to the CSV in {strict}, end state equal in {end}")
    for c in dict.fromkeys(k[0] for k in table):
        print(f"  {c:11s} strict {table[c, 'strict']} delivered {table[c, 'delivered']} of {table[c, 'n']}")


if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))
    from fable.compare import LOADED as loaded
    from robot.home_layout import DISHES
    assert set(DISHES) == TURNED and set(loaded) == LOADED, (DISHES, loaded)
    owner() if sys.argv[1] == "csv" else batches(sys.argv[1:])
