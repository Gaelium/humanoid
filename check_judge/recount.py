"""Counts base02 again from the raw result lines. Imports nothing from score/. Simulated runs only.

    python check_judge/recount.py RESULTS.jsonl TABLE.json
"""
from collections import Counter, defaultdict
import json
from math import sqrt
import sys

CONDITIONS = ("none", "tuned", "mid", "firstbuild")
CLAIM = {  # as given to this check, in the order of CONDITIONS
    ("with_touch", "known", "all"): (135, 124, 100, 72), ("with_touch", "camera", "all"): (93, 87, 75, 57),
    ("with_touch", "known", "familiar"): (75, 69, 58, 43), ("with_touch", "known", "unfamiliar"): (60, 55, 42, 29),
    ("with_touch", "camera", "familiar"): (69, 64, 55, 40), ("with_touch", "camera", "unfamiliar"): (24, 23, 20, 17),
    ("strict", "known", "all"): (134, 120, 94, 59), ("strict", "camera", "all"): (92, 85, 70, 41),
    ("delivered", "known", "all"): (135, 124, 100, 72), ("delivered", "camera", "all"): (93, 87, 75, 57)}
FIELD = dict(with_touch="delivered_with_touch", delivered="delivered", strict="strict")


def wilson(k, n, z=1.959963984540054):
    p, q = k / n, z * z / n
    mid, half = (p + q / 2) / (1 + q), z * sqrt(p * (1 - p) / n + q / (4 * n)) / (1 + q)
    return max(0., mid - half), min(1., mid + half)


def own_flags(r):
    """The end state and accidents again from the raw numbers in the row (measured by the scorer, thresholds typed from BENCHMARKS.md)."""
    if not r["executed"]:
        return False
    m, e, task = r["metrics"], set(r["events"]), r["request"]["task"]
    if task == "drawer":
        end = m["open_result"] >= 120.
    elif task == "cupboard":
        end = m["open_result"] >= 24.
    else:
        end = m["end_mm"] <= 25. and m["tilt_deg"] <= 12. and m["speed_m_s"] <= .05 and m["supported_s"] >= .25 - 1e-6
        if task in ("cup", "mug", "bowl", "plate"):
            end = end and m["heading_deg"] <= 10.
        if task in ("scrubber", "palmbrush"):
            end = end and m["stroke_mm"] >= 120. and m["peak_scrub_N"] <= 30.
    seen = m.get("observed") or {}
    return bool(end and m["free"] and not e & {"collision", "tip", "solver", "error", "schedule"} and not seen.get("drop"))


def main():
    rows, jobs = [], [json.loads(x) for x in open(sys.argv[1]) if x.strip()]
    out = print
    out("lines", len(jobs), "status", dict(Counter(x["status"] for x in jobs)), "attempts", dict(Counter(x["attempt"] for x in jobs)))
    out("commits", dict(Counter(x["commit"] for x in jobs)), "entries", dict(Counter(x["entry"] for x in jobs)), "native", dict(Counter(x["native"] for x in jobs)))
    out("job keys distinct", len({x["key"] for x in jobs}), "param sets", dict(Counter(json.dumps({k: v for k, v in x["params"].items() if k not in ("index",)}, sort_keys=True) for x in jobs)))
    for x in jobs:
        got = x["record"]["runs"]
        assert [r["condition"]["name"] for r in got] == list(CONDITIONS) == x["params"]["conditions"]
        for r in got:
            assert r["request"]["index"] == x["params"]["index"] and r["controller"] == x["params"]["controller"]
            rows.append(r)
    out("runs", len(rows), "steppers", dict(Counter((r["stepper"], r["executed"]) for r in rows)), "options", dict(Counter(json.dumps(r["options"]) for r in rows)),
        "start/offset/legacy", dict(Counter((r["request"]["start"], r["request"]["offset"], r["request"]["legacy"]) for r in rows)))
    seen = Counter((r["controller"], r["condition"]["name"], r["request"]["index"]) for r in rows)
    out("distinct controller x condition x request", len(seen), "most often", max(seen.values()))
    want = {(c, n, i) for c in ("known", "camera") for n in CONDITIONS for i in range(150)}
    out("missing", len(want - set(seen)), "extra", len(set(seen) - want))
    # the set itself: 15 tasks x 5 x 2, no request twice
    data = json.load(open("score/scenes/dev150.json"))
    cases = data["cases"]
    fam = lambda c: "familiar" if c["cell"] in ("same", "item") else "unfamiliar"
    out("dev150 cases", len(cases), "per task and room", dict(Counter(Counter((c["task"], fam(c)) for c in cases).values())), "tasks", len({c["task"] for c in cases}))
    out("cells", dict(Counter(c["cell"] for c in cases)))
    out("distinct seeds", len({c["seed"] for c in cases}), "distinct rooms", len({json.dumps(c["room"], sort_keys=True) for c in cases}),
        "distinct rooms without labels", len({json.dumps({k: v for k, v in c["room"].items() if k not in ("room_id", "item_id")}, sort_keys=True) for c in cases}))
    out("seed range", min(c["seed"] for c in cases), max(c["seed"] for c in cases))
    bad = [r["request"]["index"] for r in rows if (r["request"]["task"], r["request"]["cell"], r["request"]["seed"]) !=
           (cases[r["request"]["index"]]["task"], cases[r["request"]["index"]]["cell"], cases[r["request"]["index"]]["seed"])
           or r["request"]["familiar"] != (fam(cases[r["request"]["index"]]) == "familiar")]
    out("rows whose task, cell, seed or room kind differ from the set", len(bad))
    known_room = {(r["request"]["index"], r["hashes"].get("room")) for r in rows}
    out("distinct room hashes", len({h for _, h in known_room}), "of", len(known_room), "request-hash pairs")
    # refusals
    ref = [r for r in rows if not r["executed"]]
    out("not executed", len(ref), dict(Counter((r["controller"], "familiar" if r["request"]["familiar"] else "unfamiliar", r["refusal"], r["cause"]) for r in ref)))
    out("not executed but counted as anything", sum(bool(r["delivered"] or r["strict"] or r["delivered_with_touch"]) for r in ref))
    per = defaultdict(set)
    for r in ref:
        per[r["controller"], r["request"]["index"]].add(r["condition"]["name"])
    out("refused requests that are refused in fewer than 4 conditions", sum(len(v) < 4 for v in per.values()), "of", len(per))
    # cells
    def cell(field, controller, rooms, condition, task=None):
        part = [r for r in rows if r["controller"] == controller and r["condition"]["name"] == condition and (rooms == "all" or r["request"]["familiar"] == (rooms == "familiar"))
                and task in (None, r["request"]["task"])]
        return sum(r[FIELD[field]] for r in part), len(part), part
    wrong = 0
    for (field, controller, rooms), claim in CLAIM.items():
        mine = [cell(field, controller, rooms, n)[:2] for n in CONDITIONS]
        ok = tuple(k for k, _ in mine) == claim
        wrong += not ok
        out(f"{field:11s}{controller:7s}{rooms:11s}", " ".join(f"{k}/{n} [{100 * wilson(k, n)[0]:.1f},{100 * wilson(k, n)[1]:.1f}]" for k, n in mine), "=claim" if ok else f"CLAIM {claim}")
    out("claimed lines that differ", wrong, "of", len(CLAIM))
    for rooms in ("familiar", "unfamiliar"):
        for controller in ("known", "camera"):
            out("strict", controller, rooms, [cell("strict", controller, rooms, n)[0] for n in CONDITIONS])
    # against the published table
    table = json.load(open(sys.argv[2]))
    diff, compared = [], 0
    for z in table["table"]:
        parts = [(None, z)] + list(z["tasks"].items())
        for task, y in parts:
            for field in FIELD:
                k, n, part = cell(field, z["controller"], z["rooms"], z["condition"], task)
                compared += 1
                if (k, n) != (y[field], y["n"]):
                    diff.append((z["controller"], z["condition"], z["rooms"], task, field, (k, n), (y[field], y["n"])))
            k, n, part = cell("with_touch", z["controller"], z["rooms"], z["condition"], task)
            compared += 2
            if any(abs(a - b) > 6e-5 for a, b in zip(wilson(k, n), y["wilson95"])):
                diff.append((z["controller"], z["condition"], z["rooms"], task, "wilson", wilson(k, n), y["wilson95"]))
            if dict(Counter(r["cause"] for r in part if not r["delivered_with_touch"])) != y["causes"]:
                diff.append((z["controller"], z["condition"], z["rooms"], task, "causes"))
    out("table numbers compared", compared, "different", len(diff), diff[:5])
    out("rows of the table file", len(table["runs"]))
    index = {(r["controller"], r["condition"]["name"], r["request"]["index"]): r for r in rows}
    out("its rows that differ from the raw rows", sum(any(z[k] != index[z["controller"], z["condition"], z["index"]][k] for k in ("executed", "delivered_with_touch", "delivered", "strict", "cause", "refusal", "events")) or
        z["final"] != index[z["controller"], z["condition"], z["index"]]["hashes"].get("final") for z in table["runs"]))
    # by task and room
    out("\nwith touch by task: familiar/5 + unfamiliar/5, known none tuned mid firstbuild | camera the same")
    for task in dict.fromkeys(c["task"] for c in cases):
        out(f"{task:10s}", " | ".join("  ".join(f"{cell('with_touch', c, 'familiar', n, task)[0]}+{cell('with_touch', c, 'unfamiliar', n, task)[0]}" for n in CONDITIONS) for c in ("known", "camera")))
    out("\ncauses of runs that miss the headline")
    for c in ("known", "camera"):
        for rooms in ("familiar", "unfamiliar"):
            for n in CONDITIONS:
                out(f"{c:7s}{rooms:11s}{n:11s}", dict(Counter(r["cause"] for r in cell("with_touch", c, rooms, n)[2] if not r["delivered_with_touch"]).most_common()))
        out(c, "all", dict(Counter(r["cause"] for r in rows if r["controller"] == c and not r["delivered_with_touch"]).most_common()))
    # own reading of the raw numbers in every row
    off = [r for r in rows if own_flags(r) != r["delivered_with_touch"]]
    out("\nown flags against delivered_with_touch over all rows: differ in", len(off), "of", len(rows))
    for r in off:
        out(" ", r["controller"], r["condition"]["name"], r["request"]["index"], r["request"]["task"], "own", own_flags(r), "row", r["delivered_with_touch"], r["events"], r["cause"])
    out("delivered != with touch", sum(r["delivered"] != r["delivered_with_touch"] for r in rows), "| touches seen", sum(bool((r["metrics"].get("observed") or {}).get("touch_count")) for r in rows),
        "| deliberate", sum((r["metrics"].get("observed") or {}).get("feel_N") is not None for r in rows))
    out("events among delivered with touch", dict(Counter(e for r in rows if r["delivered_with_touch"] for e in r["events"])))
    out("strict but not with touch", sum(r["strict"] and not r["delivered_with_touch"] for r in rows))


main()
