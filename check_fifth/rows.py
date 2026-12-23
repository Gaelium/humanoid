"""Fifth check, no simulation: base03 against base02 row by row, and my own verdict from the scan. Nothing of score/verdict.py, score/grazes.py is used.

    python -m check_fifth.rows
"""
from collections import Counter
import hashlib
import json
import os
from pathlib import Path

HOME = Path(os.environ["SIMQ_HOME"]) / "results"


def rows(name):
    last = {}
    for x in map(json.loads, (HOME / f"{name}.jsonl").read_text().splitlines()):
        last[x["job"]] = x
    return last


def runs(name):
    return {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for x in rows(name).values() for r in x["record"]["runs"]}


def flat(x, at=""):
    if isinstance(x, dict):
        return {k: v for n, y in x.items() for k, v in flat(y, f"{at}.{n}" if at else n).items()} or {at: {}}
    if isinstance(x, list):
        return {k: v for n, y in enumerate(x) for k, v in flat(y, f"{at}.{n}").items()} or {at: []}
    return {at: x}


def date(r, scan):
    """My own date. The monitor's first four looks in a row end at t; the contact that filled them reaches back over every pause of at most 20 ms."""
    was = r["metrics"]["observed"]["accident_s"]
    if was is None:
        return None
    spans = [(z["start"], z["end"]) for z in scan["kept"] if z["kind"] != "tip"] + [(z["start"], z["end"]) for z in r["metrics"]["observed"]["touches"] if not z["deliberate"]]
    at = first = was + .005             # the first of the four looks
    more = True
    if not any(a - 1e-4 <= first <= b + 1e-4 for a, b in spans):
        return was, "no span holds the first look"
    while more:
        more = False
        for a, b in spans:
            if a < at - 1e-9 and b >= at - .02 - 1e-6 and a <= at:
                at, more = a, True
    return min(was, round(at, 5)), None


def main():
    text = {n: hashlib.sha256((HOME / f"{n}.jsonl").read_bytes()).hexdigest()[:12] for n in ("base02", "base03")}
    old, new = runs("base02"), runs("base03")
    scan = {(z["controller"], z["index"], z["condition"]): z for x in rows("pkg2-r4graze").values() if x["status"] == "done" for z in x["record"]["grazes"]}
    print("files", text, "| rows", len(old), len(new), "same keys", old.keys() == new.keys(), "| params equal", all(a["params"] == b["params"] for a, b in zip(rows("base02").values(), rows("base03").values())))
    print("scan:", len(scan), "runs, final equal to base02 in", sum(z["final"] == old[k]["hashes"]["final"] for k, z in scan.items()), "| executed in base02", sum(r["executed"] for r in old.values()))
    for c in ("delivered_with_touch", "delivered", "strict"):
        print(f"{c}: {sum(r[c] for r in old.values())} -> {sum(r[c] for r in new.values())}, changed in {[k for k in old if old[k][c] != new[k][c]] or 'no row'} of {len(old)}")
    print("known firstbuild headline", *(sum(r["delivered_with_touch"] for k, r in z.items() if k[0] == "known" and k[2] == "firstbuild") for z in (old, new)))
    print("by controller and condition", {f"{a} {b}": [sum(r["delivered_with_touch"] for k, r in z.items() if (k[0], k[2]) == (a, b)) for z in (old, new)] for a, b in sorted({(k[0], k[2]) for k in old})})
    gone, came, other, moved = Counter(), Counter(), Counter(), set()
    for k in old:
        a, b = flat(old[k]), flat(new[k])
        gone.update(".".join(x.split(".")[:3]) for x in a.keys() - b.keys())
        came.update(".".join(x.split(".")[:2]) for x in b.keys() - a.keys())
        d = [x for x in a.keys() & b.keys() if a[x] != b[x]]
        other.update(d)
        moved.update([k] * bool(d))
    print("fields that went", dict(gone), "| fields that came", dict(came), "| values that changed", dict(other), "in", len(moved), "rows")
    # my own verdict: old headline, and no contact in the scan above 10 N by anything but a fingertip on the support
    hit = {k: [z for z in g["kept"] if z["kind"] != "tip" and z["peak_N"] > 10.] for k, g in scan.items()}
    cut = [k for k, g in scan.items() if any(n > 40 for w, n in g["number"].items() if w != "tip")]
    mine = {k: old[k]["delivered_with_touch"] and not hit.get(k) for k in old}
    print("scan lists that were cut, of other kinds than tip:", cut)
    print("my headline equals base03 in", sum(mine[k] == new[k]["delivered_with_touch"] for k in old), "of", len(old), "| runs with a hit", sum(map(bool, hit.values())), "| list of hits equal in",
          sum(len(hit[k]) == new[k]["metrics"]["hit_count"] and [(z["part"], z["thing"], z["start"], z["peak_N"]) for z in hit[k]][:60] == [(z["part"], z["thing"], z["start"], z["peak_N"]) for z in new[k]["metrics"]["hits"]] for k in scan if len(hit[k]) <= 60), "of", sum(len(z) <= 60 for z in hit.values()))
    dates, odd = {}, []
    for k, g in scan.items():
        z = date(old[k], g)
        if z:
            dates[k] = z[0]
            odd += [(k, z[1])] * bool(z[1])
    wrong = {k: (old[k]["metrics"]["observed"]["accident_s"], v, new[k]["metrics"]["observed"]["accident_s"]) for k, v in dates.items() if abs(v - new[k]["metrics"]["observed"]["accident_s"]) > 1e-9}
    shift = {k: old[k]["metrics"]["observed"]["accident_s"] - new[k]["metrics"]["observed"]["accident_s"] for k in dates}
    print("accidents", len(dates), "| none became one or the other way", sum((r["metrics"].get("observed") or {}).get("accident_s") is None for r in old.values()) == sum((r["metrics"].get("observed") or {}).get("accident_s") is None for r in new.values()))
    print("my date equals base03 in", len(dates) - len(wrong), "of", len(dates), "| not equal (old, mine, base03):", wrong, "| odd", odd)
    print("moved by more than 0", sum(v != 0 for v in shift.values()), "| more than 1 ms", sum(v > 1e-3 for v in shift.values()), "| more than 5 ms", sum(v > 5e-3 for v in shift.values()), "| more than 20 ms", sum(v > .02 for v in shift.values()), "| most", max(shift.items(), key=lambda z: z[1]))
    early = {k for k, zs in hit.items() if zs and old[k]["metrics"]["observed"]["accident_s"] is not None and min(z["start"] for z in zs) < old[k]["metrics"]["observed"]["accident_s"] - 1e-3}
    print("a hit above 10 N starts more than 1 ms before the old date:", len(early), "| of these the date moves in", len(early & {k for k, v in shift.items() if v}), "| either", len(early | {k for k, v in shift.items() if v}))
    for k in sorted(early - {k for k, v in shift.items() if v}):
        z = min(hit[k], key=lambda z: z["start"])
        print("   hit before the date, date not moved", k, "hit", z["start"], z["end"], z["part"], z["thing"], z["peak_N"], "date", new[k]["metrics"]["observed"]["accident_s"], new[k]["cause"])
    every = [z for zs in hit.values() for z in zs]
    print("hits", len(every), "| pressed for one step only", sum(z["pressed_ms"] == .25 for z in every), "| never seen by a look", sum(z["looks"] == 0 for z in every), "| never counted as a collision", sum(not z["counted"] for z in every), "| by kind", dict(Counter(z["kind"] for z in every)), "| highest", max(z["peak_N"] for z in every))
    print("one step only:", [(k, z["part"], z["thing"], z["peak_N"]) for k, zs in hit.items() for z in zs if z["pressed_ms"] == .25][:12])
    # forces split over pairs: runs that keep the headline but whose uncounted contacts near one another add up
    split = {}
    for k in scan:
        if new[k]["delivered_with_touch"] and (zs := [z for z in scan[k]["kept"] if z["kind"] != "tip"]):
            split[k] = max(sum(y["peak_N"] for y in zs if y["start"] <= z["end"] + 1e-6 and y["end"] >= z["start"] - 1e-6) for z in zs)
    print("runs with the headline and any forbidden contact but a fingertip's:", len(split), "| most the pairs can add up to at one time, N:", {k: round(v, 2) for k, v in split.items()})
    saved = json.loads((Path(__file__).resolve().parents[1] / "score/results/base03.json").read_text())
    print("score/results/base03.json:", len(saved["runs"]), "runs, verdicts equal to the batch in", sum(all(z[c] == new[z["controller"], z["index"], z["condition"]][c] for c in ("delivered_with_touch", "delivered", "strict", "cause", "events", "executed")) for z in saved["runs"]), "| table", [(z["controller"], z["condition"], z["with_touch"], z["n"]) for z in saved["table"] if z["rooms"] == "all"])


if __name__ == "__main__":
    main()
