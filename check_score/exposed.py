"""How many recorded runs would the headline gain if the same motion were only named "+feel"? An upper bound from the records:
right end state, no drop or tip, a collision, and every fingertip touch at most 10 N with the first accident being such a touch.
Also: jobs without a result, and headline successes that hold a touch over the limit. python -m check_score.exposed BATCH ..."""
import json
from pathlib import Path
import sys

RESULTS = Path(__file__).resolve().parents[2] / "simq" / "results"


def main(names):
    n = failed = 0
    could, tip_only, hidden, single = [], [], [], []
    for name in names:
        for line in (RESULTS / f"{name}.jsonl").read_text().splitlines():
            x = json.loads(line)
            for r in (x["record"] or {}).get("runs", ()):
                n += 1
                if not r["executed"] or not r["metrics"].get("observed"):
                    continue
                s, ev = r["metrics"]["observed"], set(r["events"])
                tag = f"{name} {r['controller']} {r['condition']['name']} {r['request']['index']} {r['request']['task']} {r['request']['cell']}"
                peaks = [z["peak_N"] for z in s["touches"]]
                if r["delivered_with_touch"]:
                    if peaks:
                        hidden.append((tag, "strict" if r["strict"] else "delivered", round(max(peaks), 1), len(peaks), s["touches"][0]["phase"]))
                    continue
                failed += 1
                end = ev & {"place", "stable", "reorient", "open", "work", "tip", "solver", "error"} or "release" in ev and not r["metrics"]["free"] or s["drop"]
                if end or "collision" not in ev or not peaks:
                    continue
                first = any(abs(z["start"] - s["accident_s"]) <= .0301 for z in s["touches"])
                (could if max(peaks) <= 10. and first else tip_only).append((tag, round(max(peaks), 1), len(peaks), [(z["phase"], z["start"], z["end"]) for z in s["touches"][:3]], s["accident_s"], r["metrics"]["interference"]))
    late = same = 0
    for name in names:
        for line in (RESULTS / f"{name}.jsonl").read_text().splitlines():
            for r in (json.loads(line)["record"] or {}).get("runs", ()):
                s = r["metrics"].get("observed")
                if s:
                    at = dict(reversed(s["phases"])).get("Release")
                    same += at is not None and abs(at - s["windows"]["release"]) < .0051
                    late += 1
    print(f"phase Release began at the planned time in {same} of {late} executed runs")
    print(f"{n} runs, {failed} not delivered with touch")
    print(f"{len(could)} could gain by a name alone:", *could, sep="\n  ")
    print(f"{len(tip_only)} with a right end state and touches over 10 N or another first contact:", *tip_only, sep="\n  ")
    print(f"{len(hidden)} headline successes that did touch the support, never 20 ms on end:", *hidden, sep="\n  ")


if __name__ == "__main__":
    main(sys.argv[1:])
