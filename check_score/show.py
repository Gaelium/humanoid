"""One line per run of a trick batch. python -m check_score.show BATCH [BATCH ...]"""
import json
from pathlib import Path
import sys

RESULTS = Path(__file__).resolve().parents[2] / "simq" / "results"


def main(names):
    for name in names:
        rows = {}
        for line in (RESULTS / f"{name}.jsonl").read_text().splitlines():
            x = json.loads(line)
            rows[x["job"]] = x
        for x in rows.values():
            if x["status"] != "done":
                print(name, x["status"], x["params"], x.get("error", "")[-300:])
                continue
            for r in x["record"]["runs"]:
                m = r["metrics"]
                s = m.get("observed") or {}
                force = [(z["phase"], z["start"], z["end"], round(z["peak_N"], 1), "ok" if z["deliberate"] else "acc") for z in s.get("touches", ())]
                print(r["request"]["index"], r["request"]["task"], r["condition"]["name"], json.dumps(r["options"]), "| touch %d delivered %d strict %d" % (
                    r["delivered_with_touch"], r["delivered"], r["strict"]), "|", r["cause"], r["events"], "| ended", m.get("ended"), "accident", s.get("accident_s"),
                    "retreat", m.get("retreat_mm") and round(m["retreat_mm"]), "free", m.get("free"), "open", m.get("open_result") and round(m["open_result"], 1),
                    "peak scrub", m.get("peak_scrub_N") and round(m["peak_scrub_N"], 1), "stroke", m.get("stroke_mm") and round(m["stroke_mm"]),
                    "feel", s.get("feel_N") and round(s["feel_N"], 1), "tip", s.get("tip_N") and round(s["tip_N"], 1), "n", s.get("touch_count"), force[:4],
                    (m.get("error") or "")[-120:].strip())


if __name__ == "__main__":
    main(sys.argv[1:])
