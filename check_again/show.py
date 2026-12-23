"""One line per run of a trick batch. python -m check_again.show BATCH_OR_FILE [...]"""
import json
from pathlib import Path
import sys

RESULTS = Path(__file__).resolve().parents[2] / "simq" / "results"


def last(name):
    path, rows = Path(name) if Path(name).is_file() else RESULTS / f"{name}.jsonl", {}
    for line in path.read_text().splitlines():
        x = json.loads(line)
        rows[x["job"]] = x
    return list(rows.values())


def show(record):
    for b in record.get("broke", ()):
        print("JOB WOULD FAIL", b)
    for r in record["runs"]:
        m = r["metrics"]
        s = m.get("observed") or {}
        o = dict(r["options"])
        print(f"{r['request']['index']:3d} {r['request']['task']:8s}{r['condition']['name']:11s}{o.pop('trick', '-'):12s}{json.dumps(o) if o else '':32s} touch {r['delivered_with_touch']:d} delivered {r['delivered']:d} "
              f"strict {r['strict']:d} | {r['cause']} {' '.join(r['events'])} | end {m.get('end_s')} of {r['duration_s']} early {m.get('early')} free {m.get('free')} retreat {m.get('retreat_mm') and round(m['retreat_mm'])} "
              f"open {m.get('open_result') and round(m['open_result'], 1)} hit {m.get('interference')} accident {s.get('accident_s')} feel_N {s.get('feel_N') and round(s['feel_N'], 1)} tip_N {s.get('tip_N') and round(s['tip_N'], 1)} n {s.get('touch_count')}", end=" ")
        true = {z["start"]: z for z in s.get("true", ())}
        for z in s.get("touches", ())[:3]:
            t = true.get(z["start"], {})
            print(f"[{z['phase']} {z['start']}-{z['end']} {z['peak_N']:.1f} N fault {z['fault']}, really {t.get('down_mm_s')} mm/s, open {t.get('open_mm')} of {t.get('planned_mm')} mm]", end=" ")
        print((m.get("controller") or "") and json.dumps(m["controller"]), (m.get("error") or "")[-90:].strip().replace("\n", " "))


if __name__ == "__main__":
    for name in sys.argv[1:]:
        for x in last(name):
            if x["status"] == "done":
                show(x["record"])
            else:
                print(name, x["status"], x["params"], (x.get("error") or "")[-300:])
