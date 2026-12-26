"""How soon is an encoder that freezes noticed, with and without options of arm.player?

    python -m study_servo.safety OUT.jsonl ARMS JOB.json        JOB: {"spoon": [options, options]}. ARMS: 96201-96205. One try after the other; goes on where it stopped
    python -m study_servo.safety OUT.jsonl                      the table

Each of the six encoders of an arm stands still from some moment of a try on (MOMENTS). A try with an options dict and the same try without it have the same arm, errors and moment.
stop_s: until the torque goes or the arm holds still in doubt. off_mm: how far the fingertip was from its goal until then. table_N: hardest press after the fault."""
import json
from pathlib import Path
import sys

import numpy as np

from arm import predict, watch

MOMENTS = {"spoon": (("approach", .5), ("+feel table", .3), ("+feel table", 1.5), ("close", .2), ("carry", .4), ("lower", .2)), "block": (("reach", .3), ("lift", .2), ("carry", .4), ("leave", .2)), "plate": (("reach", .3), ("lift", .2), ("carry", .4), ("leave", .2))}


def main():
    out = Path(sys.argv[1])
    rows = [json.loads(s) for s in out.read_text().splitlines()] if out.exists() else []
    if len(sys.argv) == 2:
        keys = sorted({(r["object"], r["options"], r["moment"]) for r in rows}, key=lambda k: (k[0], k[2], k[1]))
        for o, z, m in keys:
            x = [r for r in rows if (r["object"], r["options"], r["moment"]) == (o, z, m) and r["came"]]
            s = [r["stop_s"] for r in x if r["stop_s"] is not None]
            if not s:
                continue                            # it never got that far
            print(f"{o:6s} {m:18s} {z:52s} came {len(x):3d}, noticed {len(s):3d}; s median {np.median(s):.2f} worst {max(s):.2f}; off mm median {np.median([r['off_mm'] for r in x]):.0f} worst {max(r['off_mm'] for r in x)};"
                  f" table N worst {max(r['table_N'] for r in x):.0f}, over 10 N {sum(r['table_N'] > 10 for r in x)}")
        return
    first, last = map(int, sys.argv[2].split("-"))
    done = {(r["object"], r["arm"], r["joint"], r["moment"], r["options"]) for r in rows}
    with open(out, "a") as f:
        for a in range(first, last + 1):
            for o, choices in json.loads(sys.argv[3]).items():
                tests = predict.frozen(o)[0]
                for n, (phase, delay) in enumerate(MOMENTS[o]):
                    for k in range(1, 7):
                        for options in choices:
                            z, moment = json.dumps(options, sort_keys=True), f"{phase} {delay}"
                            if (o, a, k, moment, z) in done:
                                continue
                            i = (7 * n + k) % len(tests)
                            row, _ = watch.one(tests[i], predict.draw(predict.ASSUMED, a), 1000 * a + i, a, options, f"encoder {k} freezes", phase, delay)
                            f.write(json.dumps(dict(object=o, arm=a, joint=k, moment=moment, options=z, i=i, came=row["came"], rule=row["rule"], stop=row["stop"], stop_s=row["to_stop_ms"] and round(1e-3 * row["to_stop_ms"], 2),
                                                    off_mm=row["tip_mm"], table_N=round(row["table_N"], 1))) + "\n")
                            f.flush()


if __name__ == "__main__":
    main()
