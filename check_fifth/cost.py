"""Fifth check: seconds that the reading of the contacts costs per run. One job, alone on the machine (submit --exclusive).

    entry check_fifth.cost:one      {"tries": [jobs of score.run:one], "times": 6}
    python -m check_fifth.cost BATCH

Order of the two is drawn at random for each pair. "off" is a reader that does nothing at all, as before the rule.
"""
import resource
import sys
import time
from statistics import median
from unittest.mock import patch

import numpy as np


class Off:
    def __call__(self, *_):
        pass

    def found(self):
        return {}

    def spans(self):
        return []


def one(p):
    from score import run
    draw, out, on = np.random.default_rng(55), [], run.Grazes
    for x in p["tries"]:
        for n in range(-1, p.get("times", 6)):          # the first pair only warms up
            for name in ("off", "on")[::int(draw.choice([1, -1]))]:
                a = resource.getrusage(resource.RUSAGE_SELF)
                t = time.perf_counter()
                with patch.object(run, "Grazes", dict(off=Off, on=on)[name]):
                    rs = run.one(x)["runs"]
                b = resource.getrusage(resource.RUSAGE_SELF)
                out.append(dict(controller=x["controller"], index=x["index"], pair=n, what=name, cpu_s=b.ru_utime + b.ru_stime - a.ru_utime - a.ru_stime, wall_s=time.perf_counter() - t, sim_s=[r["sim_s"] for r in rs],
                                final=[r["hashes"]["final"] for r in rs], simulated_s=[r["metrics"]["end_s"] for r in rs], hits=[r["metrics"].get("hit_count") for r in rs], stepper=[r["stepper"] for r in rs]))
    return dict(cost=out)


def main(names):
    from .rows import rows
    for name in names:
        for x in rows(name).values():
            if x["status"] != "done":
                print("NO RESULT", x["error"][-500:])
                continue
            z = x["record"]["cost"]
            total = dict(off=0., on=0.)
            for k in sorted({(r["controller"], r["index"]) for r in z}):
                own = [r for r in z if (r["controller"], r["index"]) == k and r["pair"] >= 0]
                s = {w: {r["pair"]: sum(r["sim_s"]) for r in own if r["what"] == w} for w in ("off", "on")}
                c = {w: {r["pair"]: r["cpu_s"] for r in own if r["what"] == w} for w in ("off", "on")}
                pct = lambda q: [round(100 * (q["on"][n] / q["off"][n] - 1), 2) for n in sorted(q["on"])]
                for w in total:
                    total[w] += min(s[w].values())
                print(k, "simulated", own[0]["simulated_s"], "s, hits", own[-1]["hits"], "| wall of the run: best off", min(s["off"].values()), "on", min(s["on"].values()), f"= {100 * (min(s['on'].values()) / min(s['off'].values()) - 1):+.2f}%, pairs", pct(s), "median", median(pct(s)),
                      "| CPU of the scorer: best", f"{100 * (min(c['on'].values()) / min(c['off'].values()) - 1):+.2f}%, median", median(pct(c)), "| one final state", len({str(r["final"]) for r in own}) == 1, {str(r["stepper"]) for r in own})
            print("all together, best of each:", total, f"{100 * (total['on'] / total['off'] - 1):+.2f}%")


if __name__ == "__main__":
    main(sys.argv[1:])
