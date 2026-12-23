"""film/words.py before and after on all rows of base03, from the records alone (no replayed contacts), and on cases that I make up. No simulation.

    python -m check_fifth_b.words_b
"""
from collections import Counter
import copy
import importlib.util
from pathlib import Path
import subprocess
import tempfile

from check_fifth.rows import runs
from film import proof, words
from score import verdict

ROOT, REF = Path(__file__).resolve().parents[1], dict(count=[1, 2])


def former():
    text = subprocess.run(["git", "show", "52965fc:film/words.py"], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    with tempfile.NamedTemporaryFile("w", suffix=".py") as f:
        f.write(text)
        f.flush()
        spec = importlib.util.spec_from_file_location("former_words", f.name)
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
    return m


def tell(w, r, **about):
    t = proof.Run(r, about or None).take("b", "0" * 40)
    s = w.said(t, w.moments(t) if r["executed"] else [], REF)
    return s, t


def main():
    old, new = former(), runs("base03")
    n, changed, refused = Counter(), [], {"before": Counter(), "after": Counter()}
    for k, r in new.items():
        if "broke" in r["metrics"]:
            n["broke"] += 1
            continue
        n["rows"] += 1
        out = {}
        for name, w in (("before", old), ("after", words)):
            try:
                s, t = tell(w, r)
            except Exception as e:
                refused[name][f"raised {type(e).__name__}"] += 1
                out[name] = "raised"
                continue
            out[name] = {q: s[q] for q in ("reason", "cause", "short", "moments")}
            bad = [q for q in proof.sentences(proof.Run(r), t, REF, w) if not q[2]]
            refused[name]["runs with a sentence that proof does not pass"] += bool(bad)
            if bad and name == "after":
                print("  proof", k, bad)
        if out["before"] != out["after"]:
            changed.append((k, out))
    print(dict(n), "| proof", {k: dict(v) for k, v in refused.items()}, "| rows whose words changed:", len(changed))
    for k, out in changed:
        for name, z in out.items():
            print("  ", k, name, z if z == "raised" else (z["reason"], z["cause"], z["short"], [(round(m["t"], 4), m["text"]) for m in z["moments"]]))
    # seeing through a hit alone: real camera runs with hits, whose first contact and accident I take away
    c, shown = Counter(), 0
    for k, r in new.items():
        if not (r["executed"] and verdict.hard_hits(r)):
            continue
        for alone in (False, True):
            y = copy.deepcopy(r)
            y["metrics"].update(interference=None, pose=dict(meets=True), unseen=[verdict.hard_hits(r)[0]["thing"]])
            if alone:                               # and everything else about the run was right
                if any(e != "collision" for e in y["events"]):
                    continue
                y["events"], y["event_s"] = [], {}
                y["metrics"]["observed"] = dict(y["metrics"]["observed"], accident_s=None, touches=[])
            y = verdict.judge(y)
            c["made", alone] += 1
            c["cause " + y["cause"], alone] += 1
            for name, w in (("before", old), ("after", words)):
                try:
                    s, _ = tell(w, y)
                    c[f"{name} spoke", alone] += 1
                except Exception as e:
                    c[f"{name} raised {type(e).__name__}", alone] += 1
                    continue
                if name == "after" and alone:
                    told = [m for m in s["moments"] if "10 N is allowed" in m["text"]]
                    h = verdict.hard_hits(y)[0]
                    if not y["delivered_with_touch"] and y["delivered"]:
                        c["hit alone, one sentence at the hit's own start, thing unseen", alone] += len(told) == 1 and abs(told[0]["t"] - h["start"]) < 1e-9 and "which the robot had not seen" in told[0]["text"] and bool(told[0]["missed"])
                        c["delivered but for the hit", alone] += 1
                        if shown < 4:
                            shown += 1
                            print("  made from", k, "|", [m["text"] for m in s["moments"]], "|", s["cause"], "|", s["short"], "|", s["reason"])
    print({f"{a} (alone)" if b else a: v for (a, b), v in sorted(c.items(), key=str)})
    # ordinary collisions as they stand
    plain = [(k, r) for k, r in new.items() if r["executed"] and (r["metrics"].get("observed") or {}).get("accident_s") is not None]
    print("ordinary collisions", len(plain), "| words as before in", sum(k not in {q for q, _ in changed} for k, _ in plain), "| with the new sentence in", sum(any("10 N is allowed" in m["text"] and " hit " in m["text"] for m in tell(words, r)[0]["moments"]) for _, r in plain))


if __name__ == "__main__":
    main()
