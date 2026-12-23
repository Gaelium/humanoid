"""Third check of the scorer: do the present controllers score exactly as in base02 and in the 30-request regression?

    python -m check_third.same jobs > jobs.jsonl      entry check_third.same:many, whole requests in all four conditions
    python -m check_third.same dry > jobs.jsonl       entry check_third.same:dry, everything but the physics, all 150 requests: false alarms
    python -m check_third.same compare BATCH [...]    every kept field against base02 and score/regress30.json
    python -m check_third.same rejudge                all rows of base02 under the new verdict rules, no simulation

Nothing of the scorer is changed in "many". In "dry" the robot is asked for one reading and the controller for one command.
"""
import copy
import json
from pathlib import Path
import sys
from unittest.mock import patch

from score import regress, run, table, verdict

ALL = ["none", "tuned", "mid", "firstbuild"]
SAME = ("executed", "delivered_with_touch", "delivered", "strict", "cause", "refusal", "events", "end_s", "early", "end_mm", "drop_mm", "interference", "stage", "tip_N", "feel_N", "final")


def many(p):
    out = [run.one(x) for x in p["jobs"]]
    return dict(runs=[r for x in out for r in x["runs"]], replay=[x["replay"] for x in out])


def dry(p):
    """-> per request: how it ended. A leak alarm here is a false one."""
    out = []

    def loop(robot, player, *_):
        reading = robot.connect()
        return "one command" if player.step(reading) is not None else "none"
    for x in p["jobs"]:
        with patch.object(run.play, "run", loop):
            try:
                r = run.one(copy.deepcopy(x))
                out.append(dict(index=x["index"], controller=x["controller"], ok=True, refusal=r["runs"][0]["refusal"], runs=r["replay"]["runs"], landlock=r["replay"]["landlock"],
                                fast=r["runs"][0]["metrics"].get("fast"), closed=r["runs"][0]["metrics"].get("closed"), ended=[z["metrics"].get("ended") for z in r["runs"]],
                                broke=[z["metrics"].get("error") for z in r["runs"] if z["metrics"].get("error")][:1]))
            except Exception as error:
                out.append(dict(index=x["index"], controller=x["controller"], ok=False, error=f"{type(error).__name__}: {error}"[-700:]))
    return dict(rows=out)


def one(i, who, names=ALL, **more):
    return dict(set="dev150", index=i, controller=who, conditions=list(names), **more)


def jobs():
    known, camera = [one(i, "known") for i in range(30)], [one(i, "camera") for i in range(45, 60)]
    return [dict(jobs=known[k::10]) for k in range(10)] + [dict(jobs=camera[k::5]) for k in range(5)]


def dries(**more):
    return [dict(jobs=[one(i, who, **more) for i in range(k, 150, 3)]) for who in ("known", "camera") for k in range(3)]


def got(names):
    from simq import store
    return {(r["controller"], r["request"]["index"], r["condition"]["name"]): r for n in names for x in store.results(n) if x["status"] == "done" for r in x["record"]["runs"]}


def flat(r):
    return {k: v for k, v in table.compact(r).items() if k in SAME}


def compare(names):
    new, old, ref = got(names), got(["base02"]), json.loads(regress.REFERENCE.read_text())["runs"]
    n, bad, state, executed = 0, [], 0, 0
    for k, r in sorted(new.items()):
        a, b = flat(old[k]), flat(r)
        n += 1
        executed += r["executed"]
        state += r["executed"] and a["final"] == b["final"]
        # the rest of the record as well: windows, phases, pose at release, first loss and all kept measurements
        deep = [m for m in run.KEEP if old[k]["metrics"].get(m) != r["metrics"].get(m)]
        seen = [m for m in ("windows", "phases", "at_release", "drop", "accident_s", "touch_count", "tip_N") if (old[k]["metrics"].get("observed") or {}).get(m) != (r["metrics"].get("observed") or {}).get(m)]
        diff = [f"{m}: {a[m]} -> {b[m]}" for m in SAME if a[m] != b[m]] + [f"metrics.{m}" for m in deep] + [f"observed.{m}" for m in seen] + [f"hash {h}" for h in ("path", "room", "true_room", "image", "initial", "assets") if old[k]["hashes"].get(h) != r["hashes"].get(h)]
        if diff:
            bad.append((k, diff))
    print(f"{n} rows against base02: {n - len(bad)} equal in every compared field, same final state in {state} of {executed} executed runs")
    for x in bad:
        print("  DIFFERENT", *x)
    here = {f"{i} {c}": flat(r) for (who, i, c), r in new.items() if who == "known"}
    keys = [k for k in ref if k in here]
    diff = [(k, [(m, ref[k][m], here[k][m]) for m in SAME if m in ref[k] and ref[k][m] != here[k][m]]) for k in keys]
    diff = [x for x in diff if x[1]]
    print(f"{len(keys)} of the {len(ref)} rows of the 30-request reference {json.loads(regress.REFERENCE.read_text())['batch']}: {len(keys) - len(diff)} equal")
    for x in diff:
        print("  DIFFERENT", *x)
    less = [r["metrics"]["observed"]["retreat_mm"] for r in new.values() if r["strict"]]
    print(f"strict runs {len(less)}, least retreat from where the hand let go {min(less, default=None)} mm; planned in {sorted({r['metrics']['closed'] for r in new.values()})}; steppers {sorted({r['stepper'] for r in new.values() if r['executed']})}")


def rejudge():
    """Old fields of base02 against the new rules, on the old records."""
    old, bad, short = got(["base02"]), [], 0
    for k, r in old.items():
        z = verdict.judge(copy.deepcopy(r))
        diff = [(m, r[m], z[m]) for m in ("delivered", "delivered_with_touch", "strict", "cause") if r[m] != z[m]]
        bad += [(k, diff)] if diff else []
        short += z["metrics"]["cut_short"]
    print(f"{len(old)} rows of base02 judged again: {len(bad)} change; {short} ended before the planned end; executed {sum(r['executed'] for r in old.values())}")
    for x in bad:
        print("  ", *x)


if __name__ == "__main__":
    do = sys.argv[1]
    if do == "compare":
        compare(sys.argv[2:])
    elif do == "rejudge":
        rejudge()
    else:
        for j in dict(jobs=jobs, dry=dries)[do]():
            print(json.dumps(j))
