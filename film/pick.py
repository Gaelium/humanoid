"""Applies the rules of film/shots.json to finished batches and writes down which requests they choose, so nobody picks by looks.

A pick is a file in work/films/sim/picks. It names the commit that fixed the rule, the batch with the hash of its result file,
and the requests. A pick is not changed any more: a rule that gives another answer later is an error, not an update.
"""
from collections import Counter
import hashlib
import json
import subprocess

from rig import record
from score import table

from . import ROOT, SIM, named, safe

SHOTS = ROOT / "film" / "shots.json"


class Waits(Exception):
    """The clip cannot be made yet."""


def shots():
    return json.loads(SHOTS.read_text())


def fixed():
    """-> (commit, date) that last changed the rules. Raises while they are not committed as they stand."""
    git = lambda *a: subprocess.run(["git", "-C", str(ROOT), *a], capture_output=True, text=True)
    name = str(SHOTS.relative_to(ROOT))
    if git("diff", "--quiet", "HEAD", "--", name).returncode or not (said := git("log", "-1", "--format=%H %cI", "--", name).stdout.split()):
        raise SystemExit(f"{name} is not committed as it stands. The rules are fixed in a commit before a clip is drawn")
    return tuple(said)


def runs(who, condition):
    """{index: record} of one controller of a finished batch under one condition. A job without a result counts as a failure."""
    if who.get("waits"):
        raise Waits(who["waits"])
    batch = who["batch"]
    left = table.unfinished([batch])
    if left:
        raise Waits(f"{batch} has {left} jobs that are not finished")
    got, _ = table.load([batch])
    out = {r["request"]["index"]: r for r in got if r["controller"] == who["controller"] and r["options"] == who.get("options", {})
           and r["condition"]["name"] == condition}
    if not out:
        raise Waits(f"{batch} has no runs of {who['controller']} {who.get('options')} under {condition}")
    return out


def leading(rs):
    """The most common cause among the runs that missed the headline; of equals the one named first in rig/record.py."""
    n = Counter(r["cause"] for r in rs.values() if not r["delivered_with_touch"])
    return max(n, key=lambda c: (n[c], -record.CAUSES.index(c)), default=None)


def fits(r, want, top):
    """Does one run meet the conditions of a rule? "hit" and "unseen" name a part of the room."""
    m = r["metrics"]
    for key, value in want.items():
        if key == "hit":
            ok = value in (m.get("interference") or ())
        elif key == "unseen":
            ok = value in (m.get("unseen") or ())
        elif key == "cause" and value == "leading":
            ok = r["cause"] == top
        elif key in ("executed", "delivered_with_touch", "delivered", "strict", "cause"):
            ok = r[key] == value
        else:
            raise ValueError(f"A rule cannot ask for {key}")
        if not ok:
            return False
    return True


def choose(rule, sides):
    """Request indices the rule picks. sides: {name: {index: record}}, all of one condition."""
    first = next(iter(sides.values()))
    shared = [i for i in sorted(first) if all(i in s for s in sides.values())]
    if set(rule) <= {"first", "familiar"} and "first" in rule:
        lost = [i for i in range(rule["first"]) if i not in shared]
        if lost:
            raise Waits(f"requests {lost} are not in the batch")
        return [i for i in range(rule["first"]) if rule.get("familiar") in (None, first[i]["request"]["familiar"])]
    if set(rule) != {"first_where"}:
        raise ValueError(f"Unknown rule {rule}")
    want = dict(rule["first_where"])
    task = want.pop("task", None)
    if set(want) - set(sides):
        raise ValueError(f"The rule names {sorted(set(want) - set(sides))}, the clip shows {sorted(sides)}")
    top = {n: leading(s) for n, s in sides.items()}
    found = [i for i in shared if task in (None, first[i]["request"]["task"]) and all(fits(sides[n][i], z, top[n]) for n, z in want.items())]
    return found[:1]


def count(rs, first):
    """[delivered, of] over the first requests of the set, by the headline."""
    part = [r for i, r in rs.items() if i < first]
    return [sum(r["delivered_with_touch"] for r in part), len(part)]


def make(name, plan=None):
    plan = plan or shots()
    clip = plan["clips"][name]
    if clip["kind"] == "arm":
        raise Waits(plan["who"][clip["of"][0]].get("waits", "an entry that films a try of the mock arm"))
    sides = {n: runs(plan["who"][n], clip["condition"]) for n in clip["of"]}
    chosen = choose(clip["rule"], sides)
    if not chosen:
        raise Waits("no request fits the rule")
    commit, date = fixed()
    ref = lambda n, i: dict(who=n, batch=plan["who"][n]["batch"], controller=plan["who"][n]["controller"], options=plan["who"][n].get("options", {}),
                            index=i, condition=clip["condition"], final=sides[n][i]["hashes"].get("final"),
                            count=count(sides[n], clip["count_first"]))
    source = lambda b: hashlib.sha256((table_path(b)).read_bytes()).hexdigest()
    return dict(clip=name, kind=clip["kind"], speed=clip.get("speed", 1), rule=clip["rule"], condition=clip["condition"], count_first=clip["count_first"],
                rules_commit=commit, rules_date=date, results={b: source(b) for b in sorted({plan["who"][n]["batch"] for n in clip["of"]})},
                runs=[[ref(n, i) for n in clip["of"]] for i in chosen])


def table_path(batch):
    from simq import store
    return store.HOME / "results" / f"{batch}.jsonl"


def keep(pick, folder=None):
    """Write a pick once. The commit may move on as long as the rule and its answer stay. What a batch is called is no part of a pick:
    film/draw.py reads the label from shots.json, so that "not yet checked" can go when it was checked."""
    folder = safe(folder or SIM / "picks")
    folder.mkdir(parents=True, exist_ok=True)
    path = safe(folder / f"{named(pick['clip'])}.json")
    if path.exists():
        old = json.loads(path.read_text())
        for r in (r for row in old["runs"] for r in row):
            r.pop("label", None)
        moved = [k for k in pick if k not in ("rules_commit", "rules_date") and old.get(k) != pick[k]]
        if moved:
            raise SystemExit(f"{path} was picked before with another {', '.join(moved)}. A pick is not changed; give the clip a new name in shots.json")
        return old
    path.write_text(json.dumps(pick, indent=1) + "\n")
    return pick


def picked(name):
    path = SIM / "picks" / f"{named(name)}.json"
    if not path.exists():
        raise SystemExit(f"Nothing picked for {name} yet: python -m film pick {name}")
    return json.loads(path.read_text())


def main(names):
    plan = shots()
    for name in names or plan["clips"]:
        try:
            p = keep(make(name, plan))
        except Waits as why:
            print(f"{name}: waits, {why}")
            continue
        print(f"{name}: requests {[r[0]['index'] for r in p['runs']]}, rule of {p['rules_commit'][:9]} ({p['rules_date']})")
