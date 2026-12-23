"""One rule on both sides in bodies.trial paired and bodies.table? Real rows of base02 (old) and base03 (new) under other names, my own counts beside.

    CHECK_TMP=... python -m check_fifth_b.mix_b
"""
from collections import Counter
import contextlib
import copy
import io
import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

from check_fifth.rows import rows, runs

D = Path(tempfile.mkdtemp(dir=os.environ["CHECK_TMP"]))
NEW, OLD = runs("base03"), runs("base02")
NAMES = ("none", "tuned", "mid", "firstbuild")


def named(z, body):
    return [dict(copy.deepcopy(r), body=body) for r in z]


def own(base, other, group):
    """My count for one group: (controller, condition, rooms). Any executed run without a list, among those that both have, takes the rule of hits from all."""
    key = lambda r: (r["controller"], r["request"]["index"], r["condition"]["name"])
    a, b = {key(r): r for r in base}, {key(r): r for r in other}
    old = any(z[k]["executed"] and z[k]["metrics"].get("hits") is None for z in (a, b) for k in a.keys() & b.keys())
    judge = OLD if old else NEW                     # both hold the same 1200 runs
    n = Counter()
    for k in b:
        if (k[0], k[2], "familiar" if b[k]["request"]["familiar"] else "unfamiliar") == group:
            if k not in a:
                n["not in base"] += 1
                continue
            n["n"] += 1
            n["both" if judge[k]["delivered_with_touch"] else "neither"] += 1
    return dict(n), old


def random_mixes():
    from bodies import trial
    rng, good, tried, rules = np.random.default_rng(562_002), 0, 0, Counter()
    keys = list(NEW)
    for _ in range(60):
        def side():
            z = {k: NEW[k] for k in keys}
            how = rng.integers(4)
            if how == 0:
                z = dict(OLD)
            elif how == 1:                          # a few runs without a list
                z.update({keys[j]: OLD[keys[j]] for j in rng.integers(0, len(keys), int(rng.integers(1, 4)))})
            if rng.random() < .4:                   # one side lacks requests
                gone = set(rng.integers(0, 150, 30).tolist())
                z = {k: r for k, r in z.items() if k[1] not in gone}
            return list(z.values())
        a, b = named(side(), "outboard155"), named(side(), "aharobot")
        got = trial.paired(a, b)
        fine = True
        for (body, *g), n in got.items():
            want, old = own(a, b, tuple(g))
            fine &= n == want and body == "aharobot"
        _, _, said = trial.one_rule(a, [b])
        fine &= said.startswith("HARD HITS NOT COUNTED") == old and len(got) == 16
        rules[old] += 1
        tried += 1
        good += fine
    print("random mixes in paired:", good, "of", tried, "give my counts in all 16 groups | old rule in", rules[True], "new rule in", rules[False])


def call(f, args):
    out, keep = io.StringIO(), sys.argv
    sys.argv = args
    try:
        with contextlib.redirect_stdout(out):
            f()
    finally:
        sys.argv = keep
    return out.getvalue()


def command_lines():
    """The commands as a person would type them, over a store of my own that holds copies."""
    from bodies import table, trial
    from simq import store
    from unittest.mock import patch
    (D / "results").mkdir()
    for name, src, body in (("oldref", "base02", "outboard155"), ("newref", "base03", "outboard155"), ("oldaha", "base02", "aharobot"), ("newaha", "base03", "aharobot"), ("newxle", "base03", "xlerobot"), ("oldflat", "base02", "outboard155_flat"), ("newflat", "base03", "outboard155_flat")):
        with open(D / "results" / f"{name}.jsonl", "w") as f:
            for x in rows(src).values():
                x = copy.deepcopy(x)
                for r in x["record"]["runs"]:
                    r["body"] = body
                f.write(json.dumps(x) + "\n")
    with patch.object(store, "HOME", D):
        for base, batches in (("newref", ["newaha"]), ("newref", ["oldaha"]), ("oldref", ["newaha"]), ("newref", ["newaha", "oldflat"])):
            t = call(trial.main, ["trial", "paired", "--base", base, *sum((["--batch", b] for b in batches), [])]).splitlines()
            one = sum("only" in x for x in t[1:])
            print("paired --base", base, batches, "|", t[0][:190], "|", len(t) - 1, "groups, with a run that only one side has:", one, "| known firstbuild unfamiliar:", [x for x in t if "known firstbuild unfamiliar" in x])
    for title, names in (("all new", ("newref", "newaha", "newxle", "newflat")), ("one body old", ("newref", "newaha", "newxle", "oldflat")), ("the present body old", ("oldref", "newaha", "newxle", "newflat"))):
        path = D / "mixed.jsonl"
        path.write_text("".join((D / "results" / f"{n}.jsonl").read_text() for n in names))
        args = ["table", "--runs", str(path), "--condition", "firstbuild", "--controller", "known"]
        t = json.loads(call(table.main, [*args, "--json"]))
        shown = call(table.main, args)
        print("table,", title, "| with touch", {b: r["success"]["with_touch"] for b, r in t["rows"].items() if r["success"]}, "unfamiliar", {b: r["success"]["unfamiliar"] for b, r in t["rows"].items() if r["success"]}, "delivered", {b: r["success"]["delivered"][0] for b, r in t["rows"].items() if r["success"]},
              "strict", {b: r["success"]["strict"][0] for b, r in t["rows"].items() if r["success"]}, "|", t["hits"][:200], "| in the printed table:", t["hits"] in shown, "| recommends", t["recommend"])
    print("no runs at all, hits:", repr(json.loads(call(table.main, ["table", "--json"]))["hits"]))


if __name__ == "__main__":
    random_mixes()
    command_lines()
