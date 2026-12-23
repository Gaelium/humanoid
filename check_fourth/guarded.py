"""Fourth check: a real queue batch in which a planner was patched in. Does the table mark it, and does compare refuse it?

    python -m check_fourth.guarded > jobs.jsonl        entry check_fourth.guarded:one
"""
import json
from unittest.mock import patch

PLAIN = None


def mine(case, room, **options):
    out = PLAIN(case, room, **options)
    out.info["mine"] = True
    return out


def one(p):
    global PLAIN
    from score import controllers, run
    PLAIN = controllers.known
    p = dict(p)
    if p.pop("patched"):
        with patch.object(controllers, "known", mine):
            return run.one(p)
    return run.one(p)


if __name__ == "__main__":
    for i, patched in ((5, True), (8, True), (31, False)):
        print(json.dumps(dict(set="dev150", index=i, controller="known", conditions=["none", "firstbuild"], patched=patched)))
