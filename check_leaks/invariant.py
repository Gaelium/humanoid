"""A check that does catch transformed values: build the controller's inputs in two worlds with different hidden errors and compare digests.

Every way of check_leaks.plant is planted once with the errors of the run and once with decoy errors (another salt, another condition). It is caught
when the two digests differ, or when the digest meets an object it cannot look into, or a module.

    python -m simq smoke --entry check_leaks.invariant:one --params '{"index": 1}'
"""
import copy
from unittest.mock import patch

from score import conditions, sets

from .plant import Holder, made, ways
from .state import State


def one(p):
    both = []
    for salt, name in ((None, "firstbuild"), ("decoy", "tuned")):
        wrapped = conditions.CONDITIONS["firstbuild"] if salt is None else conditions.CONDITIONS[name]
        with patch.dict(conditions.CONDITIONS, firstbuild=wrapped), patch.object(sets, "salt", (lambda *_: salt) if salt else sets.salt):
            r, prog, bot, e, world, seeds, s, _ = made(p)
            path, planted = ways(r, bot, e, world, seeds, s)
            if salt:
                planted = [(n, 2 if n == "number of the condition" else x) for n, x in planted]
            both.append((State(dict(prog=prog, spec=bot.spec, kin=bot.kin)), [(n, State(h(x))) for n, x in planted], path, bot))
    (clean_a, a, path, _), (clean_b, b, _, _) = both
    path.unlink(missing_ok=True)
    rows = [[n, x.digest != y.digest, sorted(x.opaque)[:1], sorted(o for o in x.outside if o.startswith("module"))] for (n, x), (_, y) in zip(a, b)]
    seen = [bool(d or o or m) for _, d, o, m in rows]
    return dict(clean_equal=clean_a.digest == clean_b.digest, clean_opaque=sorted(clean_a.opaque), planted=len(rows), seen=sum(seen),
                by_digest=sum(d for _, d, _, _ in rows), missed=[r[0] for r, s in zip(rows, seen) if not s])


def h(x):
    out = Holder()
    out.note = x
    return out
