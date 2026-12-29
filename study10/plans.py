"""Plan stored requests on this computer, without a simulation: what the planning step does with a switch of this study.

    python -m study10.plans OUT.pkl '{"planner": {"dry": true}, "feel": {"far": true}}' SET:INDEX ...

One line per request: the hold, the clearance, the time to think, and where the hands feel. Analysis side: nothing here is seen by a controller.
"""
import json
import pickle
import sys
import time

import bodies
from plant import candidate, candidate6
from score import conditions, controllers, run, sets


def plan(name, index, **more):
    q, salt = sets.request(name, index), sets.salt(name)
    case = dict(controllers.brief(q, bodies.settings("outboard155", "broad"), 0), camera_mount=controllers.MOUNT)
    return controllers.camera(case, *controllers.picture(case, q["room"], conditions.hidden(salt, q, "camera")), **dict(candidate6.PLANNER["camera"], **more))


def feels(prog, **more):
    """What control/feel.py finds for two hands on a dish."""
    from types import SimpleNamespace
    from control import feel
    if prog.c["room"]["item"] not in feel_items or len(next(s.grip for s in prog.segments if s.name == "Grip")) < 2:
        return None
    ctl = SimpleNamespace(prog=prog, arms="ab", log={})
    part = feel.Feel(ctl, feel.Settings(**dict(candidate.OPTIONS["feel"], **more)))
    return dict(part.probe or {}, why=part.why, checks=part.checks)


feel_items = ("bowl", "plate")


def main():
    out, more, want = sys.argv[1], json.loads(sys.argv[2]), sys.argv[3:]
    done = {}
    with bodies.using("outboard155"):
        for x in want:
            name, index = x.split(":")
            t = time.perf_counter()
            p = plan(name, int(index), **more.get("planner", {}))
            n, i = p.prog.notes if p.prog is not None else {}, p.info
            place = feels(p.prog, **more.get("feel", {})) if p.prog is not None else None
            done[x] = dict(prog=p.prog, believed=p.believed, info=i, refusal=p.refusal, place=place, path=run.sha(p.prog.recipe()) if p.prog is not None else None)
            print(x, p.refusal, n.get("grasp") or n.get("holds"), "clear", round(n.get("clearance_mm") or 0, 1), "extra", (i.get("roomy") or {}).get("extra_mm"), "asked", (i.get("roomy") or {}).get("asked"), "think", n.get("think_s"),
                  "risk", (i.get("ample") or {}).get("left"), *([i["dry"]] if "dry" in i else []), *([(i.get("ample") or {})["nudge"]] if "nudge" in (i.get("ample") or {}) else []), *([{k: v for k, v in place.items() if k in ("tag", "clear_mm", "far", "beside_mm", "why", "checks")}, "up" in place] if place else []), done[x]["path"][:8] if done[x]["path"] else None,
                  f"{time.perf_counter() - t:.0f} s", flush=True)
            pickle.dump(done, open(out, "wb"))


if __name__ == "__main__":
    main()
