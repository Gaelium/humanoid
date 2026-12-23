"""Fourth check: which joints of each body get the injected zero error and the play? Plants only, no simulation. Needs package 6 merged.

    python -m check_fourth.hinge
"""
import copy

import mujoco as mj
import numpy as np

import bodies
from score import conditions, controllers, run, sets

for body in (*bodies.ROBOTS, *bodies.VARIANTS):
    for i in (5, 35, 0, 65):
        q = sets.request("dev150", i)
        with bodies.using(body):
            plan = controllers.known(controllers.brief(q, bodies.settings(body)), controllers.anonymous(copy.deepcopy(q["room"])))
            if plan.prog is None:
                print(body, i, "refused:", plan.refusal)
                continue
            seed = lambda s: conditions.hidden("mine", q, s)
            got = {}
            for name in ("none", "firstbuild"):
                e = conditions.Errors(conditions.CONDITIONS[name], seed("errors"))
                got[name] = run.Built(plan, q["room"], e, seed, dict(body=body)).robot
            a, b = got["none"], got["firstbuild"]
            m, s = b.m, b.servo
            kinds = [mj.mjtJoint(int(m.joint(int(j)).type[0])).name[6:] for j in s.jids]
            hinge = np.array([k == "HINGE" for k in kinds])
            error, moved = b.servo.sensor.zero - a.servo.sensor.zero, b.v.qpos[s.q] - a.v.qpos[a.servo.q]
            play = np.array(s.play) - 0.
            old = np.arange(12) % 6 != 0
            print(body, i, q["task"], "| slots", [x[0] for x in kinds], "| zero error on", np.flatnonzero(error).tolist(), "| hinges", np.flatnonzero(hinge).tolist(), "| error = unit * 5 mrad on hinges:", bool(np.allclose(error, hinge * e.zero, atol=1e-12)),
                  "| joints start off by minus that:", bool(np.allclose(moved, -error, atol=1e-9)), "| 15 mrad play on", np.flatnonzero(np.abs(play - .015) < 1e-12).tolist(), "| slides keep", play[~hinge].round(6).tolist(),
                  "| the old mask", "is the same" if np.array_equal(old, hinge) else "would differ on " + str(np.flatnonzero(old != hinge).tolist()), "|", [m.joint(int(j)).name for j in s.jids][:6], flush=True)
        break
