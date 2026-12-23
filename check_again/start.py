"""Does the first reading still say anything about the joint zeros? Builds the robots of score.run:one, no physics.

    entry check_again.start:one {"indices": [0, 1, ...]}
"""
import copy

import numpy as np

from score import conditions, controllers, run, sets

ROT = np.arange(12) % 6 != 0


def one(p):
    out, salt = [], sets.salt(sets.DEV)
    for i in p["indices"]:
        r = sets.request(sets.DEV, i)
        plan = controllers.known(controllers.brief(r, {}), controllers.anonymous(copy.deepcopy(r["room"])))
        row = dict(index=i, task=r["task"], cell=r["cell"], refusal=plan.refusal)
        out.append(row)
        if plan.prog is None:
            continue
        q0 = np.concatenate(plan.prog.at(0.)[1])
        row["worlds"] = []
        for name, other in (*((n, None) for n in conditions.MAIN), ("firstbuild", "x"), ("firstbuild", "y")):
            # other: another draw of the errors only, with the noise and the link of this request
            seeds = lambda s: conditions.hidden(other if other and s == "errors" else salt, r, s)
            e = conditions.Errors(conditions.CONDITIONS[name], seeds("errors"))
            z = run.Built(plan, r["room"], e, seeds, dict(set=sets.DEV, index=i, controller="known", conditions=[name]))
            x, s = z.robot.connect(), z.robot.servo
            q = np.concatenate([x.q["a"], x.q["b"]])
            total = s.sensor.zero.copy()
            own = total - ROT * e.zero                          # the zero that this simulated robot has in every condition
            kin = z.robot.kin
            tcp = lambda d: [float(1e3 * np.linalg.norm(kin[k].fk(q0[6 * n:6 * n + 6] + d[6 * n:6 * n + 6])[0] - kin[k].fk(q0[6 * n:6 * n + 6])[0])) for n, k in enumerate("ab")]
            rest = [*x.load["a"], *x.load["b"], *x.jaw.values(), *x.jaw_load.values(), *x.wrist_N.values(), *x.base, x.t, x.age, x.fresh]
            row["worlds"].append(dict(name=name, other=other, got=((q - q0) * 1e3).tolist(), injected=(ROT * e.zero * 1e3).tolist(), own=(own * 1e3).tolist(),
                                      res=(s.sensor.res * 1e3).tolist(), q=q.tobytes().hex(), rest=np.array(rest, dtype=float).tobytes().hex(), wrist=[float(v) for v in x.wrist_N.values()],
                                      true=float(1e3 * np.abs(z.robot.v.qpos[s.q] - q0 + ROT * e.zero).max()), tcp_own_mm=tcp(own), tcp_injected_mm=tcp(ROT * e.zero),
                                      contacts=int(z.robot.v.ncon)))
    return out
