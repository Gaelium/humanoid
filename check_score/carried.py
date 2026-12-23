"""What the carried article itself hits: contacts between the article and fixtures that are not its support. No gate looks at
them. Entry for simq: check_score.carried:one, parameters of score.run:one."""
import mujoco as mj
import numpy as np


def one(p):
    from score import observe, run
    kept = []

    class Wide(observe.Observer):
        def __init__(self):
            super().__init__()
            self.hits = {}
            kept.append(self)

        def __call__(self, robot, t, phase, closed, pairs):
            super().__call__(robot, t, phase, closed, pairs)
            if robot.task.furniture:
                return
            now = {}
            for j, (a, b) in enumerate(pairs):
                if a in robot.mon.robot or (a in self.object) == (b in self.object):
                    continue
                other = b if a in self.object else a
                if other in self.support or other == robot.mon.floor:
                    continue
                w = np.zeros(6)
                mj.mj_contactForce(robot.m, robot.v, j, w)
                now[self.name[other]] = now.get(self.name[other], 0.) + max(0., w[0])
            for k, f in now.items():
                z = self.hits.setdefault(k, dict(first=round(t, 3), phase=phase, ms=0., peak_N=0., before=bool(t < robot.task.take)))
                z["ms"] += 5.
                z["peak_N"] = max(z["peak_N"], f)
    original = run.Observer
    run.Observer = Wide
    try:
        runs = run.one(p)["runs"]
    finally:
        run.Observer = original
    return dict(index=p["index"], task=runs[0]["request"]["task"], runs=[dict(condition=r["condition"]["name"], events=r["events"], final=r["hashes"].get("final"),
                verdict=[r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause")], hits=w.hits)
                for r, w in zip([r for r in runs if r["executed"]], kept)])
