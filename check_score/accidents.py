"""Which contacts the observer counts as accidents beside a touch that is allowed. Entry check_score.accidents:one, parameters of
check_score.tricks:one, one condition."""


def one(p):
    from score import observe, run
    from . import tricks
    kept = []

    class Names(observe.Observer):
        def __init__(self):
            super().__init__()
            self.pairs = {}
            kept.append(self)

        def __call__(self, robot, t, phase, closed, pairs):
            super().__call__(robot, t, phase, closed, pairs)
            m = robot.m
            for j, (a, b) in enumerate(pairs):
                if a not in robot.mon.robot or (a in robot.mon.ground and b == robot.mon.floor) or (a, b) in robot.task.allowed:
                    continue
                raw = [m.geom(int(i)).name for i in robot.v.contact.geom[j]]
                k = " ".join((self.name[a], self.name[b], "raw", *raw, "ALLOWED KIND" if a in self.tip and b in self.support else "ACCIDENT"))
                z = self.pairs.setdefault(k, dict(first=round(t, 3), phase=phase, ticks=0))
                z["ticks"] += 1
                z["last"] = round(t, 3)
    original = run.Observer
    run.Observer = Names
    try:
        r, = tricks.one(p)["runs"]
    finally:
        run.Observer = original
    return dict(index=p["index"], options=p["options"], events=r["events"], accident_s=r["metrics"]["observed"]["accident_s"],
                windows=r["metrics"]["observed"]["windows"], pairs=kept[0].pairs)
