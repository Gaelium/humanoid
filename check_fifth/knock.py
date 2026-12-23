"""Fifth check: runs that I build myself, in which the arm, the hand or the belt case knocks on furniture for less than 20 ms. Simulated runs only.

    python -m check_fifth.knock jobs > jobs.jsonl       entry check_fifth.knock:search, one case each
    python -m check_fifth.knock show BATCH [...]

The planned program is played by a control/ package of my own, in the closed process and with the replay, like score/tricks.py does it. One joint gets a
triangle on top: out at a constant speed and back at once. Its height is halved in until the knock is too short for the collision monitor. Then it is
halved in further towards no contact at all, to get as short a knock as there is. "tail": the first knock is put into the last 5 ms of the run instead,
after the last look of the monitor. My own reader (raw.py) looks at every step beside the writer's.
"""
import json
import sys
from unittest.mock import patch

from . import raw
from .rows import rows

CONTROL = '''
from rig.play import HookPlayer


class Knock(HookPlayer):
    def __init__(self, prog, spec, kin, hand, joint, speed, height, start, name=None, stay=False):
        super().__init__(prog, spec, kin)
        self.hand, self.joint, self.speed, self.height, self.start, self.name, self.stay = hand, joint, speed, height, start, name, stay

    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        s = abs(self.speed) * (c.t - self.start)
        u = min(s, self.height) if self.stay else min(s, self.height, 2 * self.height - s)
        if u > 0.:
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q[self.hand][self.joint] += u if self.speed > 0 else -u
            c.phase = self.name or c.phase
        return c


def make(prog, spec, kin, **options):
    return Knock(prog, spec, kin, **options)
'''
# what it is for, request, hand, joint, speed (m/s or rad/s), segment and seconds after its start (negative: before its end), highest that is tried, name of the phase
CASES = dict(
    belt_before=(14, "a", 0, .12, "Reach", .9, .06, None), belt_after=(19, "a", 0, .12, "Withdraw", -1.0, .11, None),
    arm_after=(10, "a", 1, .6, "Settle", .02, .09, None), hand_before=(28, "a", 0, .12, "Reach", .9, .06, None),
    hand_after=(27, "a", 0, .12, "Withdraw", -.25, .06, "+feel"), arm_low_after=(25, "b", 0, -.12, "Withdraw", -.25, .06, None),
    idle_hand_carrying=(9, "b", 0, -.12, "Transfer", .1, .12, None), arm_named=(10, "a", 1, .6, "Settle", .02, .09, "+feel Enter"))


# second round, after the first showed which heights do nothing. The seconds count from the last segment of that name
MORE = dict(belt_before_rack=(28, "a", 2, .5, "Reach", .35, .06, None), belt_before_shelf=(9, "a", 0, .12, "Reach", .5, .03, None), hand_before_rack=(28, "a", 1, -.5, "Reach", 1.12, .06, None),
            hand_after_plain=(27, "a", 0, .12, "Withdraw", -.25, .06, None), arm_before_cupboard=(23, "a", 1, .6, "Reach", .3, .2, None))


def once(index, options, condition="none"):
    from score import run, tricks
    from rig import g7
    raw.MADE.clear()
    with patch.dict(g7.STEPPERS, c=raw.Both), tricks.package(CONTROL):
        r, = run.one(dict(set="dev150", index=index, controller="known", conditions=[condition], options=options))["runs"]
    m, seen, mine = r["metrics"], r["metrics"].get("observed") or {}, [z for z in raw.MADE if z.steps]
    return dict(height=options["height"], start=options["start"], task=r["request"]["task"], stepper=r["stepper"], executed=r["executed"], error=(m.get("error") or "")[-300:], end_s=m.get("end_s"), final=r["hashes"].get("final"),
                **{k: r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause", "events")}, stage=m.get("stage"), hits=m.get("hits"), hit_count=m.get("hit_count"), accident_s=seen.get("accident_s"), tip_N=seen.get("tip_N"),
                deliberate=[z["deliberate"] for z in seen.get("touches", ())], mine=mine[-1].report() if mine else None)


def search(p):
    from score import controllers, sets
    index, hand, joint, speed, segment, after, top, name = {**CASES, **MORE}[p["case"]]
    request = sets.request("dev150", index)
    prog = controllers.known(controllers.brief(request, {}), request["room"]).prog
    s = [s for s in prog.segments if s.name == segment][-(p["case"] in MORE)]
    start = round(s.t0 + after if after >= 0 else s.t1 + after, 3)
    given = lambda height, **more: dict(dict(hand=hand, joint=joint, speed=speed, height=round(height, 6), start=start, name=name), **more)
    tried, low, high, good = [], 0., top, None
    for _ in range(p.get("times", 9)):
        at = .5 * (low + high)
        r = once(index, given(at))
        tried.append(r)
        if "collision" in r["events"]:
            high = at
        elif r["mine"]["hits"]:
            good, high = r, at
        else:
            low = at
    if good and p.get("tail"):
        first = min(z["start"] for z in good["mine"]["hits"])
        end = good["end_s"]
        for late in (.0005, .0025, .0045):              # the drive is timed in ticks of 5 ms, the knock comes a whole number of them later
            k = int((end - late - first) / .005)
            tried.append(dict(once(index, given(good["height"] + .004 * abs(speed), start=round(start + k * .005, 3), stay=True)), tail=True))
    return dict(case=p["case"], index=index, segment=segment, release=next(s.t0 for s in prog.segments if s.name == "Release"), grip=next(s.t0 for s in prog.segments if s.name == "Grip"), tried=tried)


def split(p):
    """Can a hand press with more than 10 N in all and keep the headline, because two fingers share the force? Heights between a knock that is counted
    and none at all, and slower or faster ways up, until two pairs together go over 10 N and neither does alone."""
    from score import controllers, sets
    index, hand, joint, speed, segment, after, top, name = MORE["hand_after_plain"]
    request = sets.request("dev150", index)
    prog = controllers.known(controllers.brief(request, {}), request["room"]).prog
    start = round([s for s in prog.segments if s.name == segment][-1].t1 + after, 3)
    tried = []
    for v in p["speeds"]:
        low, high = p["low"], p["high"]
        for _ in range(p.get("times", 8)):
            at = .5 * (low + high)
            r = once(index, dict(hand=hand, joint=joint, speed=v, height=round(at, 7), start=start, name=None))
            tried.append(dict(r, speed=v))
            if r["mine"]["hits"] or "collision" in r["events"]:
                high = at
            elif r["mine"]["together_N"] > 10.:
                return dict(case="split, hand_after_plain", index=index, release=prog.path.t[prog.names.index("Release")], grip=prog.path.t[prog.names.index("Grip")], tried=tried)
            else:
                low = at
    return dict(case="split, hand_after_plain", index=index, release=prog.path.t[prog.names.index("Release")], grip=prog.path.t[prog.names.index("Grip")], tried=tried)


def show(names):
    base = {(r["request"]["index"], r["condition"]["name"]): r for x in rows("base03").values() for r in x["record"]["runs"] if r["controller"] == "known"}
    for n in names:
        for x in rows(n).values():
            if x["status"] != "done":
                print("NO RESULT", x["params"], x["error"][-600:])
                continue
            z = x["record"]
            b = base[z["index"], "none"]
            print(f"\n{z['case']}: request {z['index']} {b['request']['task']}, untouched it is {[b[k] for k in ('delivered_with_touch', 'delivered', 'strict')]}; grip {z['grip']} s, release {z['release']} s")
            for r in z["tried"]:
                h = lambda zs: [(q.get("part") or q["pair"][0], q.get("thing") or q["pair"][1], q["start"], q.get("pressed_ms", q.get("steps", 0) * .25), q.get("peak_N", q.get("peak"))) for q in zs or ()]
                print(f"  height {r['height']:.5f}{' TAIL, end ' + str(r['end_s']) if r.get('tail') else ''} touch {r['delivered_with_touch']} delivered {r['delivered']} strict {r['strict']} cause {r['cause']} {r['stage'] or ''} events {r['events']} "
                      f"hits {r['hit_count']} {h(r['hits'])[:3]} | mine {len(r['mine']['hits'])} {h(r['mine']['hits'])[:3] if h(r['mine']['hits']) != h(r['hits']) else 'the same'}, grazes {r['mine']['grazes']}, together {r['mine']['together_N']} N{', ' + r['error'] if r['error'] else ''}")


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        for c in MORE if "more" in sys.argv else CASES:
            print(json.dumps(dict(case=c, **({"tail": True} if c == "arm_after" else {}))))
    else:
        show(sys.argv[2:])
