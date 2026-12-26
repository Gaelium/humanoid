"""How far is the height of a side return that the camera controller believes from the true one, and what does the planner do with it?
Development only, scores nothing: the true room is known here and nowhere else. Plans directly on this machine, no physics.

    python -m plant.returns heights [CAMERAS [TIMES]]     believed against true, without and with tops (control/see.py), dev150. CAMERAS: so many further draws of the
                                                          camera's own errors per room. TIMES: those errors so many times as large
    python -m plant.returns faces SET [CAMERAS [TIMES [FIRST]]]     the same for the inner face of every return that both find: how far out the planner's room has it, against the true one. Off is
                                                          the plane with most points, on (tops) the one next to the robot (robot/side_view.py). SET: dev150 or homesfive. CAMERAS 0:
                                                          the frame of a scored run. FIRST: other draws, from this seed on
    python -m plant.returns plan OUT.jsonl [on|strip|board] [INDEX ...]     plan with the switches of p3d-steps and mug=either, without and with tops (or board). Without
                                                          INDEX: every request whose believed room the switch changes. A line that OUT has is not planned again
"""
import json
import os
import sys
import time

import numpy as np

import bodies
from score import conditions, controllers, sets
from score.run import sha

STEPS = dict(cabinet=True, rears=True, roomy=True, wide=True, mug="either")
SET, HOT = "dev150", 88.        # degrees C of the CPU package: wait above it
SHIFT, ROTATION, NOISE = .0015, .0007, .0012    # the errors of robot.depth.Synthetic: m, rad, m at one metre


def cool():
    for z in os.listdir("/sys/class/hwmon"):
        if open(f"/sys/class/hwmon/{z}/name").read().strip() == "coretemp":
            while int(open(f"/sys/class/hwmon/{z}/temp1_input").read()) > 1e3 * HOT:
                time.sleep(5)


def true(room):
    """{side: height} of the side returns that stand in the room."""
    out = {room["skirt"]: 1.09} if room.get("skirt") else {}
    return {**out, -room["skirt"]: room["other_return"]} if room.get("other_return") else out


def request(i, name=SET):
    q = sets.request(name, i)
    return q, dict(controllers.brief(q, bodies.settings("outboard155", "broad"), 0), camera_mount=controllers.MOUNT)


def frame(q, case):
    """The frame that a scored run gives the camera controller."""
    return controllers.picture(case, q["room"], conditions.hidden(sets.salt(q["set"]), q, "camera"))


def draws(q, case, n, times=1., first=None):
    """The same view by ``n`` cameras with other errors. ``first``: 610000000 gives the draws of the separate check of 24 December 2026."""
    from fable import hardware
    from fable.world import settings, stub_plan
    from robot import depth, home_view
    _, m, v, _, _ = hardware.build(settings(case, q["room"]), stub_plan())
    cam = home_view.calibration(controllers.MOUNT)
    for k in range(n):
        yield cam, depth.Synthetic(cam, (77000000 + 1000 * q["index"] if first is None else first + 1009 * q["index"]) + k, shift=times * SHIFT, rotation=times * ROTATION, noise=times * NOISE).read(m, v)


def believed(case, given, **more):
    """The room that the camera controller believes, without planning in it."""
    plan = controllers._plan
    controllers._plan = lambda case, room, options, think_s=0.: controllers.Plan(believed=room)
    try:
        return controllers.camera(case, *given, **{**STEPS, **more})
    finally:
        controllers._plan = plan


def heights(room, side):
    """[(first x, last x, height)] of one side return as believed. The partition behind it is left out."""
    return [(w["start"], w["end"], w["height"]) for w in (room or {}).get("observed_sides", ()) if w["sign"] == side and not w.get("partition")]


def errors(q, plan):
    """{side: (true height, [believed minus true over the length of the return, m])}. [] : the return is not in the believed room at all."""
    d, out = q["room"], {}
    a, b = d["drive"] + d["front"] - .156, d["drive"] + d["wall"] - .35 - .05         # the last 50 mm: there rears puts a partition 2 m high
    for side, top in true(d).items():
        out[side] = top, [round(h - top, 4) for x, y, h in heights(plan.believed, side) if y > a + .005 and x < b - .005]
    return out


def table(rows):
    """One line per switch: over all returns in rooms that the estimate got through."""
    for name in ("off", "on"):
        e = [min(x) for r in rows for x in [r[name]] if x]
        lost = sum(not r[name] for r in rows)
        low, high = [x for x in e if x < 0.], [x for x in e if x > .05]
        flat = [x for x in e if 0. <= x <= .05]
        print(f"tops {name:3}: {len(rows)} returns; not found {lost}; too low {len(low)}" + (f" (by {1e3 * min(map(abs, low)):.0f} to {1e3 * max(map(abs, low)):.0f} mm)" if low else "")
              + f"; 0 to 50 mm above the true top {len(flat)}" + (f" (least {1e3 * min(flat):.1f} mm)" if flat else "")
              + f"; more than 50 mm too high {len(high)}" + (f" (by {1e3 * min(high):.0f} to {1e3 * max(high):.0f} mm, half of them by {1e3 * float(np.median(high)):.0f} or more)" if high else ""))


def measure(cameras=0, times=1.):
    rows, unseen = [], 0
    for i in range(150):
        cool()
        q, case = request(i)
        if not true(q["room"]):
            continue
        for k, given in enumerate(draws(q, case, cameras, times) if cameras else [frame(q, case)]):
            off, on = believed(case, given), believed(case, given, tops=True)
            if off.believed is None:
                unseen += 1
                continue
            a, b = errors(q, off), errors(q, on)
            rows += [dict(index=i, camera=k, side=s, true=a[s][0], off=a[s][1], on=b[s][1]) for s in a]
    print(f"{len({r['index'] for r in rows})} rooms with side returns, {cameras or 1} camera(s) each, errors {times:g} times; {unseen} frames without an estimate")
    table(rows)
    for side, name in ((1, "left, away from the camera"), (-1, "right, beside the camera")):
        print(name)
        table([r for r in rows if r["side"] == side])
    return rows


def faces(name="dev150", cameras=0, times=1., first=None):
    """-> rows (index, camera, side, off, on): believed minus true inner face, mm. Above 0 it is believed too far out, and the arm may meet the return."""
    rows, lost, unseen = [], [0, 0], 0
    for i in range(dict(dev150=150, homesfive=300)[name]):
        cool()
        q, case = request(i, name)
        room = q["room"]
        if not true(room):
            continue
        for k, given in enumerate(draws(q, case, cameras, times, first) if cameras else [frame(q, case)]):
            both = [believed(case, given, **more).believed for more in ({}, dict(tops=True))]
            if None in both:
                unseen += 1
                continue
            for side in true(room):
                e = [[1e3 * (w["clear"] - .5 * room["aisle"] + .021) for w in d.get("observed_sides", ()) if w["sign"] == side and not w.get("partition")] for d in both]
                lost = [n + (not x) for n, x in zip(lost, e)]
                if all(e):
                    rows.append((i, k, side, round(e[0][0], 1), round(e[1][0], 1)))
    print(f"{name}, {cameras or 1} camera(s) per room{'' if cameras else ' (the scored frame)'}, errors {times:g} times: {len(rows)} returns in {len({r[0] for r in rows})} rooms; not found {lost[0]} without and {lost[1]} with tops; {unseen} frames without an estimate")
    for n, what in ((3, "off"), (4, "on")):
        e = np.array([r[n] for r in rows])
        print(f"  tops {what:3}: {e.min():.1f} to {e.max():.1f} mm, median {np.median(e):.1f}; too far out {np.sum(e > 0)}, by more than 5 mm {np.sum(e > 5)}; more than 10 mm too near {np.sum(e < -10)}")
    for r in rows:
        if r[3] != r[4]:
            print(f"  request {r[0]}, camera {r[1]}, side {r[2]:+d}: {r[3]} mm without, {r[4]} with")
    return rows


def plans(out, how, indexes):
    have = {(r["index"], r["tops"]) for r in map(json.loads, open(out))} if os.path.exists(out) else set()
    for i in indexes or range(150):
        q, case = request(i)
        given = frame(q, case)
        off, on = believed(case, given), believed(case, given, **how)
        if not indexes and off.believed == on.believed:
            continue
        for more, room in (({}, off), (how, on)):
            tops = "board" if "board" in more else more.get("tops", False)
            if (i, tops) in have:
                continue
            cool()
            t = time.process_time()
            p = controllers.camera(case, *given, **STEPS, **more)
            notes = p.prog.notes if p.prog is not None else {}
            row = dict(index=i, task=q["task"], cell=q["cell"], tops=tops, planned=p.prog is not None, refusal=p.refusal, path=sha(p.prog.recipe()) if p.prog is not None else None,
                       room=sha(p.believed), clearance_mm=notes.get("clearance_mm"), think_s=notes.get("think_s"), extra_mm=(p.info.get("roomy") or {}).get("extra_mm"), wide=bool(p.info.get("wide")),
                       errors={str(s): e for s, e in errors(q, room).items()}, cpu_s=round(time.process_time() - t, 1))
            with open(out, "a") as f:
                f.write(json.dumps(row, default=float) + "\n")
            print(json.dumps(row, default=float), flush=True)


def main():
    if sys.argv[1] == "heights":
        measure(*(f(x) for f, x in zip((int, float), sys.argv[2:])))
    elif sys.argv[1] == "faces":
        faces(*(f(x) for f, x in zip((str, int, float, int), sys.argv[2:])))
    else:
        more = sys.argv[3:]
        how = dict(on=dict(tops=True), strip=dict(tops="strip"), board=dict(board=True))[more.pop(0) if more and not more[0].isdigit() else "on"]
        plans(sys.argv[2], how, [int(x) for x in more])


if __name__ == "__main__":
    main()
