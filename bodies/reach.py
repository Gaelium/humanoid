"""Does a refusal of XLeRobot come from the robot or from the planner? Two checks that share no arm solver with it.

    python -m simq smoke --entry bodies.reach:poses --params '{"poses": 20, "starts": 100}'
    python -m simq smoke --entry bodies.reach:blame --params '{"start": 0, "count": 15}'
    python -m simq smoke --entry bodies.reach:blame --params '{"start": 0, "count": 15, "links": [1.02, 1.05, 1.1, 1.2]}'

``poses`` takes hand poses that bodies/arms.py refused while the planner searched, and looks for joint angles by least squares
from many random starts, on MuJoCo's kinematics of the compiled model. ``blame`` plans the same requests on robots that
differ in one thing: longer links, or another fixed height, which is what a lift would give. Their joint torque stays that of the
real one. data/xlerobot_reach.json holds the results of both commands. Every torque there is a ratio to 1.8 N m, the most a joint
may give in the model. That is 1.8 times the rated .981 N m, so 1.0 is already 1.8 times what the servo may hold for long.
"""
from collections import defaultdict
from dataclasses import replace

import numpy as np

import bodies
from fable import kin, world
from rig.record import clean

from . import arms, model, planner, screen, serial

BODY = "xlerobot"
NEAR = .5, np.radians(.5)       # mm and rad that count as found
CLEAR = .005                    # m or rad by which the closed form must miss, so that this tolerance cannot hide a fault
TILT = .10                      # rad of pitch allowed in the second search, the planner's allowance for a closing hand
LINKS = 1.6                     # factor on both links: the reach from the pan axis grows from .46 to .61 m
HEIGHTS = (-.35, -.20, .20, .35)


def refused(cases):
    """[(case, arm, pose, base x, margin)] of the poses that both elbow branches of the closed form refused, by request."""
    from robot import home_domain as domain
    out, solve = [], kin.inverse
    for case in cases:
        seen = {}

        def noted(arm, pose, base=(0., 0., 0.), branch=1):
            q, margin = solve(arm, pose, base, branch)
            if np.ndim(margin) == 0:
                key = arm.tag, tuple(np.round(pose, 6)), round(float(base[0]), 6), arm.slack
                seen[key] = max(float(margin), seen.get(key, -np.inf))
            return q, margin
        kin.inverse = noted
        try:
            prog, why, _ = planner.plan_case(case, domain.conditions(case))
        finally:
            kin.inverse = solve
        if prog is None and why != "payload_over_limit":
            # Poses of the second search, which ignores the heading to name the refusal, have a slack of a full turn.
            out.append((case, why, sorted(((m, *k) for k, m in seen.items() if -np.inf < m < -CLEAR and k[3] < 3.), reverse=True)))
    return out


def numeric(w, tag, pose, x, slack, starts, rng, tilt):
    """Least squares from random starts. The hand must be at ``pose`` (0.5 mm) and point there within ``slack``, with a pitch
    that is off by at most ``tilt``: 0 is what the planner asks. -> best (mm, rad outside the slack, start) and starts that made it."""
    from scipy.optimize import least_squares
    R = kin.hand_axes(np.asarray(pose))
    arm, n = w.arms[tag], "ab".index(tag)
    low, high = arm.lower[1:], arm.upper[1:]

    def off(q):
        pair = [w.stow["a"], w.stow["b"]]
        pair[n] = np.r_[0., q]
        w.set(*pair, (x, 0., 0.))
        p, A = w.tcp(tag)
        angle = np.arccos(np.clip(A[:, 0] @ R[:, 0], -1., 1.))
        pitch = abs(np.arcsin(np.clip(A[2, 0], -1., 1.)) - np.arcsin(np.clip(R[2, 0], -1., 1.)))
        wrong = [max(0., angle - max(slack, tilt)), max(0., pitch - tilt)]
        return 1e3 * (p - np.asarray(pose[:3])), wrong

    def residual(q):
        mm, wrong = off(q)
        return np.r_[mm, 200. * np.array(wrong)]
    best, made = (np.inf, np.inf, -1), 0
    for k in range(starts):
        q = least_squares(residual, rng.uniform(low, high), bounds=(low, high), max_nfev=60).x
        mm, wrong = off(q)
        got = float(np.linalg.norm(mm)), float(np.abs(wrong).max()), k
        made += int(got[0] <= NEAR[0] and got[1] <= NEAR[1])
        best = min(best, got, key=lambda g: max(g[0] / NEAR[0], g[1] / NEAR[1]))
    return best, made


def poses(p):
    """p["poses"] refused poses, taken in turn from the refused requests. A pose the numbers can reach in its
    planned pitch is a fault of the closed form. As a check of the search itself, as many reachable poses are looked for too."""
    from robot import home_domain as domain
    rng, rows = np.random.default_rng(9), []
    with bodies.using(BODY):
        cases = [dict(c, mode="M", **bodies.settings(BODY)) for c in screen.order([0])[:p.get("requests", 15)]]
        found = refused(cases)
        # In turn from every refused request: its nearest miss first, then its others in random order.
        order = [[m[0], *(m[k] for k in 1 + rng.permutation(len(m) - 1))] for _, _, m in found if m]
        named = [(case, why) for case, why, m in found if m]
        picks = [(*named[n], m[k]) for k in range(max(map(len, order), default=0)) for n, m in enumerate(order) if k < len(m)]
        for case, why, (margin, tag, pose, x, slack) in picks[:p["poses"]]:
            w = world.World(world.settings(case, domain.conditions(case)))
            arm = w.arms[tag]
            same, n1 = numeric(w, tag, pose, x, slack, p["starts"], rng, 0.)
            tilted, n2 = numeric(w, tag, pose, x, slack, p["starts"], rng, TILT)
            q = rng.uniform(arm.lower, arm.upper)
            q[0] = 0.
            there, n3 = numeric(w, tag, kin.forward(arm, q, (x, 0., 0.)), x, slack, p["starts"], rng, 0.)
            rows.append(dict(task=case["task"], index=case["index"], request=why, arm=tag, pose=[round(float(k), 4) for k in pose], base=x, slack=slack,
                             closed_form=arms.why(replace(arm, slack=slack), np.array(pose), (x, 0., 0.)), margin=round(margin, 4), same_pitch=[*same, n1],
                             tilted=[*tilted, n2], reachable_pose=[*there, n3]))
    ok = lambda r: r[0] <= NEAR[0] and r[1] <= NEAR[1]
    return clean(dict(rows=rows, poses=len(rows), found_same_pitch=sum(ok(r["same_pitch"]) for r in rows), found_tilted=sum(ok(r["tilted"]) for r in rows),
                control_found=sum(ok(r["reachable_pose"]) for r in rows), starts=p["starts"]))


def other_robots(only=None):
    """{name: changed fields}. ``only``: factors on the links and nothing else. A cart of another height keeps its arms where they stand on it."""
    f = lambda key: model.number(BODY, key)
    size, centre = f("cart_m"), f("cart_centre_m")
    if only:
        return {f"links*{k}": dict(upper_m=k * f("upper_m"), fore_m=k * f("fore_m")) for k in only}
    out = dict(as_it_is={}, longer_links=dict(upper_m=LINKS * f("upper_m"), fore_m=LINKS * f("fore_m")))
    for dz in HEIGHTS:
        out[f"height{dz:+.2f}"] = dict(pan_z_m=f("pan_z_m") + dz, head_top_m=f("head_top_m") + dz, cart_m=[*size[:2], size[2] + dz], cart_centre_m=[*centre[:2], centre[2] + .5 * dz])
    for dz in HEIGHTS:
        out[f"longer_links height{dz:+.2f}"] = dict(out["longer_links"], **out[f"height{dz:+.2f}"])
    return out


def blame(p):
    """Per request the first refusal, and which single change lets the same planner find a motion (torque still counted, and not)."""
    from robot import home_domain as domain
    rows = []
    cases = [dict(c, mode="M", **bodies.settings(BODY)) for c in screen.order([0])[p["start"]:p["start"] + p["count"]]]
    for name, change in other_robots(p.get("links")).items():
        with model.changed(BODY, change), bodies.using(BODY):
            for case in cases:
                if change:                      # only whether a motion exists: no second search to name the refusal
                    skill, prog, _ = planner.search(case, domain.conditions(case))
                    if prog is None:
                        with planner.ignoring():
                            skill, prog, _ = planner.search(case, domain.conditions(case))
                    moves = prog is not None and prog.check["feasible"]
                    detail = dict(load=planner.holding(skill.w, prog)) if moves else {}
                    why = "no_motion" if not moves else None if detail["load"]["ratio"] <= 1. else "payload_over_limit"
                else:
                    _, why, detail = planner.plan_case(case, domain.conditions(case))
                rows.append(dict(robot=name, task=case["task"], index=case["index"], cell=case["cell"], refusal=why, torque=detail.get("load", {}).get("ratio"),
                                 any_heading=detail.get("heading_ignored") == "plan" or None))
    return clean(dict(rows=rows, tasks=verdicts(rows), torque=f"ratio to {serial.TORQUE:.2f} N m, which is {serial.TORQUE / model.number(BODY, 'rated_Nm'):.2f} times the rated {model.number(BODY, 'rated_Nm')} N m"))


def verdicts(rows):
    """{task: {robot: [planned, moves but too heavy, asked]}}"""
    out = defaultdict(lambda: defaultdict(lambda: [0, 0, 0]))
    for r in rows:
        z = out[r["task"]][r["robot"]]
        z[0] += r["refusal"] is None
        z[1] += r["refusal"] == "payload_over_limit"
        z[2] += 1
    return {t: dict(x) for t, x in out.items()}
