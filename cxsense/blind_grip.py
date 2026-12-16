"""cxblind01 controller and scorer. Proposed open grip, no path or task credit."""
from collections import Counter
from math import atan2, radians
import time

import numpy as np

from robot import home_view

from . import angles, axis, blind_scene as scene, study, transfer_checks

METHODS = ("S", "U0", "U", "UT", "UV", "C")
BRIEF = dict(task="mug", camera_mount="right", mode="M", seed=0)


def central(first, axis_choice, directed):
    """A body-directed grasp is a hypothesis, not evidence for a loop."""
    room, stats = directed
    if room is not None or stats["refusal"] != "stem_unknown":
        return room, dict(stats)
    body, base = axis_choice
    if body is None:
        raise ValueError("Stem estimation requested without a body")
    eye = first.camera.eye
    phi = atan2(body["y"]-eye[1], body["x"]+body["drive"]-eye[0])
    return dict(body, yaw=phi), dict(base, direction="assumed_bearing")


def observe(frames):
    choices = {"S": angles.choose(frames, "S")}
    for method in ("U0", "U", "UT", "UV"):
        choices[method], _ = axis.treatment(frames, method)
    choices["C"] = central(frames["R"], choices["U0"], choices["U"])
    return choices


def clearance(skill, ctx, q, threshold):
    """Use frozen Planner gates. Report the loss witness and capped distances."""
    p, w = skill.p, skill.w
    bounded = p.within(q)
    room, pair, fixed = p.clearance(ctx, q)
    _, own, grasp, _ = w.clearance(held=ctx.held)
    valid = bounded and fixed and room >= threshold
    if not bounded:
        pair = ("joint", "limit")
    return dict(clear=bool(valid), witness=pair if not valid else None, bounded=bool(bounded),
                room_mm=float(1000*room), own_mm=float(1000*own), grip_adjusted_mm=float(1000*grasp),
                grip_pair=w.grasp_pair, housing_mm=float(1000*w.housing()))


def contexts(skills, base, tag, gap):
    if not (tag in ("a", "b") and 0. < gap <= .104):
        raise ValueError("Unrecognized jaw command")
    gaps = (gap, .092) if tag == "a" else (.092, gap)
    return skills.Context(base=base), skills.Context(base=base, held=tag, gaps=gaps)


def propose(room):
    """No model choices or labels from the true article. Fixed first top grasp."""
    from fable import skills
    skill = skills.PickPlace(dict(BRIEF), room)
    robot = transfer_checks.robot_xml(skill.w.xml)
    stow = np.stack([skill.w.stow[t] for t in "ab"])
    origin = np.array([room["x"]+room["drive"], room["y"], room["z"]])
    g = skill.grasps(origin, *skills.goal_pose(room))[0]
    if not g.family.startswith("top") or g.tcp[4] != skills.DOWN:
        raise ValueError("Expected the first top grasp")
    gap = min(.104, g.width+.026)
    effort = skills.squeeze(room, g.force)
    failures = Counter()
    for shift in skill.stops():
        base = room["drive"]+shift
        if not skill.p.ok(skills.Context(base=base), stow, skills.FLOOR):
            failures["stow"] += 1
            continue
        for i, tag in enumerate("ab"):
            _, ctx = contexts(skills, base, tag, gap)
            for branch in (1, -1):
                q = stow.copy()
                q[i], margin = skills.kin.inverse(skill.w.arms[tag], g.tcp, (base, 0., 0.), branch)
                if margin < 0. or not skill.p.within(q):
                    failures["reach"] += 1
                elif not skill.fits(tag, g, gap):
                    failures["fit"] += 1
                elif not skill.p.ok(ctx, q, skills.NEAR):
                    failures["grip"] += 1
                else:
                    command = dict(base=base, tag=tag, branch=branch, tcp=g.tcp.tolist(), gap=gap,
                                   effort_N=effort, stow=stow.tolist(), q=q.tolist())
                    return dict(robot=robot, command=command, failures=dict(failures))
    return dict(robot=robot, command=None, failures=dict(failures))


def lock(frames):
    """Select all proposals from optical inputs only. Identical rooms may reuse a proposal."""
    choices = observe(frames)
    plans, cache = {}, {}
    for method, (room, _) in choices.items():
        if room is None:
            plans[method] = dict(command=None, failures={"optical": 1})
            continue
        key = study.compact(room)
        if key not in cache:
            t = time.process_time()
            proposal = propose(room)
            cache[key] = dict(**proposal, computed_by=method, cpu_s=round(time.process_time()-t, 6))
        plans[method] = cache[key]
    return choices, plans


def scorer(case, world, profile, ref):
    """Construct only after the estimates and proposals on both signs are final."""
    from fable import skills
    with scene.loop(profile, ref["sign"]):
        _, _, state, xml = home_view.initial(case, world)
        identity = scene.identity(xml, state)
        skill = skills.PickPlace(dict(BRIEF), world)
    if any(ref[k] != v for k, v in identity.items()) or skill.w.xml != xml:
        raise ValueError("Optical reset differs from the scoring model")
    return skill


def replay(skill, command):
    """Apply frozen base, both joint vectors and gaps. Never solve a new pose."""
    from fable import skills
    start, grip = contexts(skills, command["base"], command["tag"], command["gap"])
    a = clearance(skill, start, np.asarray(command["stow"]), skills.FLOOR)
    b = clearance(skill, grip, np.asarray(command["q"]), skills.NEAR)
    return dict(stow=a, grip=b, clear=a["clear"] and b["clear"])


def consistent(decisions, aliases):
    """Require identical decisions when the full input used was identical."""
    a, b = decisions
    if not aliases["R"]:
        return
    for method in METHODS:
        left, right = a[method], b[method]
        if left["second"] != right["second"]:
            raise ValueError("Different acquisition request on identical first input")
        if left["second"] is not None and not aliases[left["second"]]:
            continue
        fields = ("estimate_sha256", "command_sha256", "refusal", "direction", "accepted")
        if any(left.get(k) != right.get(k) for k in fields):
            raise ValueError("Identical observations gave different decisions")


def score(entry, frames):
    locked = [lock(pair) for pair in frames]
    case, world = angles.scene(entry["layout"], 0)
    scorers = [scorer(case, world, entry["profile"], ref) for ref in entry["cases"]]
    decisions = []
    for i, (sign, (choices, plans)) in enumerate(zip(scene.SIGNS, locked, strict=True)):
        truth = dict(world, yaw=angles.wrap(world["yaw"]+radians(sign)))
        records = axis.score(truth, choices)
        for method, r in records.items():
            plan = plans[method]
            if plan.get("robot", entry["cases"][i]["robot"]) != entry["cases"][i]["robot"]:
                raise ValueError("Planning robot changed")
            cmd = plan["command"]
            checks = [replay(s, cmd) for s in scorers] if cmd is not None else None
            r.update(plan=plan, checks=checks, clear=checks is not None and checks[i]["clear"],
                     other_clear=checks is not None and checks[1-i]["clear"],
                     command_sha256=study.digest(study.compact(cmd).encode()) if cmd else None)
        decisions.append(records)
    consistent(decisions, entry["aliases"])
    return dict(layout=entry["layout"], profile=entry["profile"], hidden=entry["hidden"],
                parent=study.digest(study.compact(entry).encode()), decisions=decisions)
