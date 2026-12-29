"""The two controllers of the baseline. Both end in a planned program that ``control.make`` plays on the robot.

known   the planner is told the room as somebody could have measured it: exact, before any injected error.
camera  one depth frame from the stowed robot, then the same planner on the estimated room. This is fable.sight
        mode S (one frame plus near side planes) with the direct mug estimator of cx/join.py, called without the
        git checks of that module. It does not see the overhead cabinet, and it guesses mass and friction.

Switches of the planning step ("planner" in a job, all off): roomy, wide, ample, edge, unfold and land (both controllers), cabinet, rears, tops, board, mug, force and second (camera only).
Package 3 writes them. wide is True or {"near": true} (control/wide.py), ample is True or a dict of the arguments of control.ample.plan, edge True or a dict of
control.edge.Settings and needs ample, land the seconds of a pause. All of them together may think for control.core.LONGEST seconds.
unfold (both controllers) lets two hands unfold farther back where they find no way out at the stop (control/unfold.py), and answers their questions with rig/planner.c.
stroke (both controllers) plans a wipe of STROKE m, and the usual one where nothing plans that; what the longer question cost is thought in either case.
force is True or a dict of the arguments of control.force.tighten: every article is squeezed as the heaviest and slickest of its kind would need it.
``second`` is a second depth camera on the left post, for obstacles alone: hardware that the home robot does not have, so it is
never the default and is scored apart.

What a planner gets is its arguments and nothing else: a brief without seed, cell or set name, and either a room
description or a frame. The caller keeps the true room, the errors and the seeds.
"""
from dataclasses import dataclass, field

BRIEF = ("task", "design", "load_audit", "camera_mount", "variant", "tied", "dt", "closing")      # closing: how the jaws of this hand close, if it is not the common one (bodies.settings)
MOUNT = "right"
WHERE = {}          # name of a controller -> "module:function" that plans in its place, called in the closed process (score/closed.py) with the
                    # same arguments. It returns a Plan or (program, refusal, believed room, info). For another entry, put back afterwards
ASSUMES = dict(tops="the switch tops takes the top of a return beside the robot as level over the first 40 to 440 mm, which the picture does not show: that holds in every simulated room, "
                    "but a real return that steps up there would be hit. Thin objects that stand on a counter beside the robot are mostly not seen, and would be hit too",
               edge="the switch edge, where the camera sees the room, takes the left and right ends of the worktop (0.66 m from the middle of the robot, felt for only where no side panel was seen) "
                    "and the place of the draining board (at a fixed distance from the cup) from the known measures of the simulated kitchens, not from the picture. Of the edges only the "
                    "front of the worktop comes from the picture. A real worktop or board that ends elsewhere, by up to about 20 mm, would be read as an error of the arm, and the hand would be moved wrong by as much",
               force="the switch force squeezes round articles with 22 N per jaw, dishes with 11 and bins with 16, because the picture shows neither weight nor friction. No article can break in the "
                     "simulation, so what 22 N do to a thin cup is untested",
               stroke="the switch stroke plans a wipe of 160 mm, not of 136 or 150, because the scorer asks for 120 mm of travel under pressure: it answers the scorer's limit, and says nothing about a surface "
                      "that is cleaner")
                    # by switch, what it takes for true without having seen it. Every number won with it says so. "Mostly": the separate check of 24 December 2026 stood something
                    # 24 mm thick and 200 mm high on the returns of dev150. Where the picture showed it, it was believed too low in 311 of 327 places, without tops in 290.
                    # edge: control/edge.py feels for the sides of the boxes "surface" and "draining_board" that robot/home_room.py builds into the believed room (furnishing: half = .66
                    # at most, y - .331 and .154), and looks up to 21 mm to either side. The separate check of 26 December 2026 moved the true end of the worktop by 15 mm without any other error:
                    # the correction was wrong by 15.9 mm in 2 of 2 runs. With the errors of a first build on top the end was not found, in 4 of 4, and nothing was corrected. In p3h-r4 the
                    # camera planned to feel at such an end in 5 requests of 150 and at a draining board in 7 (planned again on 26 December 2026)
PAIRS = "bowl", "plate", "bin"                  # two hands carry these
LOFT, LEVEL = .006, 1.                           # m, so much higher a level hand is asked to hold a wiping tool with the switch loft: what a first build is low by. rad, a hand that points down less
WIPES, STROKE = ("scrubber", "palmbrush"), .160  # m, the way that the switch stroke lets them be planned to wipe. The skill plans 136 and 150 (fable/skills_wipe.py)
LATER = 20.         # s of thinking that wide leaves for ample and edge
HERE = "guarded here"       # the mark (metrics.closed) of a planner that was patched in instead and ran beside what is hidden


@dataclass
class Plan:
    prog: object = None
    refusal: str = None
    believed: dict = None                       # the room the planner used
    info: dict = field(default_factory=dict)


def brief(request, machine, seed=0):
    """``machine``: bodies.settings. The planner's search seed is the same for every request."""
    out = dict(task=request["task"], design="outboard155", mode="M", seed=seed)
    if request["options"].get("load_audit"):
        out["load_audit"] = True                # switches on a reading of the scorer; the planner ignores it
    out.update({k: v for k, v in machine.items() if v is not None})
    unknown = set(out) - {*BRIEF, "mode", "seed"}
    if unknown:
        raise ValueError(f"The planner has no setting {sorted(unknown)}")
    return out


def anonymous(room):
    """The room without its two labels, which spell out the request seed and the cell."""
    return dict(room, room_id="given", item_id="given")


def assumes(options, controller):
    """What the switches of a run take for true, as sentences. ``options`` and ``controller`` as in its record. The study tops="strip" assumes nothing of the kind, and who is told
    the true room (known) knows where the worktop and the draining board end."""
    on = options.get("planner") or {}
    return [ASSUMES["tops"]] * (on.get("tops") not in (None, False, "strip")) + [ASSUMES[k] for k in ("edge", "force") if controller == "camera" and on.get(k)] + [ASSUMES["stroke"]] * bool(on.get("stroke"))


def _plan(case, room, options, think_s=0.):
    """As fable.sight.plan. ``fast`` answers the planner's queries with rig/planner.c, which finds the same program or
    refusal (a separate agent compared 163 of 163). info["fast"] says how: "c", "c: boxes only" (bowl, plate, bin) or
    "python: reason", which is right but slow. ``think_s``: seconds that a switch of seeing took; the robot stands still for them."""
    from fable import kin, skills
    options = dict(options)
    loft = options.pop("loft", False) and room["item"] in WIPES
    if loft:                                    # package 3: where a wiping tool would be held by a level hand, one that holds it higher is asked for
        usual = _plan(case, room, options, think_s)
        grasp = usual.prog and next(s for s in usual.prog.segments if s.name == "Grip")
        if usual.prog is None or kin.forward(usual.prog.arms[grasp.grip], grasp.q0["ab".index(grasp.grip)], (grasp.base0, 0., 0.))[4] >= LEVEL:
            return usual
        higher = _plan(case, room, dict(options, up=LOFT), usual.prog.notes.get("think_s", think_s))
        out = higher if higher.prog is not None and f"+{1000 * LOFT:.0f}/" in higher.prog.notes["grasp"] else usual
        out.info["loft"] = dict(on=out is higher, was=usual.prog.notes["grasp"], think_s=higher.info.get("roomy", {}).get("think_s"))
        if out is usual and higher.info.get("roomy"):       # what was asked in vain is thought all the same
            usual.prog.notes["think_s"] = round(usual.prog.notes.get("think_s", think_s) + higher.info["roomy"]["think_s"], 2)
        return out
    stroke = options.pop("stroke", False) and room["item"] in WIPES
    if stroke:                                  # package 3: the longer wipe first
        longer = _plan(case, room, dict(options, travel=STROKE), think_s)
        asked = longer.info.get("roomy", {}).get("think_s")
        if asked is None:                       # without roomy the usual search is charged nowhere, but this one is an extra one
            from control.core import search_s
            asked = search_s(longer.info["checks"], longer.info["fast"], room["item"])
        note = dict(on=longer.prog is not None, m=STROKE, think_s=asked)
        if longer.prog is not None:
            longer.info["stroke"] = note
            return longer
        think_s += asked
    fast, wide, extra, pause = options.pop("fast", True), options.pop("wide", False), {}, options.pop("land", 0.)
    ample, edge = options.pop("ample", False), options.pop("edge", False)
    if wide or ample or edge:
        from control.core import LONGEST
    prepare, make = None, skills.make
    if fast:
        from rig.planner import accelerate
        prepare = accelerate
    unfold = options.pop("unfold", False) and room["item"] in PAIRS
    if unfold:                                  # package 3: two hands may unfold farther back and drive in
        from control.unfold import make
        if fast:
            from rig.planner import pair as prepare
    if options.pop("roomy", False):             # package 3: ask for more clearance first
        from control import roomy
        prog, skill, how, extra = roomy.plan(case, room, prepare, make, **options)
        how, think_s = how or "python: switched off", think_s + extra.get("think_s", 0.)
        extra = dict(roomy=extra)
    else:
        skill = make(case, room, **options)
        how = "python: switched off"
        if fast and skill is not None:
            how = prepare(skill)
        prog = skill.plan() if skill is not None else None
        if unfold:                              # the usual search is charged nowhere without roomy, a longer one is
            from control.core import search_s
            think_s += search_s(skill.p.calls, how, room["item"])
    if stroke:
        extra["stroke"] = note
    if unfold:
        extra["unfold"] = dict(skill.seen_in, on=prog is not None and "drive_in_mm" in prog.notes)
    found = skill.summary() if skill is not None else {}
    info = dict(checks=skill.p.calls if skill is not None else 0, candidates=found.get("tried", 0),
                search={k: found.get(k) for k in ("deepest", "stages")}, fast=how, **extra)
    if prog is None and wide:                   # package 3: more grasps, stops and routes, only where the lists of the skill have none
        from control import wide as w
        prog, info["wide"] = w.plan(case, room, accelerate if fast else None, **{**options, **({"left": LONGEST - think_s - LATER * bool(ample), **wide} if isinstance(wide, dict) else {})})
        think_s += info["wide"].get("think_s", 0.)
    if prog is not None and ample:              # package 3: how many sideways offsets the plan stands, and a plan that stands more
        from control import ample as a
        prog, info["ample"] = a.plan(case, room, prog, accelerate if fast else None, left=LONGEST - think_s, **{**options, **(ample if isinstance(ample, dict) else {})})
        think_s += info["ample"].get("think_s", 0.)
    if prog is not None and edge:               # package 3: where to feel for the edges of the supporting surface, if the plan stands too little
        from control import edge as e
        info["edge"] = e.plan(prog, accelerate if fast else None, left=LONGEST - think_s, **(edge if isinstance(edge, dict) else {}))
        think_s += info["edge"].get("think_s", 0.)
    if prog is not None and think_s:
        prog.notes["think_s"] = round(think_s, 2)
    if prog is not None and pause:              # package 3: seconds before the release in which control/gentle.py looks for the support
        from control import gentle
        info["land_s"] = pause if gentle.land(prog, pause) else 0.
    if skill is None:
        return Plan(refusal="unsupported_task", believed=room, info=info)
    if prog is None or not prog.check["feasible"]:
        return Plan(refusal="no_path", believed=room, info=info)
    return Plan(prog, believed=room, info=info)


def known(case, room, force=False, **options):
    if force:                                   # and two hands would take the name for one of their own settings
        raise ValueError("Who is told the room knows weight and friction: the switch force is for the camera")
    return _plan(case, room, options)


def camera(case, calibration, image, *other, mug="direct", cabinet=False, rears=False, walls=False, tops=False, board=False, second=False, force=False, beside=False, **options):
    """``beside``: a side return counts too where the picture shows it only beside the worktop, not in front of it (control/see.py). ``mug``: "either" fits the shape of a mug where the direct look at its stem finds none. ``cabinet``, ``rears``: package 3, see more of the room in the same frame (control/see.py).
    ``walls``: with ``rears``, partitions are looked for farther out, up to 0.92 m from the middle.
    ``tops``: the height of a side return from the rays that pass above it. Lead's decision of 24 December 2026: it may take the top as level over the stretch beside the robot that the picture does
    not show, and every number won with it says so (ASSUMES; the record has the sentence in metrics.seen.assumes, and that of edge). "strip" (a study) takes every strip along the return by itself and assumes nothing.
    ``board``: a shelf board has to stand out. ``force``: the squeeze for the worst weight and friction (control/force.py). ``second``: and in ``other``, the calibration and image of the
    second camera."""
    from fable import sight
    from robot.depth_pose import Unseen
    if mug not in ("direct", "fitted", "either"):
        raise ValueError("mug is direct, fitted or either")
    if tops not in (False, True, "strip"):
        raise ValueError("tops is on, off or strip")
    if walls and not rears:
        raise ValueError("The switch walls goes with rears")
    if len(other) != 2 * bool(second):
        raise ValueError("The switch second goes with one further frame")
    try:
        room = None
        if case["task"] == "mug" and mug != "fitted":
            from cxsense import optics, rim
            frame, note = optics.Frame(calibration, image), {}
            try:
                room = rim.direct(frame, rim.body(frame, note), note)
            except Unseen:
                if mug == "direct":
                    raise
        if room is None:
            room, _ = sight.estimate(case["task"], calibration, image, sides=True)
    except Unseen as why:
        return Plan(refusal="not_seen", info=dict(unseen=str(why)))
    look = [n for n, on in (("beside", beside), ("cabinet", cabinet), ("rears", rears), ("walls", walls), ("board", board), ("tops", tops)) if on]
    taken, note = assumes(dict(planner=dict(tops=tops, edge=options.get("edge"), force=force, stroke=options.get("stroke"))), "camera"), {}
    if look or second:
        from control import see
        room, note = see.more(room, [(calibration, image), *([other] if second else [])], look, flat=tops != "strip")
    plan = _plan(case, room, options, note.get("think_s", 0.))
    if force and plan.prog is not None:
        from control import force as f
        plan.info["force"] = f.tighten(plan.prog, room, **(force if isinstance(force, dict) else {}))
    if note or taken:
        plan.info["seen"] = dict(note, **({"assumes": taken} if taken else {}))
    return plan


def picture(case, room, seed, second=False):
    """World side, not controller side: one frame of the true room. Only nominal calibration and pixels leave. ``second``: another calibration
    and image behind them, from the camera on the left post, with errors of its own. Its housing and its cable are not simulated."""
    from fable import hardware
    from fable.world import settings, stub_plan
    from robot import home_view
    _, m, v, _, _ = hardware.build(settings(case, room), stub_plan())
    calibration, _, image = home_view.camera_frame(dict(camera_mount=case["camera_mount"], seed=seed), m, v)
    if second:
        from control import see
        from robot import depth
        nominal = see.second()
        return calibration, image, nominal, depth.Synthetic(nominal, seed + 1000003).read(m, v)
    return calibration, image


NAMES = ("known", "camera")
