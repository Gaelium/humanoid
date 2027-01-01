"""The two controllers of the baseline. Both end in a planned program that ``control.make`` plays on the robot.

known   the planner is told the room as somebody could have measured it: exact, before any injected error.
camera  one depth frame from the stowed robot, then the same planner on the estimated room. This is fable.sight
        mode S (one frame plus near side planes) with the direct mug estimator of cx/join.py, called without the
        git checks of that module. It does not see the overhead cabinet, and it guesses mass and friction.

Switches of the planning step ("planner" in a job, all off): roomy, wide, ample, edge, unfold and land (both controllers), cabinet, rears, tops, board, mug, force and second (camera only).
upward, handle, ride and both (both controllers) are asked where nothing else plans: fingers tilted up under a low board, a spoon by the end of its handle, a carry along the joints and with the
base driving, two hands at more stops and with more grips (control/upward.py, handle.py, ride.py, both.py). reread (camera only) reads the frame once more before they are asked.
Package 3 writes them. wide is True or {"near": true} (control/wide.py), ample is True or a dict of the arguments of control.ample.plan, edge True or a dict of
control.edge.Settings and needs ample, land the seconds of a pause. All of them together may think for control.core.LONGEST seconds.
unfold (both controllers) lets two hands unfold farther back where they find no way out at the stop (control/unfold.py), and answers their questions with rig/planner.c.
pace (both controllers), {article: {segment: s}}, gives these segments of a finished program so many seconds more (control/gentle.py). "bowl level" counts beside "bowl" for one in level hands.
deeper (both controllers), True or a dict of control.deeper.Settings, gives the grip 2 s more where a level hand holds a round article with the ends of its pads only, and lets the hand go in and close again (control/deeper.py).
dry (both controllers) holds a palm brush higher above its wet stock where the usual plan would come close to it. loft (both controllers) first asks for grasps on a
scrubber LOFT higher than its usual ones where a level hand would hold it. What then plans may be another grasp, and no higher than the level hand was.
beside (camera only) sees a side return that shows only beside the worktop (control/see.py).
lower (camera only) takes the picture with the right arm LOWER m farther down, where it hides less of the side return behind it.
Every switch that _plan reads, and nearer, may say for which tasks it holds: {"tasks": ["shelf"]} and so on, control.chosen. The switches of seeing and force may not.
nearer (camera only: a second frame before the start) drives in, takes one more frame and comes back where the first one gave no plan (control/nearer.py).
stroke (both controllers) plans a wipe of STROKE m, and the usual one where nothing plans that; what the longer question cost is thought in either case.
force is True or a dict of the arguments of control.force.tighten: every article is squeezed as the heaviest and slickest of its kind would need it.
``second`` is a second depth camera on the left post, for obstacles alone: hardware that the home robot does not have, so it is
never the default and is scored apart.

What a planner gets is its arguments and nothing else: a brief without seed, cell or set name, and either a room
description or a frame. The caller keeps the true room, the errors and the seeds.
"""
from dataclasses import dataclass, field

BRIEF = ("task", "design", "load_audit", "camera_mount", "variant", "tied", "dt", "closing", "wrist_case")      # closing: how the jaws of this hand close, if it is not the common one; wrist_case: the size of the wrist, a name of robot.package.UNITS (both bodies.settings)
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
               reread="the switch reread takes a shelf board as level behind its front edge, with nothing hanging lower under it: the picture shows the opening at the front edge only. It also takes "
                      "every round thing up to 58.8 mm wide and 125 mm high as one of the canisters of the simulated kitchens, and the jar as 117 to 155 mm high",
               stroke="the switch stroke plans a wipe of 160 mm, not of 136 or 150, because the scorer asks for 120 mm of travel under pressure: it answers the scorer's limit, and says nothing about a surface "
                      "that is cleaner",
               nearer="the switch nearer takes the way up to 0.30 m farther in as free for the robot with folded arms, .40 m from the counter that the first frame shows, and the base to come back to where it "
                      "began. The drive is not simulated: the robot stands still for its seconds",
               beside="the switch beside takes a narrow upright plane that shows only beside the worktop for the face of a side return if it is flat within 1.7 mm. In 589 simulated rooms nothing else was that "
                      "flat, but the next plane came near it with 2.05 mm",
               dry="the switch dry takes the proportions of the simulated palm brush for true: its wet stock is .406 of its height, and the dry part of the handle begins 19% of the height above that",
               deeper="the switch deeper takes the whole room to be as far off as the article. If the article alone was seen in the wrong place, by up to 20 mm, the hand comes nearer to the wall behind it "
                      "than the planner allowed",
               loft="the switch loft takes the hands to sit too low by 6 mm, as in a first build of the simulation, and so first asks for grasps on a scrubber that are 6 mm higher. Where the hands sit too high that "
                     "reason falls away. In its trial on 6 fresh requests it won one run there and lost none",
               handle="the switch handle squeezes a spoon with 15 N per jaw near the end of its handle, not with 5 near its middle. No article can break in the simulation, so what that does to a thin handle is "
                      "untested",
               near="the setting near of the switch force squeezes a dish that hangs beside the line between the two hands harder than with 11 N per jaw, with 22 in round 7. No dish can break in the "
                    "simulation, so what that does to a thin rim is untested",
               box="the setting box of the switch force squeezes the carton of a hand-over harder than with 12 N per jaw, with 20 in round 7. No carton can be crushed in the simulation, so whether a real one "
                   "stands that is untested",
               share="the setting share of centre takes the carton of a hand-over to be as wide as the picture shows it, within 3 mm",
               far="the setting far of feel takes the surface round a dish as level up to 0.28 m farther out, and as free of anything that the picture did not show",
               level="the setting level of gentle works out from the lag of the lifts that a bowl in level hands stands on something, with 23 kN/m for a lift. That is a figure of the simulated robot and has to be "
                     "measured on a real one")
ASSUMES.update(sight="the option sight takes the camera and the hands to be as rigid as in the simulator, the lens and the depths of the camera to be as calibrated but for noise, "
                     "the hands to have the shape of their model, and nothing on them to be black or glossy. An error of the base it can't see, because camera and hands ride on it. The injected error of the room is a "
                     "camera that stands elsewhere, which a look at the own hands cancels exactly. One that is turned it cancels in part: those counts are firstbuild-turned and mid-turned",
               fitted="the setting second of sight takes the encoders to sit behind the gears, where they show the play of the joints, and that play to stay where the last motion left it and to be about the same in "
                      "all joints. It takes the hand to have the shape of its model, camera and hand to be as rigid as in the simulator, the lens and the depths to be as calibrated but for noise, and nothing to be glossy. "
                      "That the base has turned it can't see, and the wheel odometry does not show it either. A turned camera it cancels in part only, so the count with one stands beside every count",
               sent="the setting sent of sight reckons on which side of its play each joint lies at the grip from the commands that were sent and from those that the robot is about to send, where the hand goes a way "
                    "that the program doesn't know. It takes the joints to have gone where these commands sent them",
               lower="the switch lower lets the right arm down by 250 mm, straight and in front of the robot, before anything was seen: nothing may stand there, between the robot and the worktop",
               wipe="the option wipe reckons the drag of a scrubber or brush on the worktop as half of the press. On the way back of a stroke, where the drag hides the press from the load cell, the hand sinks "
                    "by the clock")
NOTHING = dict(pace="the switch pace goes by the clock of the program: the same way, slower, or a longer wait",
               over="the setting over of feel lets the feeling hand go over a dish, on a way that is checked in the believed room like every other",
               stand="the settings stand, fade and follow of gentle hold a bin loosely while it stands on something, and let a dish or bin slip down before the jaws open, by the clock and by the load cells",
               firm="the settings firm and edge of gentle say by the clock and the load cells when two hands squeeze harder or loosen, and middle leaves out a bin that is held beside its middle, by the grip "
                    "that was planned",
               rest="the setting rest of centre lets two hands stand still once their jaws have closed on a bin",
               upward="the switch upward tilts the fingers up under a low board, inside the usual gaps. What it takes for true about the board and the jar is what reread says",
               both="the switch both asks for more stops and grips of two hands. The end place may stand up to 12 mm beside the goal, of the 25 that count as delivered",
               ride="the switch ride carries an article along the joints. It is a study that no candidate has")
                    # the switches of round 7 that take nothing more for true than the planner does. In no table: here so that nobody has to ask whether a sentence was forgotten
SEEN = "edge", "force", "reread", "nearer", "lower", "beside", "near", "box", "share", "far"       # these count only for the controller that sees: who is told the room knows it
INSIDE = ("force", "near"), ("force", "box"), ("feel", "far"), ("centre", "share"), ("gentle", "level"), ("sight", "sent")     # settings of an option or switch that take something for true themselves
                    # by switch, what it takes for true without having seen it. Every number won with it says so. "Mostly": the separate check of 24 December 2026 stood something
                    # 24 mm thick and 200 mm high on the returns of dev150. Where the picture showed it, it was believed too low in 311 of 327 places, without tops in 290.
                    # edge: control/edge.py feels for the sides of the boxes "surface" and "draining_board" that robot/home_room.py builds into the believed room (furnishing: half = .66
                    # at most, y - .331 and .154), and looks up to 21 mm to either side. The separate check of 26 December 2026 moved the true end of the worktop by 15 mm without any other error:
                    # the correction was wrong by 15.9 mm in 2 of 2 runs. With the errors of a first build on top the end was not found, in 4 of 4, and nothing was corrected. In p3h-r4 the
                    # camera planned to feel at such an end in 5 requests of 150 and at a draining board in 7 (planned again on 26 December 2026)
PAIRS = "bowl", "plate", "bin"                  # two hands carry these
WHOLE = "mug", "cabinet", "rears", "walls", "tops", "board", "beside", "second", "lower", "reread"       # switches of seeing. They have no settings, so none may say for which tasks it holds, and neither may force
LOFT, LEVEL = .006, 1.                           # m, so much higher than usual are the grasps that the switch loft asks for first: what a first build is low by. rad, only where the usual plan holds the scrubber with a hand that points down less
WIPES, STROKE = ("scrubber", "palmbrush"), .160  # m, the way that the switch stroke lets them be planned to wipe. The skill plans 136 and 150 (fable/skills_wipe.py)
LOWER, LOWER_S = .25, 4.     # m, and s for the way there and back and to stand still: 2 x (.25 m at .2 m/s) + 1.5
LOW = .009          # m between the open hand and the wet stock of a palm brush under which the switch dry looks for a higher hold: 6 for hands that are too low, 3 for the zeros of the joints
LATER = 20.         # s of thinking that wide leaves for ample and edge
SOONER = 10.        # s, the same for the second reading of a frame
HERE = "guarded here"       # the mark (metrics.closed) of a planner that was patched in instead and ran beside what is hidden


@dataclass
class Plan:
    prog: object = None
    refusal: str = None
    believed: dict = None                       # the room the planner used
    info: dict = field(default_factory=dict)
    spent: float = 0.                           # s of thinking behind a refusal, for a second reading of the frame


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
    on = dict(options.get("planner") or {})
    on["tops"] = on.get("tops") not in (None, False, "strip")
    sight = options.get("sight")                # fitted: its second form, control/fitted.py. "second" itself is the name of another switch, the second camera
    on.update(wipe=options.get("wipe"), sight=sight, fitted=isinstance(sight, dict) and any(isinstance(x, dict) and x.get("second") for x in (sight, *sight.get("more", {}).values())))
    for part, name in INSIDE:
        among = (on if part == "force" else options).get(part)
        on[name] = isinstance(among, dict) and (among.get(name) or any(isinstance(x, dict) and x.get(name) for x in among.get("more", {}).values()))
    return [x for k, x in ASSUMES.items() if on.get(k) and (controller == "camera" or k not in SEEN)]


LAST = "upward", "handle", "ride", "both"       # planners that are asked last, one after the other (control/upward.py, handle.py, ride.py, both.py)


def _last(case, room, fast, on, options, left, info):
    """What the usual lists and the wide search don't look for. -> (program or None, s of thinking)"""
    from importlib import import_module
    from rig.planner import accelerate
    prog, spent = None, 0.
    for name in LAST:
        if on.get(name) and prog is None and left - spent > 5.:
            prog, info[name] = import_module(f"control.{name}").plan(case, room, accelerate if fast else None, left=left - spent, **options)
            spent += info[name].get("think_s", 0.)
            if prog is not None:
                prog.notes["last"] = name       # control/force.py asks which of them it was
    return prog, spent


def _plan(case, room, options, think_s=0., usual=True):
    """As fable.sight.plan. ``fast`` answers the planner's queries with rig/planner.c, which finds the same program or
    refusal (a separate agent compared 163 of 163). info["fast"] says how: "c", "c: boxes only" (bowl, plate, bin) or
    "python: reason", which is right but slow. ``think_s``: seconds that a switch of seeing took; the robot stands still for them."""
    from fable import skills
    options = dict(options)
    dry, loft = options.pop("dry", False), options.pop("loft", False)   # both ask the usual planners twice, so a second reading of the frame does without them
    if dry and usual and room["item"] == "palmbrush":       # package 3: a brush that would be held close above its wet stock is held higher
        return _dry(case, room, options, think_s)
    if loft and usual and room["item"] == "scrubber":       # package 3: a block that would be held by a level hand is held higher. A brush is the business of dry
        return _loft(case, room, options, think_s)
    stroke = options.pop("stroke", False) and room["item"] in WIPES
    if stroke and usual:                        # package 3: the longer wipe first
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
    pace, deeper = options.pop("pace", None), options.pop("deeper", False)
    ample, edge = options.pop("ample", False), options.pop("edge", False)
    last = {k: options.pop(k, False) for k in LAST}
    if wide or ample or edge or any(last.values()):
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
    if not usual:                               # a second reading of the frame, after a refusal: the last planners only
        options.pop("roomy", None)
        skill = prog = None
        how, wide = "", False
    elif options.pop("roomy", False):           # package 3: ask for more clearance first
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
    if prog is None and any(last.values()):     # package 3: other hands and other ways, only where nothing else has a plan
        prog, spent = _last(case, room, fast, last, options, LONGEST - think_s - (LATER if usual else SOONER) * bool(ample), info)
        think_s += spent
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
    if prog is not None and pace:               # study 12: {item: {segment: seconds more}}, for a slower way or a longer wait; "bowl level" counts instead of "bowl" for one in level hands
        from control import gentle
        level = " level" * str(prog.notes.get("holds")).startswith("level")
        info["pace"] = gentle.pace(prog, {**pace.get(room["item"], {}), **pace.get(room["item"] + level, {})})
    if prog is not None and deeper:             # package 3: more time to grip where only the ends of the pads hold a round article, for control/deeper.py
        from control import deeper as e
        ahead = e.longer(prog, e.Settings(**(deeper if isinstance(deeper, dict) else {})))
        info["deeper"] = None if ahead is None else round(1e3 * ahead, 1)
    if skill is None and usual:
        return Plan(refusal="unsupported_task", believed=room, info=info)
    if prog is None or not prog.check["feasible"]:
        return Plan(refusal="no_path", believed=room, info=info, spent=think_s)
    return Plan(prog, believed=room, info=info)


def _asked(plan, before, item):
    """s that the robot has thought when a further question to the usual planners is answered, with a plan or without: all of it, not the last search alone. ``before``: s until then."""
    from control.core import search_s
    now = plan.prog.notes.get("think_s", before) if plan.prog is not None else plan.spent
    return round(now + (0. if "roomy" in plan.info else search_s(plan.info["checks"], plan.info["fast"], item)), 2)      # without roomy the last search is charged nowhere


def _dry(case, room, options, think_s):
    """The usual plan for a palm brush, or one with holds higher above the wet stock (fable/skills_wipe.py, raised) if the hand would come nearer to it than LOW. Both searches are thought."""
    from control import feel
    usual = _plan(case, room, options, think_s)
    if usual.prog is None:
        return usual

    def over(prog):
        return float(feel.clearance(prog, prog.notes["arm"], "Grip")[0]) - .406 * float(room["dims"][2])
    low = over(usual.prog)
    usual.info["dry"] = note = dict(on=False, over_mm=round(1e3 * low, 1))
    if low >= LOW:
        return usual
    before = usual.prog.notes.get("think_s", think_s)
    high = _plan(case, room, dict(options, over=True), before)
    after = _asked(high, before, room["item"])
    note["think_s"] = round(after - before, 2)
    out = usual if high.prog is None else high
    out.prog.notes["think_s"] = after
    if out is high:
        high.info["dry"] = dict(note, on=True, over_mm=round(1e3 * over(high.prog), 1), before_mm=note["over_mm"])
    return out


def _loft(case, room, options, think_s):
    """The usual plan for a scrubber. If a level or shallow hand would hold it, the one with a grasp LOFT higher than the usual form of that grasp (fable/skills_wipe.py, lofted), where one plans. That may be
    another grasp than the usual plan has, and no higher: on fresh7 221, 225, 235 and 241 a level hand became an inclined one. Both searches are thought."""
    from fable import kin
    usual = _plan(case, room, options, think_s)
    if usual.prog is None:
        return usual
    grasp = next(s for s in usual.prog.segments if s.name == "Grip")
    if kin.forward(usual.prog.arms[grasp.grip], grasp.q0["ab".index(grasp.grip)], (grasp.base0, 0., 0.))[4] >= LEVEL:
        return usual
    before = usual.prog.notes.get("think_s", think_s)
    high = _plan(case, room, dict(options, up=LOFT), before)
    after = _asked(high, before, room["item"])
    out = high if high.prog is not None and f"+{1000 * LOFT:.0f}/" in high.prog.notes["grasp"] else usual
    out.info["loft"] = dict(on=out is high, was=usual.prog.notes["grasp"], think_s=round(after - before, 2))
    out.prog.notes["think_s"] = after           # what was asked in vain is thought all the same
    return out


def _chosen(options, task):
    """The switches as they hold for this task, control.chosen. Only settings can say for which tasks they hold, so without any the package control isn't opened: one that breaks breaks as a controller, not here."""
    if not any(isinstance(v, dict) for v in options.values()):
        return dict(options)
    from control import chosen
    return {k: chosen(v, task) for k, v in options.items()}


def parted(planner):
    """The switches of seeing and force that say for which tasks they hold. ``camera`` would take such a word for "on", and the picture for what it says."""
    return [k for k in WHOLE if isinstance(planner.get(k), dict)] + ["force"] * (isinstance(planner.get("force"), dict) and bool({"tasks", "skip", "more"} & planner["force"].keys()))


def known(case, room, force=False, **options):
    if force:                                   # and two hands would take the name for one of their own settings
        raise ValueError("Who is told the room knows weight and friction: the switch force is for the camera")
    return _plan(case, room, _chosen(options, room["item"]))


def camera(case, calibration, image, *other, mug="direct", cabinet=False, rears=False, walls=False, tops=False, board=False, second=False, force=False, beside=False, reread=False, lower=False, nearer=False, **options):
    """``nearer``: and at the end of ``other`` a further frame of the same camera from farther in (control/nearer.py). It is looked at only where the first one gives no plan, before ``reread``.
    ``reread``: where no plan was found, the same frame is read once more (control/see.py, again) and the planners of LAST are asked in that room, not in the first one.
    ``beside``: a side return counts too where the picture shows it only beside the worktop, not in front of it (control/see.py).
    ``lower``: the picture was taken with the right carriage LOWER m below its place, where the hand on that side hides less of the room behind it (int-study15). The picture itself comes from
    ``picture``; here only the time of the way down and up again is paid for.
    ``mug``: "either" fits the shape of a mug where the direct look at its stem finds none. ``cabinet``, ``rears``: package 3, see more of the room in the same frame (control/see.py).
    ``walls``: with ``rears``, partitions are looked for farther out, up to 0.92 m from the middle.
    ``tops``: the height of a side return from the rays that pass above it. Lead's decision of 24 December 2026: it may take the top as level over the stretch beside the robot that the picture does
    not show, and every number won with it says so (ASSUMES; the record has the sentence in metrics.seen.assumes, and that of edge). "strip" (a study) takes every strip along the return by itself and assumes nothing.
    ``board``: a shelf board has to stand out. ``force``: the squeeze for the worst weight and friction (control/force.py). ``second``: and in ``other``, the calibration and image of the
    second camera."""
    from fable import sight
    from robot.depth_pose import Unseen
    options = _chosen(dict(options, nearer=nearer), case["task"])
    nearer = options.pop("nearer")
    if lower and nearer:
        raise ValueError("lower and nearer don't go together: the robot would drive in with its arm down")
    if mug not in ("direct", "fitted", "either"):
        raise ValueError("mug is direct, fitted or either")
    if tops not in (False, True, "strip"):
        raise ValueError("tops is on, off or strip")
    if walls and not rears:
        raise ValueError("The switch walls goes with rears")
    if len(other) != 2 * (bool(second) + bool(nearer)):
        raise ValueError("The switches second and nearer go with one further frame each")
    other, further = other[:2 * bool(second)], other[2 * bool(second):]

    def article(calibration, image):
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
        return room
    first = None
    try:
        first = room = article(calibration, image)
    except Unseen as why:
        plan = Plan(refusal="not_seen", info=dict(unseen=str(why)))
        if not nearer:
            return plan
    look = [n for n, on in (("beside", beside), ("cabinet", cabinet), ("rears", rears), ("walls", walls), ("board", board), ("tops", tops)) if on]
    taken, note = assumes(dict(planner=dict(options, tops=tops, force=force, beside=beside, reread=reread, lower=lower, nearer=nearer)), "camera"), {}
    if first and (look or second):
        from control import see
        room, note = see.more(room, [(calibration, image), *([other] if second else [])], look, flat=tops != "strip")
    if lower:
        note = dict(note, lower_m=LOWER, think_s=note.get("think_s", 0.) + LOWER_S)
    last = {k: options.pop(k, False) for k in LAST} if reread else {}
    if first:
        plan = _plan(case, room, options, note.get("think_s", 0.))
    if nearer and plan.prog is None:
        from control import nearer as n, see
        d = float(further[0].eye[0] - calibration.eye[0])
        how = dict(on=False, first=plan.refusal, in_mm=round(1e3 * d), s=n.seconds(d))
        plan.info["nearer"], plan.spent = how, plan.spent + how["s"]
        try:
            there, told = see.more(first or article(*further), [(calibration, image), *([other] if second else []), further], look, flat=tops != "strip")
            then = _plan(case, there, options, plan.spent + told["think_s"])
            plan.spent = then.spent
            if then.prog is not None:
                how["on"], note = True, told
                plan = Plan(then.prog, None, then.believed, dict(then.info, nearer=how))
        except Unseen as why:
            how["unseen"] = str(why)
    if reread and plan.refusal == "no_path" and any(last.values()):
        from control import see
        other, how = see.again(room, [(calibration, image), *([other] if second else [])])
        how["think_s"] = see.AGAIN * (1 + bool(second))         # the robot stands still for this too, whether it helps or not
        plan.info["reread"], plan.spent = how, plan.spent + how["think_s"]
        if other or room["item"] != "shelf":    # a shelf that can't be read again may have a canister for its jar
            then = _plan(case, other or room, {**{k: v for k, v in options.items() if k not in ("wide", "unfold", "stroke")}, **last}, plan.spent, usual=False)
            plan = Plan(then.prog, then.refusal, then.believed, dict(then.info, **plan.info))
    if force and plan.prog is not None:
        from control import force as f
        plan.info["force"] = f.tighten(plan.prog, plan.believed, **(force if isinstance(force, dict) else {}))
    if note or taken:
        plan.info["seen"] = dict(note, **({"assumes": taken} if taken else {}))
    return plan


def picture(case, room, seed, second=False, lower=False, nearer=False):
    """World side, not controller side: one frame of the true room. Only nominal calibration and pixels leave. ``second``: another calibration
    and image behind them, from the camera on the left post, with errors of its own. Its housing and its cable are not simulated.
    ``lower``: the right carriage stands LOWER m below its place while the picture is taken. The way down and up again is not simulated: it is straight, in front of the robot, and was free at its end or this raises.
    ``nearer``: at the end the calibration and image of the same camera, its mounting error too, from as far in as control/nearer.py asks
    for after the first frame. plant/frames.py takes it and says what it contains."""
    if lower and nearer:
        raise ValueError("lower and nearer don't go together: the robot would drive in with its arm down")
    from fable import hardware
    from fable.world import settings, stub_plan
    from robot import home_view
    _, m, v, _, _ = hardware.build(settings(case, room), stub_plan())
    if lower:
        import mujoco as mj
        joint, arm = m.joint("blift").id, set()
        v.qpos[m.jnt_qposadr[joint]] -= LOWER
        mj.mj_forward(m, v)
        for b in range(m.nbody):                # a body comes after its parent
            if b == m.jnt_bodyid[joint] or m.body_parentid[b] in arm:
                arm.add(b)
        if any(v.contact.dist[k] < 0. and len({int(m.geom_bodyid[g]) in arm for g in v.contact.geom[k]}) == 2 for k in range(v.ncon)):
            raise RuntimeError("The lowered arm touches something: the switch lower can't be used in this room")
    calibration, _, image = home_view.camera_frame(dict(camera_mount=case["camera_mount"], seed=seed), m, v)
    frames = calibration, image
    if second:
        from control import see
        from robot import depth
        nominal = see.second()
        frames += nominal, depth.Synthetic(nominal, seed + 1000003).read(m, v)
    if nearer:
        from control import nearer as n
        from plant import frames as own
        d = n.way(case["task"], calibration, image)
        frames += n.moved(calibration, d), own.farther(m, v, calibration, seed, d)
    return frames


NAMES = ("known", "camera")
