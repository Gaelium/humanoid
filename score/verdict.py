"""What a finished run is worth. Pure functions of a ``run/1`` record, so every number can be recomputed from the log.

delivered_with_touch  the headline (owner answer 4): right end state, no drop or tip, no accidental contact, and no
                      fingertip pressed on the supporting surface with more than TOUCH_N per hand, however short and
                      whatever for. A deliberate touch, as score/observe.py defines it, is no accident. So a run with
                      a hard tap under 20 ms is delivered and still misses the headline: it can be the lower number.
delivered             right end state, and no collision, drop or tip, where a deliberate touch is a collision too.
strict                every existing gate as it always was: the credit rule of fable/compare.py. Also needs no drop, and
                      that the phase "Release" began when the program planned it: robot/home.py measures the retreat of
                      the hand from the first tick of that name, so an early one would lend it the way it came in.
cause                 seeing, reaching, gripping, carrying, releasing or refusing for a run that missed the headline;
                      "simulation" when the simulator or the harness broke instead of the robot. Seeing: nothing found,
                      an estimate outside its limits, or a first contact with the overhead cabinet the camera missed.

A run that ends before the scorer's final window (metrics.early) is judged on its last tick: hands that still hold there have
not let go, for a drawer as for a cup. An article then also lacks the quarter second of rest that "stable" asks for, as before.

The event "schedule" comes from a robot that waits for its controller (package 3's plant), when the phases do not follow the plan
or the two rules for waiting and trying again. Its windows then mean nothing, so such a run is not delivered.

Contacts shorter than 20 ms never were collisions (robot/monitor.py) and are none here; only the force limit sees them.
``deep_contact`` (more than 5 mm of overlap in the contact model) fails strict only. Such a run may count as delivered on
physics that cannot be trusted, so score/table.py prints how many there are.
"""
from fable.compare import credited

END = ("place", "stable", "reorient", "open", "work", "release")
BROKEN = ("solver", "error")
CARRY = ("slip", "pair", "shared", "lift", "work", "open")
TOUCH_N = 10.           # N per hand, at every physics step. My pick: what the dish gate already allows for pressing on the support
JUST = .15              # s after the grip closes: a hold lost this early was never a hold
LATE = .0075            # s, one tick and a half: a phase begins at the first tick at or after its planned time
OFF_MM, TILT = 25., 12. # the placing gates of robot/home.py, asked of the article as the hand opens


def _seen(r):
    return r["metrics"].get("observed") or {}


def wrong_end(r):
    """End-state gates that failed. The release gate also wants 60 mm of retreat; that part is strict only."""
    free = r["metrics"].get("free")
    return [e for e in r["events"] if e in END and not (e == "release" and free)]


def _ended_well(r):
    return bool(r["executed"] and not wrong_end(r) and not {"tip", "schedule", *BROKEN} & set(r["events"]) and not _seen(r).get("drop"))


def delivered(r):
    return _ended_well(r) and "collision" not in r["events"]


def too_hard(r):
    return (_seen(r).get("tip_N") or 0.) > TOUCH_N


def delivered_with_touch(r):
    seen = _seen(r)
    felt = seen.get("feel_N") is not None and seen["accident_s"] is None
    return bool(_ended_well(r) and not too_hard(r) and ("collision" not in r["events"] or felt))


def gates(r):
    """The old pass or fail: no event, planned clearance not negative, dishes and spoons not pressed over 10 N."""
    m = r["metrics"]
    return credited(dict(executed=r["executed"], screen_mm=m.get("screen_mm"), passed=not r["events"],
                         task=r["request"]["task"], peak_N=m.get("peak_N")))[0]


def released_on_time(r):
    """The scorer's window moves with the program clock of a robot that waits, and so does this."""
    seen = _seen(r)
    if not seen:                                # rows of the owner's table have no phases
        return True
    began = next((t for name, t in seen["phases"] if name == "Release"), None)
    return began is not None and abs(began - seen["windows"]["release"]) <= LATE


def strict(r):
    return gates(r) and delivered(r) and released_on_time(r)


def stage(r):
    """Physical stage at which the run went wrong, from events and times: reaching, gripping, carrying, releasing."""
    m, events, seen = r["metrics"], set(r["events"]), _seen(r)
    w, bad = seen["windows"], wrong_end(r)
    knocks = [seen["drop"]["t"]] if seen.get("drop") else []
    knocks += [r["event_s"]["tip"]] if "tip" in events else []
    knocks += [seen["accident_s"]] if seen["accident_s"] is not None else []
    knocks += [z["start"] for z in seen["touches"] if z["peak_N"] > TOUCH_N]
    first = min(knocks, default=float("inf"))
    lost, let_go = m.get("first_loss"), seen.get("at_release") or {}
    if first < w["grip"] or bad and {"park", "disturb"} & events:
        return "reaching"
    if first < w["take"] or bad and ("acquire" in events or lost and lost[0] <= w["take"] + JUST):
        return "gripping"
    if first < w["release"]:
        return "carrying"
    moved = (let_go.get("off_mm") or 0.) > OFF_MM or (let_go.get("tilt_deg") or 0.) > TILT
    if bad and (lost or set(CARRY) & events or moved):
        return "carrying"
    return "releasing"


def cause(r):
    if delivered_with_touch(r):
        return "none"
    if set(BROKEN) & set(r["events"]):
        return "simulation"             # a planner or a controller that raised, too: metrics.broke says which
    if not r["executed"]:
        return "seeing" if r["refusal"] == "not_seen" else "refusing"
    pose = r["metrics"].get("pose")
    if pose and not pose["meets"]:      # the estimate was off by more than the limits of robot.home_percept.pose_score
        return "seeing"
    if (r["metrics"].get("interference") or [None])[-1] in r["metrics"].get("unseen", ()):
        return "seeing"                 # the first thing it hit is not in the room it planned in
    return stage(r)


def judge(r):
    """Fill the verdict fields of a record from its events and metrics."""
    r["delivered"], r["strict"] = delivered(r), strict(r)
    r["delivered_with_touch"], r["cause"] = delivered_with_touch(r), cause(r)
    r["metrics"].update(gates=gates(r), released_on_time=released_on_time(r) if r["executed"] else None)
    if r["executed"] and not r["delivered_with_touch"] and r["cause"] != "simulation":
        r["metrics"]["stage"] = stage(r)
    return r
