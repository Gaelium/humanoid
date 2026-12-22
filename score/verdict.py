"""What a finished run is worth. Pure functions of a ``run/1`` record, so every number can be recomputed from the log.

delivered             right end state, and no collision, drop or tip. The headline number.
strict                every existing gate as it always was: the credit rule of fable/compare.py. Also needs no drop.
delivered_with_touch  as delivered, but fingertips (pad, strip, nose) may touch the supporting surface with at most
                      TOUCH_N. Any other contact still fails. Whether this may lead is the owner's decision.
cause                 seeing, reaching, gripping, carrying, releasing or refusing for a run that was not delivered;
                      "simulation" when the simulator or the harness broke instead of the robot.

``deep_contact`` (more than 5 mm of overlap in the contact model) fails strict only. Such a run may count as
delivered on physics that cannot be trusted, so score/table.py prints how many there are.
"""
from fable.compare import credited

END = ("place", "stable", "reorient", "open", "work", "release")
BROKEN = ("solver", "error")
CARRY = ("slip", "pair", "shared", "lift", "work", "open")
TOUCH_N = 10.           # N per hand, the limit the dish tasks already have for pressing on the support (my pick)
JUST = .15              # s after the grip closes: a hold lost this early was never a hold
OFF_MM, TILT = 25., 12. # the placing gates of robot/home.py, asked of the article as the hand opens


def _seen(r):
    return r["metrics"].get("observed") or {}


def wrong_end(r):
    """End-state gates that failed. The release gate also wants 60 mm of retreat; that part is strict only."""
    free = r["metrics"].get("free")
    return [e for e in r["events"] if e in END and not (e == "release" and free)]


def _ended_well(r):
    return bool(r["executed"] and not wrong_end(r) and not {"tip", *BROKEN} & set(r["events"]) and not _seen(r).get("drop"))


def delivered(r):
    return _ended_well(r) and "collision" not in r["events"]


def delivered_with_touch(r):
    if delivered(r):
        return True
    seen = _seen(r)
    touch = seen.get("touch")
    return bool(_ended_well(r) and touch and seen.get("other_collision_s") is None and touch["peak_N"] <= TOUCH_N)


def gates(r):
    """The old pass or fail: no event, planned clearance not negative, dishes and spoons not pressed over 10 N."""
    m = r["metrics"]
    return credited(dict(executed=r["executed"], screen_mm=m.get("screen_mm"), passed=not r["events"],
                         task=r["request"]["task"], peak_N=m.get("peak_N")))[0]


def strict(r):
    return gates(r) and delivered(r)


def stage(r):
    """Physical stage at which the run went wrong, from events and times: reaching, gripping, carrying, releasing."""
    m, events, seen = r["metrics"], set(r["events"]), _seen(r)
    w, bad = seen["windows"], wrong_end(r)
    knocks = [r["event_s"][e] for e in ("collision", "tip") if e in events] + ([seen["drop"]["t"]] if seen.get("drop") else [])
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
    if delivered(r):
        return "none"
    if not r["executed"]:
        return "seeing" if r["refusal"] == "not_seen" else "refusing"
    if set(BROKEN) & set(r["events"]):
        return "simulation"
    pose = r["metrics"].get("pose")
    if pose and not pose["meets"]:      # the estimate was off by more than the limits of robot.home_percept.pose_score
        return "seeing"
    return stage(r)


def judge(r):
    """Fill the verdict fields of a record from its events and metrics."""
    r["delivered"], r["strict"] = delivered(r), strict(r)
    r["delivered_with_touch"], r["cause"] = delivered_with_touch(r), cause(r)
    r["metrics"]["gates"] = gates(r)
    if r["executed"] and not r["delivered"] and r["cause"] != "simulation":
        r["metrics"]["stage"] = stage(r)
    return r
