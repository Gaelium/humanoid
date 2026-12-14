"""Matched control: the unchanged Codex controller on any request this line can pose.

``attempt`` calls the inherited ``robot.home_transfer.solve`` with the settings
of the registered G7 comparison and reports a record shaped like the Fable
runner's, plus the fields of the inherited credit rule (structural validity,
initial robot overlap, predicted clearance, support load). On a frozen G7
request it reproduces the frozen evidence row (see ``fable/tests/test_control.py``).
"""
from robot.ledger import canonical, digest

# Controller options the registered G7 scenes attach to each task (``scenes/homes*.json``).
TASK_OPTIONS = dict(
    bowl=dict(align=True, along=True, shallow=True, load_audit=True, landing="wrist", clearance=True, carrier=True,
              trim_force=True),
    plate=dict(align=True, along=True, shallow=True, load_audit=True, landing="wrist", clearance=True, carrier=True,
               trim_force=True),
    spoon=dict(align=True, load_audit=True),
    shelf=dict(clearance=True, carrier=True),
    handoff=dict(clearance=True, carrier=True, upward=True),
    bin=dict(clearance=True),
    rack=dict(clearance=True, carrier=True),
)
STAGES = ("invalid", "robot_overlap", "path", "predicted", "action", "load", "complete")
LOADED = ("plate", "bowl", "spoon")
OWN = ("block", "index", "fxcohort", "variant")


def request(case, mode):
    """The inherited request for ``case``: registered common settings and task options only."""
    c = {k: v for k, v in case.items() if k not in OWN}
    for k, v in TASK_OPTIONS.get(case["task"], {}).items():
        c.setdefault(k, v)
    c["mode"] = mode
    return c


def stage(rec):
    tests = (rec.get("valid") is False, (rec.get("robot_overlap_mm") or 0.) > 0., not rec["executed"],
             bool(rec["executed"]) and rec["screen_mm"] < 0., not rec["passed"],
             rec["task"] in LOADED and not (rec.get("peak_N") is not None and rec["peak_N"] <= 10.), True)
    return STAGES[tests.index(True)]


_BUILD = None


def install_variant(name):
    """Hardware-only cell of a crossed comparison: the inherited controller, its clearance
    screen, its preflight and the dynamics all build the machine through
    ``robot.home_room.build``; route that call through ``fable.hardware`` for this process.
    Programs and kinematics are untouched (variants keep every joint), so the controller
    moves exactly as on the reference machine. Nothing inherited is edited."""
    global _BUILD
    from robot import home_room, home_motion as motion
    from . import hardware
    if _BUILD is None:
        _BUILD = home_room.build
    if not name:
        home_room.build = _BUILD
        return

    def build(c, plan=None):
        if plan is None:
            plan = motion.make(c)
        return hardware.build(dict(c, variant=name), plan)
    home_room.build = build


def attempt(case, mode):
    from robot import home_transfer as transfer

    if case.get("fxcohort"):
        from . import cohort
        cohort.install(case["fxcohort"])
    if case.get("variant") or _BUILD is not None:
        install_variant(case.get("variant"))
    c = request(case, mode)
    row = {}
    transfer.solve(c, row)
    m = row["metrics"]
    ran = bool(m["executed"])
    stop = m["stops"][m.get("selected", -1)] if ran else {}
    check = stop.get("screen", {})
    pre = m.get("preflight", {})
    audit = m.get("support_audit")
    rec = dict(controller="codex", task=case["task"], cell=case["cell"], seed=case["seed"], mode=mode,
               room=m["room_sha256"], executed=int(ran), passed=int(ran and not row["events"]),
               screen_mm=check.get("mm"), screen_pair=check.get("pair"), events=list(row["events"]),
               event_s=row.get("event_s"), cause=row.get("cause"), valid=pre.get("valid"),
               robot_overlap_mm=pre.get("robot_overlap_mm"), initial_clearance_mm=pre.get("initial_clearance_mm"),
               peak_N=audit["peak_N"] if audit else None, stop_mm=stop.get("mm"), arm=stop.get("arm"),
               tested=len(m["stops"]), assets_sha256=row.get("assets_sha256"),
               path_sha256=m.get("path_sha256"))
    if case.get("variant"):
        rec["variant"] = case["variant"]
    rec["stage"] = stage(rec)
    rec["credited"] = int(rec["stage"] == "complete")
    return rec


def room_digest(room):
    return digest(canonical(room).encode())
