"""Run verified controller entry points with independent start and load checks."""
from contextlib import contextmanager
from time import perf_counter
from unittest.mock import patch

from .archive import classify, recovery_score


def preflight(c, variant):
    from fable import hardware, world
    from robot import home_domain, home_holdout, home
    from robot.ledger import canonical, digest
    case = dict(c, mode="M", variant=variant)
    room = home_domain.conditions(case)
    settings = world.settings(case, room)
    _, model, data, xml, _ = hardware.build(settings, world.stub_plan())
    diag = home_holdout.diagnostics(room)
    diag.update(home_holdout.initial_contacts(model, data))
    diag["valid"] = bool(diag["valid"] and diag["article_overlap_mm"] <= .01)
    diag.update(reset_sha256=home.state_hash(data), preflight_assets=digest(xml.encode()),
                room=digest(canonical(room).encode()))
    return diag


@contextmanager
def observe_control():
    """Collect the inherited solver's unmodified row and time its reference search."""
    from robot import home_transfer
    make, solve = home_transfer.commands, home_transfer.solve
    details = {}

    def timed(c):
        start = perf_counter()
        result = make(c)
        details["plan_s"] = perf_counter()-start
        details["duration"] = result[1].duration if result[2]["executed"] else None
        return result

    def logged(c, row, *args, **kwargs):
        result = solve(c, row, *args, **kwargs)
        details["metrics"] = row["metrics"]
        return result

    with patch.object(home_transfer, "commands", timed), patch.object(home_transfer, "solve", logged):
        yield details


def original(job, name, variant):
    from fable import control, g7
    try:
        with observe_control() as info:
            row, = g7.control_attempt((job.case, list(job.modes), {"variant": variant}, name))
        if "error" not in row:
            row["plan_s"] = info["plan_s"]
            row["elapsed_control_s"] = row.pop("sim_s")
            row["duration"] = info["duration"]
            row["metrics"] = {k: info["metrics"][k] for k in g7.KEEP if k in info["metrics"]}
        return [row]
    finally:
        control.install_variant(None)


def g7_trial(job, batch):
    from fable import g7
    variant = {"C":"flatmixed", "D":"flatmixed", "J":"cxforward"}.get(job.variant)
    diag = preflight(job.case, variant)
    name = batch+"-"+job.variant
    if job.variant in ("A", "C", "J"):
        rows = original(job, name, variant)
    elif job.variant in ("B", "D"):
        opts = {"variant": variant} if variant else {}
        rows = g7.attempt((job.case, list(job.modes), opts, name))
    else:
        raise ValueError("Unregistered controller")
    if tuple(r["mode"] for r in rows) != job.modes or any("error" in r for r in rows):
        raise RuntimeError(str([r["error"] for r in rows if "error" in r]) or "Mode mismatch")
    for r in rows:
        for k in ("room", "valid", "robot_overlap_mm"):
            if k in r and r[k] != diag[k]:
                raise ValueError(f"Preflight disagreement on {k}")
        r.update(diag, configuration=job.variant, variant=variant)
        if r["executed"]:
            if r["metrics"]["initial_sha256"] != diag["reset_sha256"]:
                raise ValueError("Actual and audited starts differ")
            if bool(r.get("events")) == bool(r["passed"]):
                raise ValueError("Pass/event mismatch")
        score = classify(r, preflight=True)
        r.update(stage=score["stage"], credited=score["credited"])
    return g7.plain(rows)


def recovery_trial(job, batch):
    from fable import recover
    r = recover.job((job.case, job.disturbance, "A", "stale", job.variant,
                     dict(checks=12000), {}, batch))
    if "error" in r:
        raise RuntimeError(r["error"])
    r["decisions"] = recovery_score(r)
    return [r]


def trial(job, batch):
    if batch == "cxrooms02":
        from .rooms import trial as measured
        return measured(job, batch)
    if batch == "cxcase02":
        from .forward import installed
        if job.variant not in ("C", "J") or job.modes != ("E",):
            raise ValueError("Unregistered placement or mode")
        with installed():
            return g7_trial(job, batch)
    if batch == "cxplan01":
        from .plan_bench import plan_trial
        return plan_trial(job)
    if job.disturbance:
        return recovery_trial(job, batch)
    return g7_trial(job, batch)
