"""Extend the immutable development registrations without changing older request sources."""
from . import panel

STUDIES = (*panel.STUDIES, "cxcase02", "cxrooms02")


def jobs(batch):
    if batch == "cxrooms02":
        from .rooms import schedule
        return schedule()
    if batch == "cxcase02":
        from fable import g7
        from .forward import schedule, selected
        return schedule(g7.requests(), selected())
    return panel.jobs(batch)
