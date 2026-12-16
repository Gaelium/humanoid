"""Immutable development request sets for Phase 2 dynamics."""
from dataclasses import dataclass
import re

from .archive import KINDS
from .reference import committed


@dataclass(frozen=True)
class Job:
    case: dict
    variant: str
    modes: tuple[str, ...]
    disturbance: str = ""

    @property
    def key(self):
        stem = f"{self.variant}-{self.case['seed']}"
        return stem + ("-"+self.disturbance if self.disturbance else "")


# Five prescribed replay cases, two side-return conflicts and the one historical delayed loss.
DIAGNOSTIC = (12420001, 12420002, 12420008, 12420141, 12421835, 12420030, 12420335, 12421157)
STUDIES = ("cxcontrol01", "cxg701", "cxrecover01", "cxplan01")
# Smallest fxdev06 E seed per (single-arm family, historical stage).
# First seven complete, then seven refusals. See PLAN.md.
PLAN = (12420000, 12420004, 12420036, 12420048, 12420052, 12420020, 12420016,
        12420055, 12420022, 12420102, 12420038, 12420051, 12420219, 12420006)


def recovery_cases():
    """Use only published fxrecover07 requests, including the historical admission decision."""
    cases = []
    for r in committed("fxrecover07", "csv", {}):
        if r["policy_name"] != "watch" or r["kind"] != "none":
            continue
        match = re.fullmatch(r"fxrecover07-eval-(\d{3})-none-watch-A", r["run"])
        if not match:
            raise ValueError("Unrecognized recovery session")
        cases.append(dict(task=r["task"], cell=r["cell"], seed=int(r["seed"]),
                          index=int(match[1]), set="eval", camera_mount="right",
                          design="outboard155", feedback_ms=20))
    if len(cases) != 28 or len({r["seed"] for r in cases}) != 28:
        raise ValueError("Recovery panel changed")
    return sorted(cases, key=lambda c: (c["index"] % 100, c["index"]))


def jobs(batch):
    if batch not in STUDIES:
        raise ValueError("Choose a registered cx batch")
    if batch == "cxrecover01":
        jobs = [Job(c, name, ("A",), kind) for c in recovery_cases()
                for kind in ("none", *KINDS) for name in ("retry", "watch")]
        first = 40
    else:
        from fable import g7
        by_seed = {r["seed"]: r for r in g7.requests()}
        if len(by_seed) != 1500 or not set(DIAGNOSTIC) <= by_seed.keys():
            raise ValueError("G7 request mismatch")
        first = len(DIAGNOSTIC)*2
        if batch == "cxplan01":
            jobs = [Job(by_seed[seed], name, ("plan",)) for i, seed in enumerate(PLAN)
                    for name in ("VB" if i % 2 else "BV")]
            first = 18
        elif batch == "cxcontrol01":
            jobs = [Job(by_seed[seed], name, ("E",)) for seed in DIAGNOSTIC for name in "AC"]
        else:
            order = [*DIAGNOSTIC, *sorted(set(by_seed)-set(DIAGNOSTIC))]
            jobs = [Job(by_seed[seed], name, ("M", "E")) for seed in order for name in "BD"]
    if len({j.key for j in jobs}) != len(jobs):
        raise ValueError("Duplicate requests")
    return jobs, first
