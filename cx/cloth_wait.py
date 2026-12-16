"""Guarded lower-CPU launch of the original coupled study without numerical changes."""
import json
import sys

from .cuda_wait import configure
from .reference import ROOT
from .waitbench import score


def main():
    from .device import cloth_tasks
    cmd = ("cxcloth.coupled_study", *sys.argv[1:])
    if cmd not in dict(cloth_tasks()).values() or "--through" not in cmd:
        raise ValueError("Require a fixed non-pilot coupled study")
    evidence = json.loads((ROOT/"cx/results/cxwait02.json").read_text())
    checked = score(evidence["processes"])
    if not checked["retain"] or checked != evidence["summary"]:
        raise ValueError("Unqualified wait mode")
    configure("block")
    from cxcloth.coupled_study import main as study
    study()


if __name__ == "__main__":
    main()
