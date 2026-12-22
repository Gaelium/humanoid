"""Permit readback under the existing light guard without opening generic worker entry points."""
from pathlib import Path
import os
import re
import sys

from . import cool
from .co_run import require
from .reference import ROOT

NATIVE = {"cx.join_read": ((),), "cx.join_watch_read": ((),), "cx.interactions": (("report",),),
          "cx.join_evidence": (("view",), ("watch",)), "cx.overlap": (("final",),),
          "cx.room_routes": (("full",),), "cx.epoch_receipt": ((),)}
CLOTH = {"cx.garment_epoch": (("prefix",),)+tuple((cell,stage) for stage in ("grip","full")
                          for cell in ("short0", "short1", "long1", "long0"))}


def validate(module, args, path):
    choices = NATIVE if path == ROOT/".venv" else CLOTH if path == ROOT/".local/gpu" else {}
    if path == ROOT/".local/gpu" and module == "cx.device_evidence":
        require(len(args) == 1 and re.fullmatch("physics-[a-f0-9]{32}", args[0]))
    elif path == ROOT/".venv" and module == "cx.spoon_trial":
        require(len(args) == 2 and args[0] == "report" and re.fullmatch("spoont[01][dbft]-[a-f0-9]{32}", args[1]))
    else:
        require(tuple(args) in choices.get(module, ()), "Unregistered readback or wrong interpreter")


if __name__ == "__main__":
    module, *args = sys.argv[1:]
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS, 0) == 15 and
            os.environ.get("CUDA_VISIBLE_DEVICES") == "")
    validate(module, args, Path(sys.prefix))
    cool.MODULES += (module,)
    sys.argv[1:] = ["--light", module, *args]
    cool.main()
