"""Compile and verify the screen separately under the slower device guard."""
import json
import sys
from unittest.mock import patch

import numpy as np

from . import co_run
from .box_device import reference,control,plan,stress,screened
from .co_run import JOBS,ROOT,require,sha
from .co_report import read
from .feed import save

STOP = "2a7aaebb3e41b2eb58e2ebb0380c2d81998465942c591683c87756af211a33c7"


def run(folder):
    co_run.inherited(folder)
    from .cuda_wait import configure
    policy = configure("block")
    import warp as wp
    from robot.weave import device
    wp.config.quiet = True
    data,control_sha = reference()
    reports = []
    require(sha(read(ROOT/"cx/results/cxbox01_stop.json"))==STOP)
    with device(dict(device="cuda:0"),1300) as guard:
        for fixture in (stress(),data):
            expected,_ = control(wp,fixture)
            guard.check()
            observed = plan(wp,fixture,len(expected),True)()
            require(np.array_equal(observed,expected))
            report = screened(fixture,observed)
            require(report["omitted"]==0)
            reports.append(report)
            guard.check()
    files = {p:sha(read(ROOT/"cx"/p)) for p in ("box_warm.sh","BOX_WARM.md","box_device.py",
                                                 "box_warp.py","box_data.py","box_native.py")}
    save(folder/"result.json",dict(task="warmboxes",batch="cxbox01",source=files,policy=policy,
         stop=STOP,control=control_sha,stress=reports[0],screen=reports[1],additional_task_rows=0))


if __name__=="__main__":
    if len(sys.argv)==1:
        reference()
        with patch.dict(co_run.TASKS,warmboxes=("cx.box_warm",360.,7.)):
            co_run.launch("warmboxes")
    else:
        name, = sys.argv[1:]
        require(name.startswith("warmboxes-") and "/" not in name)
        run(JOBS/"cxdual01"/name)
