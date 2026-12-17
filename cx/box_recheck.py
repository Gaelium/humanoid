"""Apply the actual retained GPU masks to the native 3.3.7 geometry routine."""
import json
import sys
import time
from unittest.mock import patch

import numpy as np

from . import twin
from .box_native import prepare,compare
from .box_data import screened
from .co_report import read
from .co_run import ROOT,JOBS,require,sha
from .feed import save


def run(folder):
    twin.prepare(folder,"recheck")
    begin = time.time()
    parent = read(ROOT/"cx/results/cxbox01_control.json")
    gpu = read(ROOT/"cx/results/cxbox01_device.json")
    ref,test = json.loads(parent),json.loads(gpu)
    require(ref["eligible"] and test["eligible"] and test["screen"]["omitted"]==0)
    mask = JOBS/"cxdual01"/test["folder"]/"mask.npy"
    require(sha(read(mask))==test["mask_sha256"])
    data = np.load(mask,allow_pickle=False)
    world,states,pose,proof = prepare()
    require(proof==ref["results"]["inputs"])
    golden,summary = compare(world,states,data)
    require(summary["ordered_hash"]==ref["results"]["comparison"]["ordered_hash"] and
            summary["pair_hash"]==ref["results"]["comparison"]["pair_hash"] and
            summary["kept"]==test["screen"]["retained"] and not ((golden==1)&(data==0)).any())
    estimated = {k:v["wall_us"]+summary["cpu_us_checked"] for k,v in test["rates"].items()}
    save(folder/"result.json",dict(name="recheck",batch="cxbox01",begin=begin,end=time.time(),
        control=sha(parent),device=sha(gpu),checked=summary,estimated_us=estimated,
        projected_speedup={k:summary["cpu_us_native"]/v for k,v in estimated.items()},additional_task_rows=0))


if __name__=="__main__":
    if len(sys.argv)==1:
        with patch.dict(twin.TASKS,recheck=("cx.box_recheck",360.)):
            twin.launch("recheck")
    else:
        name, = sys.argv[1:]
        run(twin.BASE/name)
