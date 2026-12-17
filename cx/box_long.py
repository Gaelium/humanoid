"""Longer native geometry comparison, separately registered after a short duty failure."""
import json
import sys
import time
from unittest.mock import patch
import numpy as np

from . import twin,box_native as base,box_planes
from .box_data import screened,stress
from .co_run import ROOT,require,sha
from .feed import save

SHORT = "60fac0674c445db18604c423e1ce981ac09a1da3525a13dbbc80c351b207155c"
PASSES = 24


def validate(fn):
    d = stress()
    m = np.zeros_like(d["near"])
    for i,pose in enumerate(d["pose"]):
        pos = np.ascontiguousarray(pose[:,0])
        mat = np.ascontiguousarray(pose[:,1:].swapaxes(-1,-2)).reshape(2,9)
        vis = box_planes.select(fn,d["first"],d["second"],d["size"],d["radius"],pos,mat,base.BAND)
        m[i,vis(pos)] = 1
    np.testing.assert_array_equal(m.reshape(4,7),np.tile([1,1,1,1,1,0,0],(4,1)))
    result = screened(d,m)
    require(result["omitted"]==0)
    return result


def pooled(reports):
    require(len(reports)==PASSES)
    first = reports[0]
    mutable = ("cpu_us_native","cpu_us_checked","cpu_ratio")
    same = {k:v for k,v in first.items() if k not in mutable}
    require(all(all(d[k]==v for k,v in same.items()) and d["cpu_us_native"]>0 and
                d["cpu_us_checked"]>0 for d in reports))
    means = {k:sum(r[k] for r in reports)/PASSES for k in mutable[:2]}
    return dict(**same,**means,passes=PASSES,cpu_ratio=means["cpu_us_native"]/means["cpu_us_checked"],
                pass_us=[[r["cpu_us_native"],r["cpu_us_checked"]] for r in reports])


def run(folder):
    twin.prepare(folder,"boxes")
    begin,cpu = time.time(),time.process_time()
    pilot = (ROOT/"cx/results/cxbox01_short.json").read_bytes()
    require(sha(pilot)==SHORT and not json.loads(pilot)["eligible"])
    target = json.loads(pilot)["results"]["comparison"]
    fn,library = box_planes.build(folder)
    check = validate(fn)
    world,states,pose,proof = base.prepare()
    screen = box_planes.select(fn,world._first,world._second,world.m.geom_size,world.m.geom_rbound,
                               world.v.geom_xpos,world.v.geom_xmat,base.BAND)
    start = time.time()
    values = [[],[]]
    for i in range(PASSES):
        for mode in (i%2,1-i%2):
            golden,report = base.compare(world,states,screen=screen if mode else None)
            require(all(report[k]==target[k] for k in ("ordered_hash","pair_hash","frames","native_near")))
            values[mode].append(report)
    end = time.time()
    require(pose.shape==(64,world.m.ngeom,4,3) and np.isfinite(pose).all())
    p = folder/"geometry.npz"
    with p.open("xb") as f:
        np.savez(f,pose=pose,size=world.m.geom_size,radius=world.m.geom_rbound,
                 first=world._first.astype(np.int32),second=world._second.astype(np.int32),near=golden)
    files = {k:sha((ROOT/"cx"/k).read_bytes()) for k in
             ("BOX_STABLE.md","box_planes.py","box_long.sh","box_native.py","box_data.py")}
    save(folder/"result.json",dict(name="boxes",batch="cxbox01",begin=begin,start=start,end=end,
        band=base.BAND,expansion=base.PAD,data_sha256=sha(p.read_bytes()),inputs=proof,
        comparison=pooled(values[0]),planes=pooled(values[1]),pilot=SHORT,library=library,
        stress=check,sources=files,protocol=sha((ROOT/"cx/BOX.md").read_bytes()),
        cpu_s=time.process_time()-cpu,additional_task_rows=0))


if __name__=="__main__":
    name, = sys.argv[1:]
    if name=="boxes":
        with patch.dict(twin.TASKS,boxes=("cx.box_long",360.)):
            twin.launch(name)
    else:
        run(twin.BASE/name)
