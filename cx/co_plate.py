"""Measure complementary GPU world parallelism with the original short plate prediction."""
import json
import sys
import time
from unittest.mock import patch

from .co_run import JOBS, inherited, require
from .reference import ROOT,sha


def inputs():
    from . import rigid
    import numpy as np
    import mujoco as mj
    old = json.loads((rigid.OUT/"warp.json").read_bytes())
    measure = json.loads((ROOT/"cx/results/cxdevice01.json").read_bytes())["rigid"]
    identity,data = rigid.states()
    source = rigid.OUT/old["data"]
    xml = (rigid.OUT/"fixture.xml").read_bytes()
    require(mj.__version__=="4.1.0" and source.resolve().parent==rigid.OUT and
            old["identity"]==measure["inputs"] and all(identity[k]==old["identity"][k] for k in identity)
            and sha(source.read_bytes())==old["sha256"]==measure["results"]["warp"]["array_sha256"]
            and sha(xml)==identity["xml"] and rigid.N==64 and rigid.STEPS==20)
    with np.load(source,allow_pickle=False) as f:
        reference = f["features"][0].copy()
    return mj.MjModel.from_xml_string(xml.decode()),data,reference,old["sha256"]


def run(folder):
    inherited(folder)
    from .cuda_wait import configure
    policy = configure("block")
    from . import rigid,rigid_warp
    import numpy as np
    model,streams,baseline,source = inputs()
    solvers = {}
    for factor in (1,2):
        # Change only the world count when constructing the captured graph.
        data = {k:np.tile(a,(factor,1)) for k,a in streams.items()}
        with patch.object(rigid_warp,"N",rigid.N*factor):
            solvers[factor] = rigid_warp.parallel(model,data)
    all_data,records = {},[]
    for idx,factor in enumerate((1,2,2,1)):
        solve = solvers[factor]
        solve()
        begin = time.time()
        t,cpu = time.monotonic(),time.process_time()
        trials = [solve() for _ in range(24)]
        elapsed,cost = time.monotonic()-t,time.process_time()-cpu
        end = time.time()
        require(abs((end-begin)-elapsed)<.05)
        q,v,times = zip(*trials,strict=True)
        all_data[f"q{idx}"],all_data[f"v{idx}"] = np.stack(q),np.stack(v)
        count = rigid.N*factor*len(trials)
        records.append(dict(factor=factor,worlds=count,steps=count*rigid.STEPS,begin=begin,end=end,
                            wall_s=elapsed,cpu_s=cost,worlds_s=count/elapsed,times=times,
                            event_s=sum(x["integrate_s"] for x in times)))
        print("Prediction",idx,rigid.N*factor,"worlds per launch",round(count/elapsed,1),"worlds/s",flush=True)
    path = folder/"states.npz"
    with path.open("xb") as f:
        np.savez(f,**all_data)
    for i,record in enumerate(records):
        q,v = all_data[f"q{i}"],all_data[f"v{i}"]
        features = rigid.features(model,q.reshape(-1,model.nq),v.reshape(-1,model.nv))
        checks = [rigid.compare(baseline,b) for b in features.reshape(-1,64,25)]
        record.update(all_within=all(r["all_within"] for r in checks),
                      within=sum(r["within"] for r in checks),
                      maxima={k:max(r["peaks"][k] for r in checks) for k in rigid.LIMITS})
    result = dict(batch="cxdual01",task="plate",policy=policy,records=records,
                  reference=source,states_sha256=sha(path.read_bytes()),additional_task_rows=0)
    with (folder/"result.json").open("x") as out:
        json.dump(result,out,sort_keys=True,allow_nan=False)


if __name__=="__main__":
    name, = sys.argv[1:]
    run(JOBS/"cxdual01"/name)
