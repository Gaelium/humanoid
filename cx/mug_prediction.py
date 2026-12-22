"""Short G8 counterfactuals with the received command and the preceding 20 Hz sample."""
import json
import os
from pathlib import Path
import sys
import time
from statistics import median

import mujoco as mj
import numpy as np

from . import cool, mug_film, plate_batch as batch, plate_contact, rigid
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxrigid04"


def pair_states(archive):
    now = {k:archive[k] for k in batch.FIELDS}
    require(len(now["ctrl"]) >= 2)
    old = dict(now,ctrl=now["ctrl"][:-1])
    for key in ("qpos","qvel"):
        old[key] = now[key][1:]
    # Join ragged arrays before deduplication. Frame zero has no previous command.
    joined = {k:np.concatenate([now[k],old[k]]) for k in now}
    states,index = batch.unique([joined])
    n = len(now["ctrl"])
    current,delayed = index[0,:n],index[0,n:]
    require(len(delayed) == n-1)
    return states,current,delayed


def reconstruct(row,folder):
    """Use the exact execution XML for both controls and for MuJoCo Warp."""
    from cxsense import angles
    from . import combine, frozen, join, join_read
    require(mj.__version__ == "3.3.7" and join_read.verified(folder) == row
            and frozen.activate() == row["source"]["subset"])
    from fable import hardware, sight, world
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"] == "nominal"]
    override,scene = angles.scene(*join.CASES[0])
    case = sight.inherited(dict(nominal,room_spec=scene,seed=override["seed"]),"S")
    require(all(case[k] == v for k,v in override.items()) and case["sense_sides"]
            and combine.inspect(case,scene)[0] == row["binding"])
    xml = hardware.build(world.settings(case,scene),world.stub_plan())[3]
    require(combine.robot(xml) == row["binding"]["machine"] and sha(xml.encode()) == row["binding"]["assets"])
    return xml.encode()


def inputs(export=False):
    from . import replay
    folder,row = mug_film.identity()
    archive = replay.unpack(folder,dict(tape=row["tape"],duration=row["values"]["seconds"]))
    require(len(archive["t"]) == mug_film.N == 348 and OUT.resolve() == OUT)
    path = OUT/"fixture.xml"
    if export:
        xml = reconstruct(row,folder)
        if not path.exists():
            with path.open("xb") as out:
                out.write(xml)
    raw = read(path)
    require(sha(raw) == row["binding"]["assets"])
    model = mj.MjModel.from_xml_string(raw.decode())
    require(not model.na and model.opt.timestep == .00025 and
            model.opt.integrator == mj.mjtIntegrator.mjINT_IMPLICITFAST
            and model.opt.cone == mj.mjtCone.mjCONE_ELLIPTIC)
    states,now,late = pair_states(archive)
    n = len(states["ctrl"])
    require(mug_film.N <= n <= 695 and sum(map(len,(now,late))) == 695 and
            all(states[k].shape == (n,m) for k,m in zip(batch.FIELDS,(model.nq,model.nv,model.nu),strict=True)))
    meta = dict(tape=row["tape"]["sha256"],assets=sha(raw),machine=row["binding"]["machine"],
                inventory=sha(json.dumps(rigid.inventory(model),sort_keys=True).encode()),
                worlds=n,slots=695,distinct_pairs=int(np.sum(now[1:] != late)),steps_per_world=rigid.STEPS,
                map_sha256=sha(now.tobytes()+late.tobytes()),data={k:sha(v.tobytes()) for k,v in states.items()})
    return model,states,now,late,meta


def reference(mode):
    require(mj.__version__ == plate_contact.VERSIONS[mode] and OUT.resolve() == OUT)
    OUT.mkdir(mode=0o700,exist_ok=True)
    p = OUT/(mode+".npz")
    require(not p.exists() and not p.with_suffix(".json").exists())
    m,states,now,late,meta = inputs(mode == "native")
    if mode == "host":
        control("native",meta)
    q,v,counts,elapsed = batch.predict(m,states)
    features = rigid.features(m,q,v)
    require(np.isfinite(features).all())
    with p.open("xb") as f:
        np.savez(f,pos=q,vel=v,features=features,now=now,late=late,final_contacts=counts)
    steps = meta["worlds"]*rigid.STEPS
    save(p.with_suffix(".json"),dict(input=meta,version=mj.__version__,sha256=sha(read(p)),
                                    steps=steps,validation_s=elapsed))
    print(mode,meta["worlds"],"distinct mug worlds",steps,"new reference steps",elapsed,"s")


def control(mode,meta):
    p = OUT/(mode+".npz")
    raw = read(p.with_suffix(".json"))
    record = json.loads(raw)
    require(record["input"] == meta and record["version"] == plate_contact.VERSIONS[mode]
            and record["steps"] == meta["worlds"]*rigid.STEPS and sha(read(p)) == record["sha256"])
    with np.load(p,allow_pickle=False) as z:
        require(sha(z["now"].tobytes()+z["late"].tobytes()) == meta["map_sha256"])
        return z["features"],sha(raw)


def sensitivity(refs,features,clocks,now,late):
    """Report differences in paired decisions as well as the full individual errors."""
    require(len(now) == len(late)+1 and len(late) > 0 and len(features) == len(clocks))
    def affected(a):
        return {i+1 for i in batch.limits(a[now[1:]],a[late])["failures"]}
    first,second = affected(refs["native"]),affected(refs["host"])
    rows = []
    for values,clock in zip(features,clocks,strict=True):
        predicted = affected(values)
        missing = (first | second)-predicted
        extra = predicted-(first & second)
        def veto(flags):
            withheld = set(np.flatnonzero(np.isin(now[1:],flags) | np.isin(late,flags)).tolist())
            withheld = {i+1 for i in withheld}
            return dict(withheld=len(withheld),missed=sorted(missing-withheld),extra=sorted(extra-withheld))
        rows.append(dict(predicted=sorted(predicted),missed=sorted(missing),extra=sorted(extra),
                         transition=veto(clock["flagged"]),support=veto(clock["flagged"]+clock["supported"])))
    return dict(native=sorted(first),host=sorted(second),disputed=sorted(first ^ second),runs=rows)


def run(folder):
    from .plate_warp import Forecast
    require(mj.__version__ == "4.1.0")
    start = time.perf_counter()
    m,states,now,late,meta = inputs()
    solve = Forecast(m,states,deterministic=True,dense=True)
    require(m.opt.jacobian == mj.mjtJacobian.mjJAC_AUTO)
    solve.solve()
    pre = time.perf_counter()
    solve.capture_interval()
    compile_s = time.perf_counter()-pre
    solve.solve(rigid.STEPS)
    warm = time.perf_counter()-start
    results = []
    begin = time.time()
    for i in range(rigid.REPS):
        for group in ((1,rigid.STEPS) if i%2 == 0 else (rigid.STEPS,1)):
            results.append(solve.solve(group))
    stop = time.time()
    q,v,clocks = zip(*results,strict=True)
    features = [rigid.features(m,x,y) for x,y in zip(q,v,strict=True)]
    refs,digests = {},{}
    for name in plate_contact.VERSIONS:
        refs[name],digests[name] = control(name,meta)
    check = batch.evaluate(refs,features,clocks,[now,late],previous=0)
    effects = sensitivity(refs,features,clocks,now,late)
    stable = all(x.tobytes() == q[0].tobytes() and y.tobytes() == v[0].tobytes() and
                 all(c[k] == clocks[0][k] for k in ("flagged","supported")) for x,y,c in results)
    med = {str(g):median(r["elapsed_s"] for r in clocks if r["group"] == g) for g in (1,rigid.STEPS)}
    path = folder/"predictions.npz"
    with path.open("xb") as f:
        np.savez(f,pos=q,vel=v,features=features,now=now,late=late)
    return dict(batch=OUT.name,input=meta,setup_s=warm,capture_s=compile_s,start=begin,stop=stop,
                scratch_bytes=solve.scratch.used,reserved_bytes=solve.scratch.storage.capacity,
                steps=meta["worlds"]*rigid.STEPS*len(results),clocks=clocks,median_batch_s=med,
                speed=med["1"]/med[str(rigid.STEPS)],bitwise_repeat=stable,cpu_refs=digests,
                results=check,command_effects=effects,sha256=sha(read(path)),additional_task_rows=0)


if __name__ == "__main__":
    args = sys.argv[1:]
    mode = args[-1]
    require(mode in plate_contact.VERSIONS and os.sched_getaffinity(0) == {28} and
            os.getpriority(os.PRIO_PROCESS,0) == 15 and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if mode == "native" else ".local/gpu"))
    if args == [mode]:
        cool.MODULES += ("cx.mug_prediction",)
        sys.argv[1:] = ["--light","cx.mug_prediction","verify",mode]
        cool.main()
    else:
        require(args == ["verify",mode])
        reference(mode)
