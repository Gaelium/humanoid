"""Batched plate forecasts over eight measured actions. Keep both native contact controls."""
import csv
import json
import os
from pathlib import Path
import sys
import time
from statistics import median

import numpy as np

from . import cool, plate_contact, rigid
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxrigid03"
NAMES = [method+"/"+profile for profile in ("native","slow9","slow6","staged") for method in "SR"]
FIELDS = ("qpos","qvel","ctrl")


class IntervalScratch:
    """Assign disjoint aligned slices of one bounded allocation for a CUDA loop body.

    Warp keeps the pointers in the captured graph. Keep the backing array alive
    as long as the graph, without recycling a slice during capture or replay.
    """
    def __init__(self,storage):
        require(storage.ptr and storage.ptr % 256 == 0 and 0 < storage.capacity < 2**31)
        self.storage = storage
        self.used = 0

    def allocate(self,size_in_bytes):
        require(size_in_bytes >= 0)
        start = self.used
        stop = start+max(256,(size_in_bytes+255)//256*256)
        require(stop <= self.storage.capacity,"Interval would exceed its reserved CUDA memory")
        self.used = stop
        return self.storage.ptr+start

    def deallocate(self,ptr,size_in_bytes):
        # Called when Warp drops a Python temporary. The recorded kernel still uses it.
        pass


def unique(streams):
    """Stable first occurrence. Keep every source slot, including shared pre-contact states."""
    index,where = {},[]
    for panel in streams:
        lengths = {len(panel[k]) for k in FIELDS}
        require(len(lengths) == 1 and all(panel[k].dtype == np.float64 and np.isfinite(panel[k]).all()
                                          for k in FIELDS))
        mapping = []
        for j in range(lengths.pop()):
            key = tuple(panel[k][j].tobytes() for k in FIELDS)
            mapping.append(index.setdefault(key,len(index)))
        where.append(mapping)
    data = {k:np.stack([np.frombuffer(row[i],dtype=np.float64) for row in index])
            for i,k in enumerate(FIELDS)}
    return data,np.asarray(where,dtype=np.int32)


def inputs():
    m,original = plate_contact.inputs()
    raw = read(rigid.PLATE/"rows.jsonl")
    require(sha(raw) == json.loads(read(ROOT/"cxsense/cxplate01.json"))["rows_sha256"])
    recorded = {r["id"]:r for r in map(json.loads,raw.splitlines())}
    published = list(csv.DictReader(read(ROOT/"cxsense/cxplate01.csv").decode().splitlines()))
    require([r["method"]+"/"+r["profile"] for r in published] == NAMES and set(recorded) == set(NAMES))
    samples,sources = [],[]
    for name,public in zip(NAMES,published,strict=True):
        record = recorded[name]
        tape = record["readings"]["tape"]
        p = rigid.PLATE/"tapes"/tape["file"]
        require(p.parent == rigid.PLATE/"tapes" and sha(read(p)) == tape["sha256"] == public["tape_sha256"]
                and record["assets_sha256"] == public["assets_sha256"] == recorded["S/native"]["assets_sha256"])
        with np.load(p,allow_pickle=False) as z:
            ix = rigid.indices(z["phase"])
            require(np.allclose(z["t"][ix],ix/20.,atol=1.e-8,rtol=0))
            samples.append({k:np.ascontiguousarray(z[k][ix]) for k in FIELDS})
        sources.append(dict(name=name,tape=tape["sha256"],frames=ix.tolist()))
    states,where = unique(samples)
    n = len(states["qpos"])
    require(where.shape == (8,64) and 64 < n <= 512 and np.array_equal(where[0],np.arange(64))
            and all(np.array_equal(states[k][:64],original[k]) for k in FIELDS))
    meta = dict(sources=sources,slots=int(where.size),worlds=n,map_sha256=sha(where.tobytes()),
                data={k:sha(x.tobytes()) for k,x in states.items()})
    return m,states,where,meta


def predict(m, states, first=0):
    """One independent controller interval per new state. Never re-run a frozen prefix."""
    import mujoco as mj
    n = len(states["qpos"])
    require(0 <= first < n and set(states) == set(FIELDS))
    flags = []
    d = mj.MjData(m)
    start = time.perf_counter()
    q,v = [],[]
    for i in range(first,n):
        mj.mj_resetData(m,d)
        for field in FIELDS:
            getattr(d,field)[:] = states[field][i]
        mj.mj_step(m,d,nstep=rigid.STEPS)
        require(not d.warning.number.any() and abs(d.time-.005) < 1.e-8)
        flags.append(int(d.ncon))
        q.append(d.qpos.copy())
        v.append(d.qvel.copy())
    return np.stack(q),np.stack(v),flags,time.perf_counter()-start


def reference(mode):
    import mujoco as mj
    require(mj.__version__ == plate_contact.VERSIONS[mode] and OUT.resolve() == OUT)
    OUT.mkdir(mode=0o700,exist_ok=True)
    p = OUT/(mode+".npz")
    require(not p.exists() and not p.with_suffix(".json").exists())
    m,states,_,meta = inputs()
    old,saved = plate_contact.original(mode)
    q,v,flags,elapsed = predict(m,states,64)
    pos,vel = np.vstack((old["pos"][0],q)),np.vstack((old["vel"][0],v))
    features = rigid.features(m,pos,vel)
    require(np.isfinite(features).all() and np.array_equal(features[:64],old["features"][0]))
    with p.open("xb") as f:
        np.savez(f,features=features,pos=pos,vel=vel,final_contact_counts=flags)
    steps = len(q)*rigid.STEPS
    save(p.with_suffix(".json"),dict(version=mj.__version__,input=meta,sha256=sha(read(p)),steps=steps,
                                   original=saved["sha256"],validation_s=elapsed))
    print(mode,meta["worlds"],"distinct worlds",steps,"new control steps",elapsed,"s")


def controls(meta):
    result,hashes = {},{}
    for key,version in plate_contact.VERSIONS.items():
        p = OUT/(key+".npz")
        raw = read(p.with_suffix(".json"))
        report = json.loads(raw)
        require(report["input"] == meta and report["version"] == version
                and report["steps"] == (meta["worlds"]-64)*rigid.STEPS
                and sha(read(p)) == report["sha256"] and report["original"] == plate_contact.original(key)[1]["sha256"])
        with np.load(p,allow_pickle=False) as f:
            result[key] = f["features"]
        hashes[key] = sha(raw)
    return result,hashes


def limits(a,b):
    """Use the original 64-row comparator on slices without changing its tolerances."""
    require(a.shape == b.shape and a.shape[1] == 25 and len(a) > 0)
    parts = []
    for start in range(0,len(a),rigid.N):
        block = slice(start,start+rigid.N)
        n = len(a[block])
        def pad(x):
            return np.pad(x[block],((0,rigid.N-n),(0,0)),mode="edge")
        parts.append({k:v[:n] for k,v in rigid.discrepancy(pad(a),pad(b)).items()})
    errors = {k:np.concatenate([p[k] for p in parts]) for k in rigid.LIMITS}
    passed = np.logical_and.reduce([v <= rigid.LIMITS[k] for k,v in errors.items()])
    return dict(n=len(a),failures=np.flatnonzero(~passed).tolist(),peaks={k:float(v.max()) for k,v in errors.items()})


def evaluate(controls,features,clocks,where,previous=64):
    a,b = controls["native"],controls["host"]
    versions = limits(a,b)
    cpu = set(versions["failures"])
    result = []
    for y,clock in zip(features,clocks,strict=True):
        native,host = limits(a,y),limits(b,y)
        failed = set(native["failures"]) | set(host["failures"])
        bad = failed | cpu
        change = set(clock["flagged"])
        fixed = change | set(clock["supported"])
        require(fixed <= set(range(len(a))))
        def test(flagged,pool):
            retained = pool-flagged
            return dict(n=len(pool),sent=len(pool & flagged),retained=len(retained),
                        missed=sorted(failed & retained),cpu_disputes_retained=sorted(cpu & retained),
                        extra=len(flagged & pool-bad),clear=not bool(retained & bad))
        groups = [set(range(len(a)))]
        if previous:
            groups.append(set(range(previous,len(a))))
        result.append(dict(native=native,host=host,repeat=limits(features[0],y),
                    transition=[test(change,g) for g in groups],support=[test(fixed,g) for g in groups],
                    slot_violations=[len(set(map(int,ids)) & failed) for ids in where]))
    return dict(versions=versions,runs=result)


def compare_layouts(sparse,clocks,features,comparison):
    """Compare identical inputs across storage layouts, without using a reference to set a veto."""
    before,old = sparse
    sent = set(before["clocks"][0]["flagged"])
    rows = []
    for c,y,checks in zip(clocks,features,comparison["runs"],strict=True):
        difference = limits(old,y)
        bad = set(checks["native"]["failures"]) | set(checks["host"]["failures"])
        rows.append(dict(difference=difference,changed_referrals=sorted(set(c["flagged"]) ^ sent),
                         previously_retained_failures=sorted(bad-sent),
                         clear=checks["transition"][0]["clear"] and not (bad-sent)))
    return dict(comparisons=rows,speed=before["median_batch_s"]/median(c["elapsed_s"] for c in clocks))


def prior(meta,digests):
    """Verify the existing deterministic sparse run and all independent controls."""
    from .thermal_epoch import BASE
    key = "warp-d5cb3792d78b47d482dcbd472990e2fa"
    p = BASE/key
    end = json.loads(read(p/"end.json"))
    data = read(p/"result.json")
    require(sha(data) == end["files"]["result.json"] ==
            "4776bbc4cb642a99579ed634e3befaaa8ae74e852ec31241d358d73bc35d1f38")
    result = json.loads(data)["work"]
    require(end["status"] == 0 and result["batch"] == OUT.name and
            result["input"] == meta and result["cpu_refs"] == digests and result["bitwise_repeat"] and
            sha(read(p/"predictions.npz")) == result["sha256"])
    with np.load(p/"predictions.npz",allow_pickle=False) as archive:
        return result,archive["features"][0]


def run(folder, *, dense=False):
    """Predict all distinct worlds simultaneously. Load CPU controls only after GPU output."""
    import mujoco as mj
    from .plate_warp import Forecast
    t0 = time.perf_counter()
    require(mj.__version__ == "4.1.0")
    m,x,where,meta = inputs()
    solve = Forecast(m,x,deterministic=True,dense=dense)
    require(m.opt.jacobian == mj.mjtJacobian.mjJAC_AUTO)
    solve.solve()
    setup = time.perf_counter()-t0
    start = time.time()
    values = [solve.solve() for _ in range(rigid.REPS)]
    stop = time.time()
    q,v,clocks = zip(*values,strict=True)
    features = [rigid.features(m,a,b) for a,b in zip(q,v,strict=True)]
    references,digests = controls(meta)
    comparison = evaluate(references,features,clocks,where)
    repeat = all(pos.tobytes() == q[0].tobytes() and vel.tobytes() == v[0].tobytes()
                 and all(c[k] == clocks[0][k] for k in ("flagged","supported"))
                 for pos,vel,c in values[1:])
    dest = folder/"predictions.npz"
    with dest.open("xb") as f:
        np.savez(f,pos=q,vel=v,features=features,source_indices=where)
    steps = len(x["qpos"])*rigid.STEPS*rigid.REPS
    extra = {}
    if dense:
        extra["layout"] = compare_layouts(prior(meta,digests),clocks,features,comparison)
    return dict(batch="cxrigid05" if dense else OUT.name,setup_s=setup,input=meta,start=start,stop=stop,steps=steps,
                median_batch_s=median(c["elapsed_s"] for c in clocks),bitwise_repeat=repeat,clocks=clocks,
                cpu_refs=digests,results=comparison,sha256=sha(read(dest)),additional_task_rows=0,**extra)


def dense_run(folder):
    return run(folder,dense=True)


if __name__ == "__main__":
    args = sys.argv[1:]
    mode = args[-1]
    require(mode in plate_contact.VERSIONS and os.sched_getaffinity(0) == {28} and
            os.getpriority(os.PRIO_PROCESS,0) == 15 and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if mode == "native" else ".local/gpu"))
    if args == [mode]:
        cool.MODULES += ("cx.plate_batch",)
        sys.argv[1:] = ["--light","cx.plate_batch","verify",mode]
        cool.main()
    else:
        require(args == ["verify",mode])
        reference(mode)
