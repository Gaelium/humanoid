"""cxwait01. Fresh processes, same plate graph, different CPU synchronization."""
from pathlib import Path
from statistics import median
from time import perf_counter
import argparse
import json
from uuid import uuid4

from .cuda_wait import configure
from .reference import ROOT, git, sha

STAGES = ("auto1", "block1", "block2", "auto2")
BATCH = "cxwait01"
OUT = ROOT/".local/cxjobs"/BATCH
REPS = 12


def mode(stage):
    if stage not in STAGES:
        raise ValueError("Unknown process order")
    return stage[:-1]


def score(rows):
    if [r["stage"] for r in rows] != list(STAGES):
        raise ValueError("Need the full ordered comparison")
    summary = {}
    for policy in ("auto", "block"):
        group = [r for r in rows if mode(r["stage"]) == policy]
        clocks = [t for row in group for t in row["times"]]
        if len(clocks) != REPS*2 or any(r["policy"]["policy"] != policy for r in group):
            raise ValueError("Require verified policies and all samples")
        fields = ("elapsed_s", "cpu_s", "integrate_s")
        if any(not 0 < t[k] < 1000 for t in clocks for k in fields):
            raise ValueError("Invalid timing")
        summary[policy] = {k:median(t[k] for t in clocks) for k in fields}
    cpu = summary["block"]["cpu_s"]/summary["auto"]["cpu_s"]
    wall = summary["block"]["elapsed_s"]/summary["auto"]["elapsed_s"]
    equivalent = all(row["equivalent"] for row in rows)
    return dict(aggregate=summary, cpu_ratio=cpu, wall_ratio=wall, equivalent=equivalent,
                retain=equivalent and cpu <= .5 and wall <= 1.25)


def source():
    files = ["cuda_wait.py", "waitbench.py", "WAIT.md", "rigid.py", "rigid_warp.py"]
    return {name:sha((Path(__file__).parent/name).read_bytes()) for name in files}


def prior(n):
    records = []
    for stage in STAGES[:n]:
        row = json.loads((OUT/(stage+".json")).read_bytes())
        if row["source"] != source() or row["stage"] != stage or row["batch"] != BATCH:
            raise ValueError("Unmatched earlier process")
        records.append(row)
    return records


def run(stage):
    if OUT.resolve() != OUT:
        raise ValueError("Redirected result directory")
    OUT.mkdir(parents=True, exist_ok=True)
    n = STAGES.index(stage)
    earlier = prior(n)
    if any((OUT/(name+".json")).exists() for name in STAGES[n:]):
        raise ValueError("Completed stage already exists")
    t0 = perf_counter()
    policy = configure(mode(stage))
    from . import rigid, rigid_warp
    from .worker import store, now
    import numpy as np
    import mujoco as mj

    old = json.loads((rigid.OUT/"warp.json").read_bytes())
    measurement = json.loads((ROOT/"cx/results/cxdevice01.json").read_bytes())["rigid"]
    identity, streams = rigid.states()
    data = rigid.OUT/old["data"]
    xml = (rigid.OUT/"fixture.xml").read_bytes()
    if (old["identity"] != measurement["inputs"] or data.resolve().parent != rigid.OUT or
            old["sha256"] != measurement["results"]["warp"]["array_sha256"] or
            sha(data.read_bytes()) != old["sha256"] or mj.__version__ != "4.1.0" or
            any(old["identity"][key] != val for key, val in identity.items()) or sha(xml) != identity["xml"]):
        raise ValueError("Different model, tape or reference result")
    with np.load(data, allow_pickle=False) as f:
        baseline = f["features"][0]
    model = mj.MjModel.from_xml_string(xml.decode())
    solve = rigid_warp.parallel(model, streams)
    solve()
    setup_s = perf_counter()-t0
    start = now()
    samples = [solve() for _ in range(REPS)]
    end = now()
    features = np.stack([rigid.features(model, q, v) for q,v,_ in samples])
    tests = [rigid.compare(baseline, x) for x in features]
    output = OUT/(stage+"-"+uuid4().hex+".npz")
    with output.open("xb") as f:
        np.savez(f, features=features)
    record = dict(batch=BATCH, stage=stage, revision=git("rev-parse", "HEAD").decode().strip(),
                  source=source(), policy=policy, setup_s=setup_s, begin=start, end=end,
                  features_sha256=sha(output.read_bytes()), arrays=output.name,
                  reference_sha256=old["sha256"], within=[r["within"] for r in tests],
                  equivalent=all(r["all_within"] for r in tests),
                  maxima={k:max(r["peaks"][k] for r in tests) for k in rigid.LIMITS},
                  times=[t for _,_,t in samples])
    store(OUT/(stage+".json"), record)
    print(stage, record["equivalent"], {k:median(t[k] for t in record["times"])
                                       for k in ("elapsed_s", "cpu_s", "integrate_s")}, flush=True)
    if stage == STAGES[-1]:
        print(json.dumps(score([*earlier, record])), flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("stage", choices=STAGES)
    run(cli.parse_args().stage)
