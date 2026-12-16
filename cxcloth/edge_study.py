"""cxcloth13. Retain independent host and device checks for a geometric design grid."""
from hashlib import sha256
from statistics import median
from time import perf_counter, process_time
from uuid import uuid4

import numpy as np

from cx.reference import git, ROOT, sha
from cx.worker import store, now
from . import edge


def signature(outputs):
    h = sha256()
    for a in outputs:
        h.update(a.tobytes())
    return h.hexdigest()


def main():
    from .edge_device import Batch
    directory = ROOT/".local/cxcloth/cxcloth13"/uuid4().hex
    if directory.resolve()!=directory:
        raise ValueError("Redirected study")
    directory.mkdir(parents=True)
    files = ("edge.py","edge_device.py","edge_study.py","protocol13.md")
    origin = dict(batch="cxcloth13", started=now(), revision=git("rev-parse","HEAD").decode().strip(),
                  files={k:sha((ROOT/"cxcloth"/k).read_bytes()) for k in files})
    store(directory/"start.json",origin)
    table = edge.grid()
    params = np.array([edge.EPS,31.6,.78,.65])
    stamp = perf_counter()
    control = edge.vector(table)
    first_host = perf_counter()-stamp
    stamp = perf_counter()
    solve = Batch(table,edge.ERR)
    device, _ = solve.run(table,edge.ERR,params)
    first_device = perf_counter()-stamp
    original = dict(cpu=signature(control),cuda=signature(device))
    mismatch = int(np.count_nonzero(device[0]!=control[0]))
    err = float(np.max(abs(device[1]-control[1])))
    rows = []
    for rep in range(4):
        for name in (("cpu","cuda") if rep%2==0 else ("cuda","cpu")):
            t,cpu = perf_counter(),process_time()
            result, event = (edge.vector(table),None) if name=="cpu" else solve.run(table,edge.ERR,params)
            wall_s,cpu_s = perf_counter()-t,process_time()-cpu
            rows.append(dict(rep=rep, method=name, wall_s=wall_s,cpu_s=cpu_s, event_ms=event,
                             same=signature(result)==original[name]))
    clean = mismatch==0 and err<=1.e-8 and all(r["same"] and
            (r["method"]=="cpu" or r["event_ms"]>0.) for r in rows)
    medians = {m:median(r["wall_s"] for r in rows if r["method"]==m) for m in original}
    out = dict(**origin, first_s=dict(cpu=first_host,cuda=first_device),
               device=solve.device.name,tests=rows, wall_s=medians,
               ratio=medians["cpu"]/medians["cuda"], signatures=original, grid=signature([table,edge.ERR]),
               mismatches=mismatch, max_lead_error_mm=err, verified=clean,
               geometry=edge.report(table,*control) if clean else None)
    store(directory/"results.json",out)
    print(directory.name,clean, mismatch,err,medians)
    if not clean:
        raise ValueError("Geometry not verified")


if __name__ == "__main__":
    main()
