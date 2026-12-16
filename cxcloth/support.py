"""cxcloth12. Signed force bounds for a recorded Grip prefix. No simulation."""
import argparse
import json
import math
import os
import time
from types import SimpleNamespace
from uuid import uuid4

import numpy as np

from robot import ledger
from .access import HERE, digest
from .coupled_frames import scene
from .coupled_log import boundary, closing, now, read_block, write_json
from .coupled_setup import (
    ACTIVATE, BASE, BEGIN, CELLS, DT, GRIP, LIFT, ROOT, SAMPLE, SUBSTEPS, observer, serial,
)
from .reaction import journal
from .shear import HALF_BIN
from .transport import frame

OUT = BASE.parent/"cxcloth12"
PERTURBATION = .001
SIGN = .001
WEIGHT = .0258*9.81


def projections(q, yaw, mu, n, m, delta):
    """Return closed intervals [lower, upper] in N for every exchange."""
    if (q.ndim != 4 or q.shape[1:] != (2, 3, 3) or not len(q) or not np.isfinite(q).all()
            or np.any(q[:, :, 2, :2] < 0.) or np.any(q[:, :, 2, 2])
            or not np.isfinite([yaw, mu, n, m, delta]).all() or mu <= 0.
            or min(n, m) < 1 or int(n) != n or int(m) != m or not 0. <= delta < 1.):
        raise ValueError("Invalid paired force history or skin")
    applied = -q[:, :, 0]
    top, other = q[:, :, 2, 0], q[:, :, 2, 1]
    k = math.hypot(1., mu)
    cap = k*(top+n*HALF_BIN)*(1.+delta)
    allowance = (math.sqrt(3.)*(n+m)*HALF_BIN + delta*k*(top+other)
                 + k*(other+m*HALF_BIN)*(1.+delta))
    bad = np.linalg.norm(applied, axis=2) > cap+allowance

    def interval(values):
        return np.stack((np.maximum(-cap, values-allowance), np.minimum(cap, values+allowance)), axis=-1)

    axial = interval(applied@frame(yaw)[:, 0])
    return SimpleNamespace(
        up=interval(applied[:, :, 2]).sum(axis=1),
        into=axial.sum(axis=1),
        opposed=np.minimum(-axial[:, 0, ::-1], axial[:, 1]),
        limit=cap.sum(axis=1),
        bad=bad,
        both=np.all(top >= .05, axis=1),
        lower=np.any(other > 0., axis=1),
    )


def window(p, part):
    """Return directional counts and impulse, without inferring retention."""
    up, into, opposed = (v[part] for v in (p.up, p.into, p.opposed))
    if (not len(up) or p.bad[part].any()
            or any(np.any(v[:, 0] > v[:, 1]) for v in (up, into, opposed))):
        raise ValueError("Missing window or inconsistent force interval")
    both = p.both[part]
    def counts(condition):
        return dict(all=int(condition.sum()), bilateral=int((condition & both).sum()))
    return dict(exchanges=len(up), lower=int(p.lower[part].sum()), bilateral=int(both.sum()),
                up_mNs=up.sum(axis=0)*(1000.*DT), into_mNs=into.sum(axis=0)*(1000.*DT),
                peak_up_N=up.max(axis=0), peak_opposed_N=opposed.max(axis=0),
                upward_mN=counts(up[:, 0] > SIGN), downward_mN=counts(up[:, 1] < -SIGN),
                opposed_mN=counts(opposed[:, 0] > SIGN),
                potential_weight=int((p.limit[part] >= WEIGHT).sum()),
                upper_weight=int((up[:, 1] >= WEIGHT).sum()), lower_weight=int((up[:, 0] >= WEIGHT).sum()))


def diagnose(q, yaw, mu, n, m, acquisition):
    if q.shape != (6400, 2, 3, 3) or len(acquisition) != 24:
        raise ValueError("Missing Grip history")
    np.testing.assert_array_equal(q[-480::20, :, 2, 0].min(axis=1), acquisition)
    nominal = projections(q, yaw, mu, n, m, 0.)
    primary = projections(q, yaw, mu, n, m, PERTURBATION)
    def mismatches(p):
        bad = np.flatnonzero(p.bad.any(axis=1))
        return dict(exchanges=len(bad), per_pad=p.bad.sum(axis=0),
                    first_tick=GRIP+int(bad[0]) if len(bad) else None)
    result = dict(mu=mu, yaw_rad=yaw, top_sites=n, lower_sites=m, perturbation=PERTURBATION,
                  weight_N=WEIGHT, acquisition_hits=int(np.count_nonzero(primary.both[-480::20])),
                  rounding_inconsistent=mismatches(nominal), adverse_inconsistent=mismatches(primary),
                  interpretable=bool(not primary.bad.any()))
    if result["interpretable"]:
        result.update(grip=window(primary, slice(None)), initial=window(primary, slice(4978)),
                      late=window(primary, slice(-480, None)))
    return result


def read(name):
    """Read only the authenticated prefix, including when a continuation exists."""
    data = scene(name, "grip")
    a, r = data.a, data.record
    progress = r["progress"]
    if (not r["archive_control_ok"] or a.record["reference_faults"] or r["outcome"] != "diagnostic"
            or progress["begin"] != ACTIVATE or progress["end"] != LIFT+1 or progress["blocks"] != 49
            or r["clock"] != (LIFT+1-ACTIVATE)*SUBSTEPS
            or not math.isclose(a.stack.layers[-1]["mass"]*9.81, WEIGHT, rel_tol=1.e-12)):
        raise ValueError("Expected a complete registered 4 mm Grip prefix")
    probe = observer(a)
    sha = r["root_sha256"]
    begin = ACTIVATE
    rows = []
    for j in range(progress["blocks"]):
        end = boundary(begin)
        meta, raw, sha = read_block(data.folder/f"block-{j:04d}.npz", sha, begin, end)
        if raw["clock"].tolist() != [(end-ACTIVATE)*SUBSTEPS]:
            raise ValueError("Wrong block clock")
        probe.rows.extend(meta["observations"])
        rows.append(raw["journal"])
        begin = end
    history = np.concatenate(rows)
    samples = meta["task"]["acquisition"]
    if (begin != LIFT+1 or sha != progress["chain_sha256"]
            or digest(history.tobytes()) != progress["reactions_sha256"]
            or [row["tick"] for row in probe.rows] != list(range(BEGIN, LIFT, SAMPLE))
            or closing(history, SimpleNamespace(acquisition=samples)) != r["grip"]
            or probe.score() != r["probe"]):
        raise ValueError("Journal or scores disagree")
    if a.cell.rule == "nodes":
        _, archive, hashes = journal(ROOT/".local/progress", a.row)
        if hashes != r["journal"] or archive["journal"][:len(history)].tobytes() != history.tobytes():
            raise ValueError("Original control differs from its historical archive")
    top = a.record["top_sites"]
    result = diagnose(history[GRIP-ACTIVATE:LIFT-ACTIVATE], a.stack.layers[-1]["yaw"],
                      a.c["face_mu"], top, a.record["sites"]-top, samples)
    return dict(report_sha256=data.report_sha256, chain_sha256=sha, reactions_sha256=progress["reactions_sha256"],
                original_control=a.cell.rule == "nodes", interference_tick=r["interference_tick"], **result)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("cell", choices=CELLS)
    args = cli.parse_args()
    if os.environ.get("CUDA_VISIBLE_DEVICES") != "" or len(os.sched_getaffinity(0)) != 1:
        cli.error("Use cx.cool on one CPU lane")
    if OUT.resolve() != OUT:
        raise ValueError("Redirected output path")
    folder = OUT/f"{args.cell}-{uuid4().hex}"
    folder.mkdir(exist_ok=False, parents=True)
    files = ("support.py", "protocol12.md", "coupled_frames.py", "shear.py")
    header = dict(batch="cxcloth12", cell=args.cell, revision=ledger.revision(), utc=now(),
                  source_sha256={name: digest((HERE/name).read_bytes()) for name in files})
    write_json(folder/"started.json", header)
    start, cpu = time.perf_counter(), time.process_time()
    result = read(args.cell)
    summary = dict(**header, **result, elapsed_s=time.perf_counter()-start, cpu_s=time.process_time()-cpu)
    write_json(folder/"summary.json", summary)
    print(folder.name, json.dumps(serial(summary), allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
