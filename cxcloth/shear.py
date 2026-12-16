"""cxcloth06. Passive checks on archived pile contact wrenches.

The primary observable is a lower bound on normal-weighted use of the
friction cone. It makes no assumption about pad shape or contact location.
The secondary axial moment diagnostic assumes a circular barrel.
"""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import time

import numpy as np

from .access import CHECKPOINT, HERE, digest
from .reaction import journal, public_row, save, CASES
from .transport import dot

# robot.coupling.rounded_sum rounds each component on a 2^-32 lattice.
HALF_BIN = 2.**-33


def envelope(force, top, other, mu, top_sites, other_sites, sensitivity=0.):
    """Instantaneous lower numerator and upper denominator, both in newtons.

    A positive normal-weighted lower bound survives cancellation among pads'
    local normals. Sum numerator and denominator separately across ticks.
    """
    force, top, other = map(np.asarray, (force, top, other))
    if (force.shape != top.shape+(3,) or top.shape != other.shape or mu <= 0.
            or top_sites < 1 or other_sites < 0 or not 0. <= sensitivity < 1.
            or not all(np.isfinite(a).all() for a in (force, top, other))
            or np.any(top < 0.) or np.any(other < 0.)):
        raise ValueError("Invalid normal or resultant data")
    k = np.hypot(1., mu)
    norm = np.linalg.norm(force, axis=-1)
    upper = (top+top_sites*HALF_BIN)*(1.+sensitivity)
    lower_article = (other+other_sites*HALF_BIN)*(1.+sensitivity)
    floor = ((1.-sensitivity)*norm-np.sqrt(3.)*(top_sites+other_sites)*HALF_BIN
             -k*lower_article)
    return np.maximum(0., floor-upper)/(k-1.), upper


def moment(force, torque, packet, offset):
    """Torque projected onto the barrel direction through its actual center."""
    return dot(torque-np.cross(offset, force), packet[..., 2, :])


def qualify(force, top, other, mu, counts, sensitivity):
    numerator, denominator = envelope(force, top, other, mu, *counts, sensitivity)
    estimate = float(numerator.sum()/denominator.sum())
    return dict(lower_fraction=estimate, inconsistent_ticks=int((numerator > denominator+1.e-12).sum()))


def diagnose(wrenches, packet, offset, radius, mu, counts, dt):
    if (wrenches.ndim != 4 or wrenches.shape[1:] != (2, 3, 3)
            or packet.shape != (len(wrenches), 2, 6, 3) or offset.shape != (len(wrenches), 2, 3)
            or not all(np.isfinite(a).all() for a in (wrenches, packet, offset))
            or radius <= 0. or dt <= 0.):
        raise ValueError("Bad paired wrench history")
    records = []
    for k, (label, sign) in enumerate((("inboard", 1.), ("outboard", -1.))):
        load = wrenches[:, k]
        top, other = load[:, 2, 0], load[:, 2, 1]
        if np.any(top < 0.) or np.any(other < 0.):
            raise ValueError("Negative normal sum")
        keep = (top > .001) & (other == 0.)
        record = dict(pad=label, active_ticks=int(keep.sum()), duration_ms=float(1000.*dt*keep.sum()),
                      total_top_Ns=float(dt*top.sum()), resolved_top_Ns=float(dt*top[keep].sum()),
                      lower_loaded_ticks=int((other > 0.).sum()), high_utilization=None)
        records.append(record)
        if not keep.any():
            continue
        force, torque = load[keep, 0], load[keep, 1]
        section = packet[keep, k]
        n = top[keep].sum()
        ratio = float(n/top.sum())
        nominal = qualify(force, top[keep], other[keep], mu, counts, 0.)
        adverse = qualify(force, top[keep], other[keep], mu, counts, .001)
        twist = moment(force, torque, section, offset[keep, k])
        resistance = sign*dot(force, section[:, 1])
        record.update(coverage=ratio, nominal=nominal, adverse=adverse,
                      closing_resistance_Ns=float(dt*resistance.sum()),
                      signed_axial_ratio=float(-sign*twist.sum()/((radius+.002)*mu*n)))
        if ratio >= .9 and record["duration_ms"] >= 20. and not adverse["inconsistent_ticks"]:
            record["high_utilization"] = bool(adverse["lower_fraction"] >= .9)
    return records


def read_case(folder, progress, case):
    row, sha = public_row(CASES["pilelift"][case])
    path = folder/f"cxcloth05_{case}"
    header = (path/f"cxcloth05_{case}.json").read_bytes()
    report = json.loads(header)
    raw = path/"positions.npz"
    meta, arrays, hashes = journal(progress, row)
    if (report["id"] != row["id"] or report["checkpoint"] != CHECKPOINT
            or report["status"] != "complete" or not report["replay"]["passed"]
            or report["journal"] != hashes or report["shard_sha256"] != sha
            or report["local_sha256"] != digest(raw.read_bytes())
            or report["replay"]["state_sha256"] != meta["rigid"]):
        raise ValueError("Require a verified, matching cxcloth05 replay")
    c, m = row["initial"], row["metrics"]
    dt, mu = c["dt"], c["face_mu"]
    counts = (4*m["vertices"][-1], 4*sum(m["vertices"][:-1]))
    with np.load(raw, allow_pickle=False) as r:
        ticks = r["ticks"]
        if not np.array_equal(ticks, np.arange(meta["steps"])+meta["activate"]):
            raise ValueError("Unmatched rigid and reaction ticks")
        start = round(10.02/dt)
        stop = round(report["replay"]["first_pad_s"]/dt)
        keep = (ticks >= start) & (ticks < stop)
        packet = r["packet"][keep]
        offset = r["centers"][keep]-r["origin"]-packet[:, :, 0]
    radius = report["analysis"]["radius_mm"]*.001
    values = diagnose(arrays["journal"][keep], packet, offset, radius, mu, counts, dt)
    for record in values:
        prev = report["analysis"]["touch_to_first_pad"][record["pad"]]
        if abs(record["total_top_Ns"]-prev["impulse_Ns"]) > 1.e-12:
            raise ValueError("Window mismatch")
    return dict(id=row["id"], replay_sha256=digest(header), revision=report["revision"],
                site_count_bounds=counts, mu=mu, window_s=[start*dt, stop*dt], pads=values)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--replays", type=Path, required=True)
    ap.add_argument("--progress", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if (os.environ.get("CUDA_VISIBLE_DEVICES") != "" or os.environ.get("MUJOCO_GL") != "disable"
            or len(os.sched_getaffinity(0)) != 1):
        raise RuntimeError("Require a single CPU, CUDA and renderer disabled")
    start = time.monotonic()
    args.out.mkdir(exist_ok=False, parents=True)
    out = dict(batch="cxcloth06", checkpoint=CHECKPOINT, utc=datetime.now(timezone.utc).isoformat(),
               revision=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
               source_sha256={k: digest((HERE/k).read_bytes()) for k in
                              ("shear.py", "transport.py", "access.py", "reaction.py", "protocol06.md")},
               python=platform.python_version(), numpy=np.__version__, cpu_workers=1, gpu=False)
    save(args.out/"started.json", out)
    out.update(cases=[read_case(args.replays, args.progress, case) for case in (0, 1)])
    out.update(wall_s=time.monotonic()-start, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    save(args.out/"cxcloth06.json", out)


if __name__ == "__main__":
    main()
