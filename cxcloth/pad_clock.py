"""Replay only the saved pad reactions to check 200 Hz peak sensitivity.

The immutable task monitor uses absolute ticks 0 mod 20. Compute all
other phases and the 4 kHz envelope on the same two-way motion.
No alternate phase changes the task score.
"""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np

from . import pile_table

FIRST, END, HZ, STRIDE = 37_519, 71_720, 4000, 20
R2 = ("nodes2", "stagger2", "aim2", "deep2", "coarse2", "both2", "aligned2", "dense2")
R8 = ("nodes8", "stagger8", "aim8", "deep8", "both8")
ROOT = Path(__file__).resolve().parents[1]/".local"/"cxcloth"


def measure(forces, first=FIRST):
    """Normal forces on the top textile. Preserve simultaneous pad maxima at each tick."""
    if (forces.ndim != 2 or forces.shape[1] != 2 or len(forces) < STRIDE
            or not np.isfinite(forces).all() or np.min(forces) < 0.):
        raise ValueError("Invalid pad forces")
    load = forces.max(axis=1)
    phases = [float(load[(k-first) % STRIDE::STRIDE].max()) for k in range(STRIDE)]
    i = int(load.argmax())
    peak = float(load[i])
    return dict(sample_N=phases[0], minimum_phase_N=min(phases), peak_N=peak,
                missed_pct=100.*(1.-phases[0]/peak) if peak else 0.,
                tick=first+i, phase=(first+i) % STRIDE, pad=int(forces[i].argmax()),
                phase_hits_95=sum(p >= .95*peak for p in phases) if peak else 0,
                ms_mean_peak_N=float(max(np.convolve(x, np.full(4, .25), "valid").max() for x in forces.T)),
                pad0_Ns=float(forces[:, 0].sum()/HZ), pad1_Ns=float(forces[:, 1].sum()/HZ))


def inspect(cell):
    if cell not in R2+R8:
        raise ValueError("Unregistered pickup")
    row, _ = pile_table.read(cell)
    name = row["batch"]
    folder = ROOT/name/cell
    if folder.resolve() != folder:
        raise ValueError("Redirected history")
    data = (folder/"full.json").read_bytes()
    r = json.loads(data)
    if sha256(data).hexdigest() != row["full_sha256"]:
        raise ValueError("Changed full result")
    blocks = []
    for i in range(172):
        filename = f"block-{i:04d}.npz" if i != 171 else "tail-"+r["run"]+".npz"
        path = folder/filename
        if path.parent != folder or path.resolve() != path:
            raise ValueError("Redirected block")
        with np.load(path, allow_pickle=False) as record:
            blocks.append(record["journal"])
    q = np.concatenate(blocks, axis=0).astype(np.float64, copy=False)
    digest = sha256(q.tobytes()).hexdigest()
    if (q.shape != (END-FIRST, 2, 3, 3) or digest != r["progress"]["reactions_sha256"]
            or np.max(q[:, :, 2, 1]) != row["maximum_lower_N"]):
        raise ValueError("Mismatched reaction history")
    values = measure(q[:, :, 2, 0])
    if values["sample_N"] != row["peak_contact_N"]:
        raise ValueError("Task monitor and sampled forces disagree")
    return dict(cell=cell, outcome=row["outcome"], **values, reactions_sha256=digest)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("end", choices=("r2", "r8"))
    cells = R2 if cli.parse_args().end == "r2" else R8
    rows = [inspect(cell) for cell in cells]
    writer = csv.DictWriter(sys.stdout, fieldnames=tuple(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)


if __name__ == "__main__":
    main()
