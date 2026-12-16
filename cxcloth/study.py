"""cxcloth03 independent static drape. One CPU process, fixed phase schedule."""
import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import resource
import subprocess
import time

import numpy as np

from .audit import HERE, digest, metadata
from .equilibrium import CXX, EIGEN, FLAGS, backend, solve
from .geometry import initial, lobes, overlaps, specimen
from .material import samples
from .measure import drape
from .shell import evaluate

MODELS = {
    "original": ("fx", "fast"), "corrected": ("cx", "fast"),
    "tensor": ("tensor", "fast"), "kes": ("tensor", "kes"),
}
PHASES = ("pilot", "primary", "boundary", "refine")
PARAMETERS = dict(tolerance=.005, limit=600, shift=4e4, max_step=.005)
SOURCE = ("audit.py", "material.py", "measure.py", "shell.py", "equilibrium.cpp",
          "equilibrium.py", "geometry.py", "study.py", "compare.py", "fabrics.csv", "protocol03.md")


@dataclass(frozen=True)
class Case:
    fabric: str
    model: str
    pitch_mm: float = 5.
    mesh: str = "reference"

    @property
    def key(self):
        return f"cxcloth03-{self.fabric}-{self.model}-{self.mesh}-p{self.pitch_mm:g}"


def schedule(phase):
    if phase not in PHASES:
        raise ValueError(phase)
    if phase in ("pilot", "primary"):
        return [Case(f.code, m) for f in samples() if (f.code == "F5") == (phase == "pilot")
                for m in MODELS]
    h, mesh = (5., "bands") if phase == "boundary" else (2.5, "reference")
    return [Case(code, m, h, mesh) for code in ("F1", "F5", "F8") for m in ("original", "kes")]


def registration(ref):
    """Allow further unrelated development while preserving the registered source."""
    commit = subprocess.check_output(["git", "rev-parse", "--verify", "--end-of-options",
                                      ref+"^{commit}"], text=True).strip()
    for name in SOURCE:
        frozen = subprocess.check_output(["git", "show", f"{commit}:cxcloth/{name}"])
        if frozen != (HERE/name).read_bytes():
            raise ValueError(f"{name} differs from the registered source")
    return commit


def analyze(sheet, fabric, k, result):
    """Score the last state independently of the native derivative routines."""
    r, x = result.trace, result.xyz
    state = evaluate(sheet, x, fabric, k)
    residual = float(state.residual[~sheet.held].max())
    held = np.array_equal(x[sheet.held], initial(sheet)[sheet.held])
    intersections = overlaps(x, sheet.tri)
    kd = float(drape(x, sheet.tri))
    error = kd - fabric.measured
    energy_delta = float(abs(r[-1, 0] - state.energy))
    acc_delta = float(abs(r[-1, 1] - residual))
    monotone = bool((np.diff(r[:, 0]) <= 1e-14).all())
    credible = bool(result.status == "stable" and held and monotone and intersections == 0
                    and residual <= .005001 and energy_delta < 1e-10 and acc_delta < 1e-5)
    return dict(
        measured=fabric.measured, predicted=kd, error=error,
        qualified=credible, within=bool(credible and abs(error) <= .05),
        fixed_vertices_unchanged=bool(held), monotone=monotone, overlaps=intersections,
        lobes=lobes(sheet, x), peak_strain=float(np.max(np.abs(state.strain))),
        max_residual_m_s2=residual, energy_J=state.energy, energy_disagreement_J=energy_delta,
        residual_disagreement_m_s2=acc_delta, largest_turn_rad=float(np.max(np.abs(state.angle))),
    )


def run(case, folder):
    start = time.perf_counter()
    fabric = next(f for f in samples() if f.code == case.fabric)
    sheet = specimen(case.pitch_mm*1e-3, case.mesh)
    x = initial(sheet)
    rule, source = MODELS[case.model]
    k = sheet.stiffness(getattr(fabric, source), rule)
    t0 = time.perf_counter()
    answer = solve(sheet, x, fabric, k, **PARAMETERS)
    end = time.perf_counter()
    hashes = {}
    for label, array in (("xyz", answer.xyz), ("trace", answer.trace)):
        path = folder/f"{case.key}-{label}.npy"
        with path.open("xb") as f:
            np.save(f, array, allow_pickle=False)
        hashes[label] = digest(path)
    r = answer.trace
    row = dict(id=case.key, **asdict(case), status=answer.status, hashes=hashes,
               vertices=len(x), free_vertices=int(np.count_nonzero(~sheet.held)),
               iterations=int(np.count_nonzero(r[:, 4])),
               factorizations=int(r[:, 6].sum()), halvings=int(r[:, 7].sum()),
               solve_s=end-t0, qualified=False, within=False)
    if len(r) and answer.status not in ("native_error", "invalid_state"):
        try:
            row.update(analyze(sheet, fabric, k, answer))
        except (ValueError, FloatingPointError) as exc:
            row.update(check_failure=type(exc).__name__)
    row.update(wall_s=time.perf_counter()-start,
               peak_process_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    return row


def write(path, data):
    with path.open("x") as f:
        json.dump(data, f, allow_nan=False, indent=2)
        f.write("\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--registered", required=True)
    ap.add_argument("--phase", choices=PHASES, required=True)
    ap.add_argument("--out", type=Path, default=HERE.parent/".local/cxcloth")
    args = ap.parse_args()
    start = time.perf_counter()
    commit = registration(args.registered)
    so = backend()
    batch = "cxcloth03_"+args.phase
    folder = args.out/batch
    folder.mkdir(parents=True, exist_ok=False)
    cases = schedule(args.phase)
    header = metadata("cxcloth03")
    header.update(
        phase=args.phase, registered=commit, protocol_sha256=digest(HERE/"protocol03.md"),
        compiler=subprocess.check_output([CXX, "--version"], text=True).splitlines()[0],
        eigen_header_sha256=digest(EIGEN/"Eigen/src/Core/util/Macros.h"),
        options=list(FLAGS), binary_sha256=digest(Path(so._name)),
        replay=f"python -m cxcloth.study --registered {commit} --phase {args.phase}",
        parameters=PARAMETERS, schedule=[c.key for c in cases],
    )
    write(folder/"manifest.json", header)
    rows = []
    for case in cases:
        row = run(case, folder)
        write(folder/(case.key+".json"), row)
        rows.append(row)
        print(case.key, row["status"], row["iterations"], row.get("predicted"),
              round(row["wall_s"], 3), flush=True)
        if row["status"] == "native_error":
            break
    header.update(rows=rows, wall_s=time.perf_counter()-start,
                  peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    write(args.out/(batch+".json"), header)


if __name__ == "__main__":
    main()
