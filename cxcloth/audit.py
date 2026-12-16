"""cxcloth01 independent checks. Never writes to a reference directory."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import platform
import resource
import subprocess
import time
from datetime import datetime, timezone

import numpy as np
import scipy
from scipy.stats import spearmanr

from .material import cylinder, samples, weights
from .measure import CLAMP, discs, drape, hang_difference

FROZEN = "9824e719022a6a34198d291a9e92998af14a4aaa"
SUMMARY = "d37dc83736eaaea7d007d431d21cc4f711c3a82f084cec1a4341882cf776bff5"
HERE = Path(__file__).parent
PAIRS = {
    "pitch_5_vs_2p5": ((0, 5, 2), (0, 2.5, 2)),
    "pitch_10_vs_5": ((0, 10, 2), (0, 5, 2)),
    "dt_2_vs_1_at_2p5": ((0, 2.5, 2), (0, 2.5, 1)),
    "dt_2_vs_1_at_5": ((0, 5, 2), (0, 5, 1)),
    "hex0_vs_hex90_at_2p5": ((0, 2.5, 2), (90, 2.5, 2)),
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summary():
    data = subprocess.check_output(["git", "show", f"{FROZEN}:fable/evidence/fxcloth02.json"])
    if hashlib.sha256(data).hexdigest() != SUMMARY:
        raise ValueError("Frozen evidence digest mismatch")
    return json.loads(data)["gates"]


def wilson(k, n):
    z = 1.95996398454
    p = k / n
    center = k + z**2 / 2
    radius = z * math.sqrt(k * (1-p) + z**2 / 4)
    return [max(0., (center-radius)/(n+z**2)), min(1., (center+radius)/(n+z**2))]


def drape_stats(measured, predicted):
    actual = np.array(measured)
    estimate = np.array(predicted)
    if estimate.shape != actual.shape or not np.isfinite([actual, estimate]).all():
        raise ValueError("Every fabric requires one finite measurement and estimate")
    error = estimate - actual
    k, n = int((np.abs(error) <= 0.05).sum()), len(error)
    rho = float(spearmanr(actual, estimate).statistic)
    return {
        "within_0.05": k, "n": n, "wilson95": wilson(k, n),
        "mean_error": float(error.mean()), "mae": float(np.abs(error).mean()),
        "rank_correlation": rho, "passes": k * 3 >= 2 * n and rho > 0.8,
    }


def hinge_row(fabric, pitch_mm, mapping):
    rigidity = weights(fabric.fast, mapping)
    effective = np.array([cylinder(pitch_mm * 1e-3, 10., axis, rigidity)
                          for axis in [np.pi/2, 0.]])
    err = effective / fabric.fast - 1
    return dict(id=f"cxcloth01-{fabric.code}-{mapping}-p{pitch_mm:g}", mapping=mapping,
                fabric=fabric.code, pitch_mm=pitch_mm, rel_error=err.tolist(),
                passes=bool(np.max(np.abs(err)) < .01))


def portable(gates):
    fabrics = list(samples())
    cylinders = [hinge_row(f, p, m)
                 for f in fabrics for p in (5, 2.5, 1.25) for m in ("fx", "cx")]
    scores = {}
    drapes = gates["B_cusick_drape"]["models"]
    pairs = {}
    for pitch in (5, 2.5):
        models = drapes[f"ortho_{pitch}mm"]["rows"]
        rows = {r["fabric"]: r for r in models}
        dataset = [f for f in fabrics if pitch == 5 or f.code in ("F1", "F5", "F8")]
        if len(rows) != len(models) or set(rows) != {f.code for f in dataset}:
            raise ValueError("Missing or repeated drape comparison")
        for f in dataset:
            if rows[f.code]["measured"] != f.measured:
                raise ValueError(f"Published Kd differs for {f.code}")
            pairs.setdefault(f.code, []).append(rows[f.code]["predicted"])
        scores[str(pitch)] = drape_stats([f.measured for f in dataset],
                                         [rows[f.code]["predicted"] for f in dataset])
    shifts = {k: v[1] - v[0] for k, v in pairs.items() if len(v) == 2}
    hangs = {}
    for name in ("G2_hang", "G2p_hang_pinched_100mm"):
        group = gates[name]
        cmp = group["comparisons"]
        strain = max(r["peak_strain_run"] for r in group["runs"])
        mesh = cmp["pitch_5_vs_2p5"]["rms_mm"]
        clock = cmp["dt_2_vs_1_at_2p5"]["rms_mm"]
        hangs[name] = {
            "mesh_rms_mm": mesh, "clock_rms_mm": clock,
            "inherited_peak_strain": strain, "passes": max(mesh, clock) < 1 and strain < .02,
        }
    return dict(cylinders=cylinders, drape=scores, Kd_changes=shifts, hang=hangs)


def check_states(gates, folder):
    """Additional local state remeasurement, no imports from the other line."""
    hashes = {}

    def state(name):
        path = folder / (name + ".npy")
        hashes[name] = digest(path)
        return np.load(path, allow_pickle=False)

    results = []
    for pitch in (5, 2.5):
        uv, tri = discs(pitch * 1e-3)
        held = np.hypot(*uv.T) <= CLAMP + 1e-9
        for r in gates["B_cusick_drape"]["models"][f"ortho_{pitch}mm"]["rows"]:
            code = r["fabric"]
            xyz = state(f"drape_{code}_ortho_p{pitch}_s0")
            if xyz.shape != (len(uv), 3) or not np.isfinite(xyz).all():
                raise ValueError("Invalid geometry")
            if not np.allclose(xyz[held, :2], uv[held], atol=1e-10, rtol=0.):
                raise ValueError("Unmatched mesh ordering")
            kd = drape(xyz, tri)
            results.append(dict(id=f"cxcloth01-remeasure-{code}-p{pitch}", fabric=code,
                                pitch_mm=pitch, kd=kd, difference=kd-r["predicted"],
                                agrees=abs(kd-r["predicted"]) <= 0.002))
    hangs = {}
    for pinch, name in ((False, "G2_hang"), (True, "G2p_hang_pinched_100mm")):
        def read(label):
            angle, p, dt = label
            suffix = "_pinch100" if pinch else ""
            return state(f"hang_ipn_hex{angle}_p{p}_dt{dt}{suffix}")

        hangs[name] = {}
        for key, (lhs, rhs) in PAIRS.items():
            measurements = hang_difference(read(lhs), read(rhs))
            control = gates[name]["comparisons"][key]
            measurements["agrees"] = all(abs(measurements[k]-control[k]) <= .01
                                         for k in ("rms_mm", "max_mm"))
            hangs[name][key] = measurements
    return {"sha256": hashes, "drape": results, "hang": hangs}


def metadata(batch):
    return {
        "batch": batch, "utc": datetime.now(timezone.utc).isoformat(),
        "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        "python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
        "fable_revision": FROZEN, "fable_summary_sha256": SUMMARY,
        "protocol_sha256": digest(HERE/"protocol.md"), "fabrics_sha256": digest(HERE/"fabrics.csv"),
        "mode": "CPU numerical development", "workers": 1, "interventions": 0,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--states", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    start = time.perf_counter()
    data = metadata("cxcloth01")
    gates = summary()
    if args.states:
        data["optional_states"] = check_states(gates, args.states)
        data["replay"] = 'python -m cxcloth.audit --states "$FX_CLOTH2_STATES" --out .local/cxcloth/cxcloth01_local.json'
    else:
        data["portable"] = portable(gates)
        data["replay"] = 'python -m cxcloth.audit --out .local/cxcloth/cxcloth01.json'
    data.update(wall_s=time.perf_counter()-start, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x") as f:
        json.dump(data, f, allow_nan=False, indent=2)
        f.write("\n")
    print("Wrote", args.out)


if __name__ == "__main__":
    main()
