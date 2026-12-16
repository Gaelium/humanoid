"""cxcloth02 static force and hanging shape checks on the cxcloth01 states."""
import argparse
import json
from pathlib import Path
import resource
import time

import numpy as np

from .audit import HERE, PAIRS, digest, metadata
from .material import samples
from .measure import CLAMP, discs, hang_difference
from .shell import Sheet, evaluate


def directional_check(sheet, xyz, fabric, stiffness, state, i):
    """Numerical derivative of total potential along the peak residual.

    Subtract at element level to avoid losing precision in the whole-sheet
    sum. Two centered differences remove the leading truncation error.
    """
    direction = state.gradient[i]
    norm = np.linalg.norm(direction)
    axis = direction/norm if norm else np.array([0., 0., 1.])

    def difference(step):
        h = np.zeros_like(xyz)
        h[i] = step * axis
        p = evaluate(sheet, xyz+h, fabric, stiffness)
        q = evaluate(sheet, xyz-h, fabric, stiffness)
        return sum(np.sum(a-b) for a, b in zip(p.terms, q.terms)) / (2*step)

    fd = (4*difference(1e-8) - difference(2e-8)) / 3
    return float(abs(fd-norm) / state.mass[i])


def describe(sheet, xyz, fabric, pitch):
    k0 = sheet.stiffness(fabric.fast, "fx")
    state = evaluate(sheet, xyz, fabric, k0)
    index = int(np.argmax(np.where(sheet.held, -1., state.residual)))
    error = directional_check(sheet, xyz, fabric, k0, state, index)
    residual = state.residual[~sheet.held]
    bend = float(state.bend_J.sum())

    def bend_ratio(b, mapping):
        theta = state.angle
        stiffness = sheet.stiffness(b, mapping)
        return float(.5 * theta @ (stiffness @ theta) / bend)

    # A regular hinge needs two equilateral triangles of the retained pitch.
    # Classify by length on all three sides of each incident triangle.
    edges = np.roll(sheet.tri, 1, axis=1)
    length = np.linalg.norm(sheet.uv[edges]-sheet.uv[sheet.tri], axis=2)
    regular = np.all(np.abs(length/(pitch*.001)-1.) < 1e-6, axis=1)
    irregular = ~regular[sheet.incident].all(axis=1)
    active = ~sheet.held[sheet.hinge].all(axis=1)
    return dict(
        id=f"cxcloth02-{fabric.code}-p{pitch:g}", fabric=fabric.code, pitch_mm=pitch,
        free_vertices=int((~sheet.held).sum()),
        max_residual_m_s2=float(residual.max()), p95_residual_m_s2=float(np.quantile(residual, .95)),
        peak_radius_mm=float(np.linalg.norm(sheet.uv[index])*1000),
        derivative_disagreement_m_s2=error, gradient_verified=error < .001,
        balanced=bool(error < .001 and residual.max() <= .05),
        peak_principal_strain=float(np.max(np.abs(state.strain))),
        energy_J=dict(zip(["stretch", "shear", "bend", "gravity"],
                          [float(a.sum()) for a in state.terms])),
        clamp_share=float(state.bend_J[sheet.line].sum()/bend),
        irregular_share=float(state.bend_J[irregular].sum()/bend),
        irregular_count_share=float(irregular[active].mean()),
        bend_ratio_cx_fast=bend_ratio(fabric.fast, "cx"),
        bend_ratio_tensor_fast=bend_ratio(fabric.fast, "tensor"),
        bend_ratio_tensor_kes=bend_ratio(fabric.kes, "tensor"),
    )


def hang_modes(a, b):
    """Two separate diagnostics on the same 31 x 41 material points."""
    original = hang_difference(a, b)["rms_mm"]
    reflected = b.reshape(31, 41, 3)[::-1].copy().reshape(-1, 3)
    reflected[:, 0] = .3 - reflected[:, 0]
    mirrored = hang_difference(a, reflected)["rms_mm"]
    ay, az = a[:, 1:].T
    by, bz = b[:, 1:].T
    theta = np.arctan2(by @ az - bz @ ay, by @ ay + bz @ az)
    c, s = np.cos(theta), np.sin(theta)
    rotated = np.column_stack([b[:, 0], c*by - s*bz, s*by + c*bz])
    swing = hang_difference(a, rotated)["rms_mm"]
    return dict(rms_mm=original, reflected_rms_mm=mirrored, swing_rms_mm=swing,
                swing_deg=float(np.degrees(theta)),
                halves_with_reflection=bool(mirrored < original*.5),
                halves_with_swing=bool(swing < original*.5))


def archived(folder, index):
    data = json.loads(index.read_text())["optional_states"]
    hashes = data["sha256"]

    def state(name):
        path = folder / (name + ".npy")
        if digest(path) != hashes[name]:
            raise ValueError(f"Input {name} differs from cxcloth01")
        return np.load(path, allow_pickle=False)

    samples_by_id = {f.code: f for f in samples()}
    results = []
    for pitch in (5, 2.5):
        uv, tri = discs(pitch*1e-3)
        sheet = Sheet.build(uv, tri, np.hypot(*uv.T) <= CLAMP+1e-9)
        for row in data["drape"]:
            if row["pitch_mm"] != pitch:
                continue
            code = row["fabric"]
            xyz = state(f"drape_{code}_ortho_p{pitch:g}_s0")
            results.append(describe(sheet, xyz, samples_by_id[code], pitch))
    hangs = {}
    for suffix, name in (("", "G2_hang"), ("_pinch100", "G2p_hang_pinched_100mm")):
        def read(label):
            angle, p, dt = label
            return state(f"hang_ipn_hex{angle}_p{p}_dt{dt}{suffix}")

        hangs[name] = {key: hang_modes(read(lhs), read(rhs)) for key, (lhs, rhs) in PAIRS.items()}
    return dict(drape=results, hang=hangs)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--states", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    start = time.perf_counter()
    index = HERE/"results/cxcloth01_local.json"
    data = metadata("cxcloth02")
    data.update(protocol_sha256=digest(HERE/"protocol02.md"), prior_index_sha256=digest(index),
                optional_states=archived(args.states, index),
                replay='python -m cxcloth.balance --states "$FX_CLOTH2_STATES" --out .local/cxcloth/cxcloth02.json')
    data.update(wall_s=time.perf_counter()-start, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x") as f:
        json.dump(data, f, allow_nan=False, indent=2)
        f.write("\n")
    print("Wrote", args.out)


if __name__ == "__main__":
    main()
