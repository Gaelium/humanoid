"""Scoring-only integration grid diagnostics. One deterministic public plate request."""
import numpy as np

from .step_clock import GRIDS_NS, T0_MS
from .reactions import PAD

MODES = ("native", "slow9")
METHODS = ("feedback", "forced")


def observations(readings, mass, grid, start_ms=T0_MS):
    """Five raw normal forces on [start, 15.20). Use solver time stamps, never display times."""
    offset = grid.index(start_ms)
    if (start_ms not in (0, T0_MS) or readings.shape != (grid.end-offset, 5)
            or not np.isfinite(readings).all() or (readings < 0.).any()
            or not np.isfinite(mass) or mass <= 0.):
        raise ValueError("Incomplete or invalid force samples")
    x = np.maximum(readings[:, 0] - mass*9.81, 0.)
    # Retain startup information separately. Match the existing 300 ms exclusion.
    startup = max(0, grid.index(300)-offset)
    initial = float(x[:startup].max(initial=0.)) if startup else None
    x[:startup] = 0.
    index = int(np.argmax(x))
    above = x > 10.
    edges = np.flatnonzero(np.diff(above.astype(np.int8), prepend=0, append=0))
    widths = edges[1::2]-edges[::2]
    phases = x.reshape(-1, grid.stride)
    maxima = phases.max(axis=0)
    pads = readings[:, 1:]
    both = np.flatnonzero((pads > 0.).all(axis=1))
    first = int(both[0])+offset if len(both) else None
    window = grid.index(1)
    # Sliding, not disjoint, milliseconds. Correct for wrap by using a valid convolution.
    average = np.convolve(x, np.full(window, 1./window), mode="valid")
    return dict(steps=len(x), start_ms=start_ms, dt_us=grid.ns/1000.,
                initial_excess_N=initial, initial_pads_N=float(pads[:startup].max(initial=0.)) if startup else None,
                peak_N=float(x[index]), peak_s=(offset+index)*grid.dt, peak_offset=index % grid.stride,
                above_weight_Ns=float(x.sum()*grid.dt),
                above10_Ns=float(np.maximum(x-10., 0.).sum()*grid.dt),
                over_ms=float(above.sum()*grid.dt*1000.), longest_ms=float(widths.max(initial=0)*grid.dt*1000.),
                excursions=len(widths), rolling_ms_peak_N=float(average.max()),
                inherited_N=float(maxima[0]), phases_over=int((maxima > 10.).sum()),
                phase_N=maxima.tolist(), phase_ticks_over=(phases > 10.).sum(axis=0).tolist(),
                pad_N=dict(zip(PAD, pads.max(axis=0).tolist())),
                all_pads_s=first*grid.dt if first is not None else None,
                remaining_ms=(grid.end-first)*grid.dt*1000. if first is not None else None)


def delta(coarse, fine):
    if fine == 0.:
        return 0. if coarse == 0. else None
    return abs(coarse/fine-1.)


def decide(rows):
    """Apply the declared gates on like-for-like grip windows only."""
    index = {(r["profile"], r["method"], r["ns"]): r for r in rows}
    expected = {(mode, method, ns) for mode in MODES for method in METHODS for ns in GRIDS_NS}
    if len(rows) != len(expected) or set(index) != expected:
        raise ValueError("Incomplete or repeated conditions")
    rates = {}
    for mode in MODES:
        sides = []
        result = {}
        if not index[mode, "forced", GRIDS_NS[0]]["reference_exact"]:
            raise ValueError("The native input replay diverged")
        for method in METHODS:
            chain = [index[mode, method, ns] for ns in GRIDS_NS]
            data = [r["grip"] for r in chain]
            sides.extend(m["peak_N"] > 10. for m in data)
            if any(any(r["warnings"]) for r in chain):
                raise ValueError("Numerical warning during integration")
            a, b = data[-2:]
            peak, area = (delta(a[k], b[k]) for k in ("peak_N", "above_weight_Ns"))
            ok = peak is not None and area is not None and peak <= .05 and area <= .10
            if method == "feedback":
                ok = ok and all(r["acquired_ms"] >= 108.-1.e-3 for r in chain)
            result[method] = dict(peak_relative=peak, integral_relative=area, within_tolerance=ok)
        result["threshold_agrees"] = len(set(sides)) == 1
        result["consistent"] = result["threshold_agrees"] and all(result[m]["within_tolerance"] for m in METHODS)
        rates[mode] = result
    return dict(consistent=all(r["consistent"] for r in rates.values()), by_speed=rates)
