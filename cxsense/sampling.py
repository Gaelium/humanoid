"""Offline analysis of the frozen 4 kHz plate observer. No simulator access."""
from pathlib import Path

import numpy as np

from . import reactions, study

HZ = (50, 100, 200, 250, 500, 1000, 2000, 4000)
DT = reactions.DT
START = round(.30/DT)


def widths(signal, threshold):
    """Total and longest time above threshold, plus number of distinct intervals."""
    edges = np.diff(np.r_[0, (signal > threshold).astype(np.int8), 0])
    durations = np.flatnonzero(edges < 0)-np.flatnonzero(edges > 0)
    return dict(total_ms=float(durations.sum()*DT*1000.), longest_ms=float(durations.max(initial=0)*DT*1000.),
                intervals=len(durations))


def half_width(signal):
    """Contiguous half-height interval around the earliest global maximum."""
    idx = int(signal.argmax())
    threshold = signal[idx]*.5
    if threshold <= 0.:
        return None
    before, = np.nonzero(signal[:idx] < threshold)
    after, = np.nonzero(signal[idx:] < threshold)
    left = before[-1]+1 if before.size else 0
    right = after[0]+idx if after.size else len(signal)
    return float((right-left)*DT*1000.)


def phases(signal, stride, first):
    """Peak per sampling phase, indexed by original integrator tick modulo stride."""
    if stride < 1 or len(signal) < stride:
        raise ValueError("No complete sample period")
    n = len(signal)//stride*stride
    best = signal[:n].reshape(-1, stride).max(axis=0)
    tail = len(signal)-n
    best[:tail] = np.maximum(best[:tail], signal[n:])
    return np.roll(best, first % stride)


def describe(peaks, full):
    return dict(min_N=float(peaks.min()), median_N=float(np.median(peaks)), max_N=float(peaks.max()),
                over10=int((peaks > 10.).sum()), within90=int((peaks >= .90*full).sum()) if full > 0 else None)


def observe_rates(load, weight, native=None):
    """Continuous force averaging precedes clipping. Keep the absolute sample clock."""
    if len(load) <= START or not np.isfinite(load).all():
        raise ValueError("Invalid force signal")
    load = load[START:]
    excess = np.maximum(load-weight, 0.)
    maximum = float(excess.max())
    out = {}
    for rate in HZ:
        stride = round(1./(DT*rate))
        if abs(stride*DT*rate-1.) > 1.e-9 or len(load) < 2*stride:
            raise ValueError("Unsupported resampling")
        direct = phases(excess, stride, START)
        if rate == 200 and native is not None and not np.array_equal(direct, native):
            raise ValueError("The frozen all-phase measurement differs")
        averaged = np.convolve(load, np.ones(stride)/stride, mode="valid")
        mean = phases(np.maximum(averaged-weight, 0.), stride, START+stride-1)
        out[str(rate)] = dict(phases=stride, direct=describe(direct, maximum), mean=describe(mean, maximum))
    return out


def analyze(values, mass, readings):
    if (values.shape != (readings["steps"], len(reactions.COLUMNS)) or
            not np.isfinite(values).all() or not mass > 0.):
        raise ValueError("Missing observer channels")
    i0, take, release = [round(readings[key]/DT) for key in ("close_s", "take_s", "release_s")]
    if not START <= i0 < take < release < len(values):
        raise ValueError("Invalid grip timing")
    load = values[:, 0]
    excess = np.maximum(load-9.81*mass, 0.)
    excess[:START] = 0.
    peak = int(excess.argmax())
    if readings["high"]["peak_N"] != float(excess[peak]):
        raise ValueError("Archived support peak differs")
    pads, apertures = values[:, 1:5], values[:, 9:11]*1000.
    rates = observe_rates(load, 9.81*mass, [v["peak_N"] for v in readings["phase_offsets"]])

    def onset(mask):
        ticks = np.flatnonzero(mask[i0:release])
        return int(ticks[0])+i0 if len(ticks) else None

    def event(mask):
        first = onset(mask)
        if first is None:
            return None
        return round((first-i0)*DT*1000., 6)

    paired = (pads > 0.).reshape(-1, 2, 2).all(axis=2)
    four = onset(paired.all(axis=1))
    support = dict(peak_N=float(excess[peak]), half_width_ms=half_width(excess),
                   over10=widths(excess, 10.), gap_a_mm=float(apertures[peak, 0]),
                   gap_b_mm=float(apertures[peak, 1]), paired_a_ms=event(paired[:, 0]),
                   paired_b_ms=event(paired[:, 1]),
                   lead_ms=None if four is None else round((take-four)*DT*1000., 6))
    result = {}
    for i, pad in enumerate(reactions.PAD):
        force = pads[:, i]
        j = int(force.argmax())
        h = i//2
        first = onset(force > 0.)
        result[pad] = dict(peak_N=float(force[j]), peak_s=j*DT,
                           at_first_mm=None if first is None else float(apertures[first, h]),
                           first_ms=event(force > 0.), at_peak_mm=float(apertures[j, h]),
                           over12_ms=widths(force, 12.)["total_ms"])
    return dict(support=support, pads=result, rates=rates)


def extract(directory, row):
    q = row["readings"]
    filename = q["trace"]["file"]
    if Path(filename).name != filename or not filename.endswith(".npz"):
        raise ValueError("Invalid observer file")
    path = directory/"signals"/filename
    if path.is_symlink() or study.digest(path.read_bytes()) != q["trace"]["sha256"]:
        raise ValueError("Modified observer file")
    with np.load(path, allow_pickle=False) as data:
        if tuple(data["columns"]) != reactions.COLUMNS or float(data["dt"]) != DT:
            raise ValueError("Observer version mismatch")
        return analyze(data["values"], float(data["mass_kg"]), q)
