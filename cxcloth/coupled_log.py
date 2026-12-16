"""Append-only, path-independent journals for one measured coupled trajectory."""
from datetime import datetime, timezone
import json
import os
import tempfile

import numpy as np

from robot import home, shell_resume
from robot.ledger import canonical

from .coupled_setup import ACTIVATE, BLOCK, BEGIN, GRIP, LIFT, STEPS, MOVIE, SAMPLE, SUBSTEPS, serial
from .access import digest


def now():
    return datetime.now(timezone.utc).isoformat()


def link(path, put):
    """The final name is either absent or a flushed complete immutable file."""
    if path.exists() or path.is_symlink():
        raise FileExistsError(path)
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".partial-", delete=False) as tmp:
        put(tmp)
        tmp.flush()
        os.fsync(tmp.fileno())
    os.link(tmp.name, path)
    os.unlink(tmp.name)
    fd = os.open(path.parent, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def write_json(path, value):
    data = (json.dumps(serial(value), allow_nan=False, indent=2)+"\n").encode()
    link(path, lambda out: out.write(data))


def write_block(path, previous, info, arrays):
    if "meta" in arrays or "sha256" in arrays or "previous" in info:
        raise ValueError("Reserved block field")
    payload = dict(arrays, meta=canonical(dict(serial(info), previous=previous)))
    sha = shell_resume.signature(payload)
    link(path, lambda out: np.savez_compressed(out, **payload, sha256=sha))
    return sha


def read_block(path, previous, begin, end):
    """Intervals use an inclusive start and exclusive stop, in rigid ticks."""
    if path.is_symlink():
        raise ValueError("Unexpected redirection")
    raw, sha = shell_resume.unpack(path)
    info = json.loads(str(raw.pop("meta")))
    if (info.pop("previous") != previous or info["begin"] != begin or info["end"] != end
            or raw["journal"].shape != (end-begin, 2, 3, 3)
            or raw["journal"].dtype != np.float64 or not np.isfinite(raw["journal"]).all()
            or np.any(raw["journal"][:, :, 2, :2] < 0.) or np.any(raw["journal"][:, :, 2, 2])):
        raise ValueError("Inconsistent reaction block")
    return info, raw, sha


def boundary(start):
    """The original monitor updates at multiples of 20, including the checkpoint."""
    return min(STEPS, ((start+BLOCK-1)//BLOCK)*BLOCK+1)


def array(values, shape, dtype=float):
    return np.asarray(values, dtype=dtype).reshape((-1, *shape))


class Frames:
    """25 Hz actual geometry for later rendering, equal time intervals including approach."""
    def __init__(self, n, parts):
        self.n, self.parts = n, parts
        self.rigid, self.stats, self.cloth = [], [], []

    def observe(self, i, task, values):
        if i % MOVIE:
            return
        v = task.mon.v
        self.rigid.append(np.column_stack((v.geom_xpos, v.geom_xmat)))
        self.stats.append([values[k] for k in ("lift", "raised", "load", "tip", "other", "wrist_Nm")])
        if i >= ACTIVATE:
            self.cloth.append(task.x.astype("<f4"))

    def take(self, begin, end):
        lo = begin if begin > ACTIVATE else 0
        needed = len(range(((lo+MOVIE-1)//MOVIE)*MOVIE, end, MOVIE))
        active = len(range(((begin+MOVIE-1)//MOVIE)*MOVIE, end, MOVIE))
        if len(self.rigid) != needed or len(self.cloth) != active or len(self.stats) != needed:
            raise ValueError("Missing movie frames")
        data = dict(views=array(self.rigid, (self.parts, 12)), statistics=array(self.stats, (6,)),
                    articles=array(self.cloth, (self.n, 3), "<f4"))
        self.rigid, self.stats, self.cloth = [], [], []
        return data


class Progress:
    """Keep all complete restart states and recover only a verified contiguous prefix."""
    def __init__(self, folder, first, probe, n, parts):
        self.folder, self.sha = folder, first
        self.probe = probe
        self.frames = Frames(n, parts)
        self.first, self.blocks = ACTIVATE, 0
        self.history = np.zeros((STEPS-ACTIVATE, 2, 3, 3))
        self.meta, self.arrays = None, None
        self.margin, self.margin_tick = None, None
        self.row_mark = self.observed = 0
        # Only block-NNNN.npz is authoritative. Unlinked partial files are retained.
        for j, path in enumerate(sorted(folder.glob("block-*.npz"))):
            if path != folder/f"block-{j:04d}.npz" or boundary(self.first) == STEPS:
                raise ValueError("Noncontiguous checkpoint files")
            end = boundary(self.first)
            meta, raw, sha = read_block(path, self.sha, self.first, end)
            self.history[self.first-ACTIVATE:end-ACTIVATE] = raw.pop("journal")
            self.probe.rows.extend(meta["observations"])
            self.margin, self.margin_tick = meta["margin_mm"], meta["margin_tick"]
            self.observed = meta["observed"]
            self.meta, self.arrays, self.sha = meta, raw, sha
            self.first, self.blocks = end, self.blocks+1
        self.row_mark = len(self.probe.rows)
        expected = list(range(BEGIN, min(self.first, LIFT), SAMPLE))
        if [r["tick"] for r in self.probe.rows] != expected:
            raise ValueError("Material observer gap")
        self.rewind = self.first
        self.old_blocks = self.blocks

    def restore(self, tick, s, task):
        if (tick+1 != self.rewind or self.meta is None or self.arrays is None
                or home.state_hash(task.mon.v) != self.meta["rigid_sha256"]):
            raise ValueError("Rigid prefix replay differed")
        for key, target in shell_resume.buffers(s).items():
            target.assign(self.arrays[key])
        if int(s.clock.numpy()[0]) != (self.rewind-ACTIVATE)*SUBSTEPS:
            raise ValueError("Shell clock disagrees with the rigid prefix")
        shell_resume.restore_pickup(task, self.meta["task"], self.arrays)
        self.probe.start = self.arrays.get("probe_start")
        if (self.probe.start is None) != (self.row_mark == 0):
            raise ValueError("Missing baseline for the material observer")
        self.arrays = None

    def observe_margin(self, tick, gap):
        if not np.isfinite(gap):
            raise ValueError("Invalid coverage observation")
        self.observed += 1
        if self.margin is None or gap < self.margin:
            self.margin = gap
            self.margin_tick = tick

    def record(self, end, s, task, terminal=None):
        """Commit the last fully observed state at a sample or a private terminal tail."""
        begin = self.first
        if boundary(begin) != end or (terminal is not None) != (end == STEPS):
            raise ValueError("Unexpected restart boundary")
        info = dict(begin=begin, end=end, observations=self.probe.rows[self.row_mark:],
                    margin_mm=self.margin, margin_tick=self.margin_tick, observed=self.observed,
                    rigid_sha256=home.state_hash(task.mon.v))
        arrays = self.frames.take(begin, end)
        arrays.update(journal=self.history[begin-ACTIVATE:end-ACTIVATE])
        if terminal is None:
            info.update(task=shell_resume.pickup_state(task))
            for key, field in shell_resume.buffers(s).items():
                arrays[key] = field.numpy()
            if self.probe.start is not None:
                arrays["probe_start"] = self.probe.start
            for key in shell_resume.ARRAYS:
                value = getattr(task, key)
                if value is not None:
                    arrays["w_"+key] = value
            path = self.folder/f"block-{self.blocks:04d}.npz"
        else:
            path = self.folder/f"tail-{terminal}.npz"
        self.sha = write_block(path, self.sha, info, arrays)
        self.blocks += 1
        self.first = end
        self.row_mark = len(self.probe.rows)

    def summary(self):
        data = self.history[:self.first-ACTIVATE]
        return dict(begin=ACTIVATE, end=self.first, restored=self.rewind-ACTIVATE,
                    fresh=self.first-self.rewind, blocks=self.blocks, chain_sha256=self.sha,
                    reactions_sha256=digest(data.tobytes()), observed=self.observed,
                    margin_mm=self.margin, margin_tick=self.margin_tick)


def compare_history(history, archive):
    a = np.asarray(history)
    b = np.asarray(archive)
    if (a.ndim != 4 or b.ndim != 4 or a.shape[1:] != (2, 3, 3) or b.shape[1:] != a.shape[1:]
            or min(len(a), len(b)) == 0 or not np.isfinite(a).all() or not np.isfinite(b).all()):
        raise ValueError("Incomplete history comparison")
    n = min(len(a), len(b))
    delta = np.abs(a[:n]-b[:n])
    different = np.flatnonzero(np.any(delta, axis=(1, 2, 3)))
    return dict(ticks=n, exact=digest(a[:n].tobytes()) == digest(b[:n].tobytes()),
                first_changed=ACTIVATE+int(different[0]) if len(different) else None,
                max_wrench_delta=float(delta[:, :, :2].max()),
                max_normal_delta_N=float(delta[:, :, 2].max()))


def closing(history, task):
    """Measured 4 kHz reactions. Preserve the original 200 Hz acquisition criterion."""
    q = history[GRIP-ACTIVATE:LIFT-ACTIVATE]
    if q.shape != (LIFT-GRIP, 2, 3, 3) or len(task.acquisition) != 24:
        raise ValueError("Missing closure or pickup interval")
    normal, lower = q[:, :, 2, 0], q[:, :, 2, 1]
    both = normal.min(axis=1)
    np.testing.assert_array_equal(task.acquisition, both[-480::SAMPLE])
    pre = normal[:4978]
    band = dict(ticks=len(pre), dropouts=(pre <= 1.e-12).sum(axis=0).tolist(),
                ticks_above_mN=(pre > .001).sum(axis=0).tolist(), peak_N=pre.max(axis=0).tolist(),
                normal_mNs=(pre.sum(axis=0)*.25).tolist())
    return dict(preimpact=band, closure_ticks=len(q), peak_N=normal.max(axis=0).tolist(),
                ticks_above_mN=(normal > .001).sum(axis=0).tolist(),
                normal_mNs=(normal.sum(axis=0)*.25).tolist(), lower_peak_N=float(lower.max()),
                bilateral_50mN=int((both >= .05).sum()), acquisition_50mN=int((both[-480:] >= .05).sum()),
                bite=float(np.mean(np.asarray(task.acquisition) >= .05)),
                carry_eligible=bool(np.mean(np.asarray(task.acquisition) >= .05) >= .9))
