"""Local 4 kHz scoring-only observations and 200 Hz phase sensitivity."""
from contextlib import contextmanager
from hashlib import sha256
from pathlib import Path
import tempfile
from unittest.mock import patch

import mujoco as mj
import numpy as np

from robot.rack import RADIUS

from .closure import NATIVE, RATES, Scheduled, WINDOW
from .tape import Tape

DT = .00025
STRIDE = 20
PAD = ("al", "ar", "bl", "br")
# Signals use float64 and pre-integration time, matching the inherited force audit.
COLUMNS = ("support_N", *(f"{k}_pad_N" for k in PAD),
           *(f"{q}_{arm}" for q in ("closing_N", "slew_m_s", "gap_m", "demand_m", "spring_N", "shaft_m", "drive_N")
             for arm in "ab"))


def validate_local(directory, row):
    """Check archived bytes, sample clock and actuator/force channels before reporting."""
    expected = row["readings"]
    for key, subdir in (("trace", "signals"), ("tape", "tapes")):
        record = expected[key]
        filename = Path(record["file"])
        if filename != Path(filename.name) or filename.suffix != ".npz":
            raise ValueError("Unexpected artifact location")
        path = directory/subdir/filename
        if (path.is_symlink() or path.stat().st_size != record["size_bytes"] or
                sha256(path.read_bytes()).hexdigest() != record["sha256"]):
            raise ValueError("Changed trial artifact")
        with np.load(path, allow_pickle=False) as data:
            if key == "tape":
                t = data["t"]
                if (len(t) != record["frames"] or len(t) != int(np.ceil(row["duration"]*20.-1.e-8))
                        or not np.allclose(t, np.arange(len(t))*.05, rtol=0., atol=1.e-8)):
                    raise ValueError("Tape clock mismatch")
                continue
            if float(data["dt"]) != DT or tuple(data["columns"]) != COLUMNS:
                raise ValueError("Trace format mismatch")
            signals = data["values"]
            result = analyze(signals, float(data["mass_kg"]))
            for k, v in result.items():
                if k == "phase_offsets":
                    if len(expected[k]) != STRIDE or any(
                            expected[k][i][field] != x for i, p in enumerate(v) for field, x in p.items()):
                        raise ValueError("Resampling mismatch")
                elif k == "high":
                    if any(expected[k][field] != x for field, x in v.items()):
                        raise ValueError("Peak observation mismatch")
                elif expected[k] != v:
                    raise ValueError("Reconstructed trace differs")
            if not np.allclose(signals[::STRIDE, 7:9].repeat(STRIDE, axis=0), signals[:, 7:9]):
                raise ValueError("Slew changed between command ticks")
            active = signals[:, 5:7] > 0.
            if np.any(signals[:, 7:9][~active] != NATIVE):
                raise ValueError("Modified aperture control")
            for j, tag in enumerate("ab"):
                command = active[::STRIDE, j]
                ticks = np.flatnonzero(command)
                if len(ticks) < WINDOW or np.any(np.diff(ticks) != 1):
                    raise ValueError("Noncontiguous grip intent")
                first = int(ticks[0])
                rate = np.full(len(command), NATIVE)
                rate[first:first+WINDOW] = RATES[row["profile"]]
                if tag in expected["trigger"]:
                    transition = expected["trigger"][tag]
                    if (row["profile"] != "staged" or not 0 <= transition["tick"] < WINDOW or
                            abs(transition["time_s"]-.005*(first+transition["tick"])) > 1.e-8):
                        raise ValueError("Invalid sensor trigger")
                    rate[first+transition["tick"]:first+WINDOW] = .0045
                if not np.array_equal(rate, signals[::STRIDE, 7+j]):
                    raise ValueError("Rate assignment differs from protocol")
                if not np.array_equal(-signals[active[:, j], 5+j], signals[active[:, j], 17+j]):
                    raise ValueError("Unexpected drive override")


def peak(series, offset=0, stride=1):
    i = int(np.argmax(series))
    return dict(peak_N=float(series[i]), t_peak=(offset+i*stride)*DT,
                over_ms=float(np.count_nonzero(series > 10.)*stride*DT*1000.))


def analyze(values, mass):
    if (values.ndim != 2 or values.shape[1] != len(COLUMNS)
            or not np.isfinite(values).all() or np.any(values[:, :5] < 0.)):
        raise ValueError("Malformed load trace")
    excess = np.maximum(values[:, 0] - 9.81*mass, 0.)
    excess[:round(.30/DT)] = 0.
    phases = [peak(excess[i::STRIDE], i, STRIDE) for i in range(STRIDE)]
    high = peak(excess)
    worst = int(np.argmax(excess))
    high["at_peak"] = dict(zip(COLUMNS, values[worst].tolist()))
    high["above10_Ns"] = float(np.maximum(excess-10., 0.).sum()*DT)
    high["phases_over"] = sum(p["peak_N"] > 10. for p in phases)
    pads = values[:, 1:5]
    both = np.flatnonzero((pads > 0.).all(axis=1))
    close = np.flatnonzero((values[:, 5:7] > 0.).any(axis=1))
    if not len(close):
        raise ValueError("No finite closing command recorded")
    first = int(close[0])
    return dict(steps=len(values), high=high, phase_offsets=phases,
                prefix_sha256=sha256(values[:first].astype("<f8").tobytes()).hexdigest(),
                close_s=first*DT, all_pads_s=int(both[0])*DT if len(both) else None,
                closing_max_N=float(values[:, 5:7].max()), pad_max_N=float(pads.max()),
                pad_peak_at_s=int(np.argmax(pads.max(axis=1)))*DT,
                pad_N=dict(zip(PAD, pads.max(axis=0).tolist())),
                spring_max_N=float(np.abs(values[:, 13:15]).max()))


class Trace:
    fps = 200

    def __init__(self, mode, diameter):
        self.mode, self.diameter = mode, diameter
        self.tape = Tape()
        self.steps = self.samples = 0
        self.wrench = np.empty(6)

    def attach(self, task):
        self.task = task
        self.signals = np.zeros((round(task.plan.duration/DT), len(COLUMNS)))
        mon = task.mon
        if mon.b.dt != DT or mon.b.d.rate != self.fps:
            raise ValueError("Expected 4 kHz simulation and 200 Hz outer loop")
        self.pad = {task.m.geom(name+"pad").id: i for i, name in enumerate(PAD, 1)}
        if set(self.pad) != mon.pad:
            raise ValueError("Unexpected pad mapping")
        self.alias = mon.pad_alias or {}
        original = mon.center_recorder

        def attach_recorder(metrics):
            recorder = original(metrics)
            self.guide = recorder
            self.readers = [recorder.audit.tags[tag] for tag in "ab"]
            self.schedule = Scheduled(self.mode, self.diameter, self.readers)
            return self
        mon.center_recorder = attach_recorder
        return task

    def before(self):
        i = self.steps
        if i % STRIDE == 0:
            servo = self.task.mon.servo
            sensor = servo.sensor
            self.schedule.tick(i//STRIDE, servo.regulator.force, sensor.gap(),
                               (sensor.contacts("a"), sensor.contacts("b")))
        self.guide.before()
        row = self.signals[i]
        for j, r in enumerate(self.readers):
            row[5+j] = self.schedule.command[j]
            row[7+j] = r.loop.s.speed
            row[9+j] = r.q[0]+r.p[0]
            row[11+j] = r.loop.demand
            row[13+j] = r.force
            row[15+j] = RADIUS*r.theta[0]
            row[17+j] = .5*(r.a[0]+r.c[0])

    def observe(self, t):
        self.guide.observe(t)
        if abs(t-DT*self.steps) > 1.e-9:
            raise ValueError("Missed solver step")
        row = self.signals[self.steps]
        task = self.task
        for j, (a, b) in enumerate(task.v.contact.geom):
            if a not in task.object:
                if b not in task.object:
                    continue
                a, b = b, a
            b = self.alias.get(b, b)
            column = 0 if b in task.support else self.pad.get(b)
            if column is not None:
                mj.mj_contactForce(task.m, task.v, j, self.wrench)
                row[column] += max(0., self.wrench[0])
        self.steps += 1

    def record(self, task, t, values, phase):
        i = self.samples*STRIDE
        if self.steps != i+1 or abs(self.signals[i, 0]-values["load_N"]) > 1.e-9:
            raise ValueError("200 Hz monitor discrepancy")
        if self.samples % 10 == 0:
            self.tape.record(task, t, values, phase)
        self.samples += 1

    def finish(self, folder, name):
        if self.steps != len(self.signals) or self.steps != self.samples*STRIDE:
            raise ValueError("Discontinuous coverage")
        task = self.task
        result = analyze(self.signals, task.d["dims"][3])
        for key in ("peak_N", "t_peak", "over_ms"):
            if key == "t_peak" and task.audit[key] is None and result["phase_offsets"][0]["peak_N"] == 0.:
                continue
            if abs(result["phase_offsets"][0][key] - task.audit[key]) > 1.e-8:
                raise ValueError("Native support audit mismatch")
        for p in [result["high"], *result["phase_offsets"]]:
            p["phase"] = task.plan.phase(round(p["t_peak"], 7))
        result.update(trigger=self.schedule.changes, grip_s=float(task.grip),
                      take_s=float(task.take), release_s=float(task.release),
                      tape=self.tape.save(task.m, folder/"tapes", name))
        target = folder/"signals"
        target.mkdir(exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=target, prefix=name+"-", suffix=".npz", delete=False) as f:
            np.savez_compressed(f, dt=DT, columns=COLUMNS, values=self.signals,
                                mass_kg=task.d["dims"][3])
        path = Path(f.name)
        result["trace"] = dict(file=path.name, sha256=sha256(path.read_bytes()).hexdigest(),
                               size_bytes=path.stat().st_size)
        return result


@contextmanager
def instrument(execute, directory, name, mode, diameter):
    """Install callbacks on this worker's Task instance during a single frozen execution."""
    original = execute.run
    factory = execute.Task
    trace = Trace(mode, diameter)
    result = {}

    def attach(*args, **kwargs):
        return trace.attach(factory(*args, **kwargs))

    def capture(*args, **kwargs):
        task = original(*args, capture=trace, film=Trace.record, **kwargs)
        if task is None:
            raise ValueError("Solver did not complete the attempt")
        result.update(trace.finish(directory, name))
        return task

    with patch.object(execute, "Task", attach), patch.object(execute, "run", capture):
        yield result
