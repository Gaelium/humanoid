"""Scoring-only contact telemetry and exact input identity for the mug experiment."""
from contextlib import contextmanager
from copy import deepcopy
from hashlib import sha256
import json
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np

from .tape import Tape


def encode(obj):
    """Canonical bytes for the complete command object, including array precision."""
    def serial(value):
        if isinstance(value, np.ndarray):
            return dict(dtype=value.dtype.str, shape=value.shape,
                        bytes_sha256=sha256(value.tobytes()).hexdigest())
        if isinstance(value, np.generic):
            return value.item()
        if isinstance(value, SimpleNamespace) or type(value).__module__ in ("fable.program", "fable.kin"):
            attrs = vars(value) if hasattr(value, "__dict__") else {k: getattr(value, k) for k in value.__slots__}
            return dict(type=type(value).__qualname__, attributes=attrs)
        raise TypeError(f"Unrecorded program attribute type {type(value)}")
    return json.dumps(obj, sort_keys=True, allow_nan=False, default=serial, separators=(",", ":")).encode()


def command(program, binding):
    """Require closed-loop hooks to be absent. No reuse across cases or exposures."""
    if getattr(program, "feedback", None) is not None:
        raise ValueError("Feedback is outside this ablation")
    return sha256(encode(dict(binding=binding, program=vars(program)))).hexdigest()


def trial(program, amount, seed):
    result = deepcopy(program)
    result.c = dict(result.c, mode="A", seed=seed)
    result.effort = amount
    return result


class Loads:
    """Sample the active article's per-pad normal loads at the inherited 200 Hz."""
    fps = 200
    levels = (9, 12, 18, 22)

    def __init__(self):
        self.tape = Tape()
        self.count = 0
        self.wrench = np.zeros(6)
        self.peak = self.support = self.torque = 0.
        self.at = None
        self.pad_max = {}
        self.over = {str(level): 0 for level in self.levels}

    def record(self, task, t, values, phase):
        if abs(t-self.count/self.fps) > .001:
            raise ValueError("Contact sampling discontinuity")
        if self.count % 10 == 0:
            self.tape.record(task, t, values, phase)
        self.count += 1
        forces = {}
        aliases = task.mon.pad_alias or {}
        for i, pair in enumerate(task.v.contact.geom):
            a, b = map(int, pair)
            a, b = aliases.get(a, a), aliases.get(b, b)
            if b in task.mon.pad:
                a, b = b, a
            if a in task.mon.pad and b in task.object:
                mj.mj_contactForce(task.m, task.v, i, self.wrench)
                forces[a] = forces.get(a, 0.) + max(0., float(self.wrench[0]))
        peak = max(forces.values(), default=0.)
        for g, force in forces.items():
            self.pad_max[g] = max(self.pad_max.get(g, 0.), force)
        if peak > self.peak:
            self.peak, self.at = peak, dict(t_s=t, phase=phase)
        self.support = max(self.support, float(values["load_N"]) - 9.81*float(task.d["dims"][3]))
        self.torque = max(self.torque, *(float(np.linalg.norm(v)) for v in task.mon.moments))
        for level in self.levels:
            self.over[str(level)] += int(peak > level)

    def finish(self, model, path, name):
        return dict(tape=self.tape.save(model, path, name), samples=self.count,
                    peak_pad_N=self.peak, peak_at=self.at, wrist_Nm=self.torque,
                    peak_support_excess_N=self.support,
                    pad_max_N={model.geom(g).name: force for g, force in self.pad_max.items()},
                    ms_above={key: n*1000./self.fps for key, n in self.over.items()})


def wrist_axes(row):
    """Retain the native per-step observer before sight reduces the output fields."""
    audit = row["metrics"]["wrist_audit"]
    fields = ("limit_Nm", "requested_Nm", "applied_Nm", "clipped_ms", "peak_s", "peak_phase")
    axes = {name: {k: axis[k] for k in fields} for name, axis in audit["axes"].items()}
    if len(axes) != 6 or audit["steps"] < 1:
        raise ValueError("Incomplete native wrist audit")
    return dict(axes=axes, dt_us=audit["dt_us"], steps=audit["steps"],
                requested_Nm=max(a["requested_Nm"] for a in axes.values()),
                applied_Nm=max(a["applied_Nm"] for a in axes.values()))


@contextmanager
def measure(execute, path, name):
    """Observe frozen runtime samples without changing the plan, controller or monitor."""
    original = execute.run
    result = {}

    def capture(*args, **kwargs):
        loads = Loads()
        task = original(*args, capture=loads, film=Loads.record, **kwargs)
        if task is None:
            raise ValueError("Incomplete physical execution")
        result.update(loads.finish(task.m, path, name))
        result["drive"] = wrist_axes(args[2] if len(args) >= 3 else kwargs["row"])
        return task

    with patch.object(execute, "run", capture):
        yield result
