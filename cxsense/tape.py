"""Capture continuous CPU simulation state for later local replay without rendering."""
from contextlib import contextmanager
from hashlib import sha256
from pathlib import Path
import tempfile
from unittest.mock import patch

import mujoco as mj
import numpy as np


class Tape:
    fps = 20

    def __init__(self):
        self.frames = []

    def record(self, task, t, values, phase):
        # Pure observation. No writes through the simulator's array views.
        v = task.v
        self.frames.append((float(t), phase, v.qpos.copy(), v.qvel.copy(), v.ctrl.copy(),
                            task.item.xpos.copy()))

    def save(self, model, directory, name):
        if not self.frames:
            return None
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        t, phase, qpos, qvel, ctrl, item = map(np.asarray, zip(*self.frames))
        if abs(t[0]) > 1.e-6 or not np.allclose(np.diff(t), 1./self.fps, atol=.001):
            raise ValueError("Interrupted or misaligned frame sequence")
        binary = np.empty(mj.mj_sizeModel(model), np.uint8)
        mj.mj_saveModel(model, None, binary)
        with tempfile.NamedTemporaryFile(dir=directory, prefix=name+"-", suffix=".npz", delete=False) as f:
            np.savez_compressed(f, model=binary, t=t, phase=phase, qpos=qpos,
                                qvel=qvel, ctrl=ctrl, item=item)
        path = Path(f.name)
        return dict(file=path.name, sha256=sha256(path.read_bytes()).hexdigest(),
                    frames=len(t), fps=self.fps, size_bytes=path.stat().st_size)


@contextmanager
def record(execute, directory, name):
    """Use the existing execution callback while preserving the frozen caller."""
    original = execute.run
    results = []

    def capture(*args, **kwargs):
        tape = Tape()
        task = original(*args, capture=tape, film=Tape.record, **kwargs)
        results.append(tape.save(task.m, directory, name) if task is not None else None)
        return task

    with patch.object(execute, "run", capture):
        yield results
