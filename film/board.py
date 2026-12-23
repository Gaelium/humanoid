"""The right to draw on the GPU, under the owner's limits. The rules, their numbers and the reading of the board are those of simq/gpu.py and
cx/device.py; the lock is the one of the queue's GPU lane, so the lane and a drawing never run together.
"""
import contextlib
import os
import time

from simq import gpu, store

EVERY = .25             # s between looks at the board
BRIEF = 5.              # s of drawing beside a batch that must not be disturbed


class Hot(RuntimeError):
    pass


def quiet(names):
    """Batches of film/shots.json that must not be disturbed and have open jobs."""
    marks = ",".join("?" * len(names))
    rows = store.connect().execute(f"select distinct batch from jobs where batch in ({marks}) and status in ('queued','running')", list(names))
    return [z["batch"] for z in rows]


class Watch:
    def __init__(self, board, beside):
        self.board, self.beside, self.t0, self.last, self.held = board, beside, time.monotonic(), 0., 0.
        self.peak_c, self.least_free = 0, 10**6

    def look(self):
        """Between two frames. Raises at a limit; waits while the CPU package is hot."""
        from cx import device
        now = time.monotonic()
        if now - self.last < EVERY:
            return
        self.last = now
        if self.beside and now - self.t0 > BRIEF:
            raise Hot(f"{', '.join(self.beside)} is running: a drawing beside it ends after {BRIEF:.0f} s")
        r = self.board.read(os.getpid())
        self.peak_c, self.least_free = max(self.peak_c, r["temp"]), min(self.least_free, r["free"])
        try:
            device.guard(r)
        except RuntimeError as why:
            raise Hot(f"{why} ({r['temp']} C, {r['free']} MiB free)") from None
        if r["cpu"] >= store.machine().get("hold_c", 90):
            time.sleep(3.)
            self.held += 3.


@contextlib.contextmanager
def drawing(names=()):
    """Hold the GPU for one clip. -> Watch, whose look() is called for every frame"""
    os.environ.setdefault("MUJOCO_GL", "egl")
    beside = quiet(names) if names else []
    with gpu.alone():
        board = gpu.Board()
        try:
            why = gpu.ready(board.read(os.getpid()), 0)
            if why:
                raise Hot(f"Not now: {why}")
            yield Watch(board, beside)
        finally:
            board.close()
