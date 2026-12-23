"""Tiny jobs used by tests/test_simq.py and, for the GPU lane, by hand and by simq.load."""
import os
import signal
import time

from . import parts


def echo(p):
    return dict(p, pid=os.getpid(), cwd=os.getcwd())


def nap(p):
    time.sleep(p["s"])
    return p


def boom(p):
    raise ValueError("boom")


def crash(p):
    """Keeps p["parts"] results and then goes down as after a fatal error in compiled code."""
    for i in range(p["parts"]):
        parts.keep(dict(i=i))
    print("ERROR: could not go on", flush=True)
    os.kill(os.getpid(), signal.SIGSEGV if p.get("hard") else signal.SIGTERM)
    time.sleep(9)


def burn(p):
    """GPU lane: keep the board busy for p["s"] seconds with p["mib"] MiB of floats. Checks the sums it computes."""
    import numpy as np
    import warp as wp
    wp.config.quiet = True
    wp.init()

    @wp.kernel
    def work(x: wp.array(dtype=float), n: int):
        i = wp.tid()
        y = float(i % 1000)
        for _ in range(n):
            y = 0.5 * y + 1.
        x[i] = y

    x = wp.zeros(p.get("mib", 256) * 2**18, dtype=float, device="cuda:0")
    t, n = time.time(), 0
    while time.time() - t < p["s"]:
        wp.launch(work, dim=len(x), inputs=[x, 200], device="cuda:0")
        wp.synchronize_device("cuda:0")
        n += 1
    return dict(p, launches=n, right=bool(np.all(np.abs(x.numpy() - 2.) < 1e-6)), cwd=os.getcwd(), home=os.environ["HOME"],
                cache=str(wp.config.kernel_cache_dir))
