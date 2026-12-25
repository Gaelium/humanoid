"""Tiny jobs used by tests/test_simq.py and, for the GPU lane, by hand and by simq.load."""
import os
import signal
import subprocess
import sys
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


def eat(p):
    """Fills p["mib"] MiB, at most 1000, in steps of 20 and holds them for p["s"] seconds. "child": a grandchild does it instead, in a session
    of its own and after its parent has ended, which is the hardest one to find. "leave": and the job doesn't wait for it."""
    mib = min(p["mib"], 1000)
    if p.get("child"):
        inner = f"import time; held = [b'x' * 2**20 for _ in range({mib}) if not time.sleep(.002)]; time.sleep({p['s']})"
        subprocess.run([sys.executable, "-c", "import subprocess, sys; print('eater', subprocess.Popen([sys.executable, '-c', sys.argv[1]], "
                        "start_new_session=True).pid, flush=True)", inner], check=True)
        time.sleep(0 if p.get("leave") else p["s"])
    else:
        held = []
        for _ in range(mib // 20):
            held.append(b"x" * (20 * 2**20))
            time.sleep(.04)
        time.sleep(p["s"])
    return dict(p, pid=os.getpid(), adj=int(open("/proc/self/oom_score_adj").read()))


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
