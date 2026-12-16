"""Use one CUDA parent with the pinned host planner in a nested process."""
import argparse
import json
import os
import subprocess
from time import perf_counter, process_time

import numpy as np

from .reference import ROOT
from .reach_pipe import Padded, channel, serve


def launch(mode):
    if os.environ.get("CX_GPU_GUARDED") != "1" or len(os.sched_getaffinity(0)) != 1:
        raise RuntimeError("Require cx.device")
    start, cpu = perf_counter(), process_time()
    from .ik_warp import Screen
    engine = Padded(Screen)
    dummy = np.zeros((2, 17))
    dummy[:, 0] = [1., -1.]
    dummy[:, 1] = .365
    dummy[:, 5:11] = -2.
    dummy[:, 11:] = 2.
    engine(dummy, np.zeros((2, 7)))
    print("Reach startup", json.dumps(dict(wall_s=perf_counter()-start, cpu_s=process_time()-cpu,
                                         **engine.screen.info)), flush=True)
    native = ROOT/".venv/bin/python"
    if not native.is_file():
        raise RuntimeError("Missing native interpreter")
    env = dict(os.environ, CUDA_VISIBLE_DEVICES="", MUJOCO_GL="disable",
               LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="1", CX_REACH_NATIVE="1")
    env.pop("CX_GPU_GUARDED", None)
    env.pop("PYOPENGL_PLATFORM", None)
    conn, peer = channel()
    with conn, peer:
        command = [str(native), "-u", "-B", "-s", "-m", "cx.reach_bench", mode, *map(str, peer.fds)]
        child = subprocess.Popen(command, cwd=ROOT, env=env, pass_fds=peer.fds)
        peer.close()
        try:
            packets = serve(conn, engine)
            if child.wait(timeout=25.) != 0:
                raise RuntimeError("Native planner failed")
            print("Complete reach packets", packets, flush=True)
        finally:
            if child.poll() is None:
                child.kill()
                child.wait(timeout=8.)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=("smoke", "run", "resume"))
    launch(p.parse_args().mode)
