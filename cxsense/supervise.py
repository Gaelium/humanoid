"""Run exactly one registered sensor experiment under the shared CPU temperature policy."""
import argparse
import os
import signal
import subprocess
import sys
from uuid import uuid4

from cx import thermal

STUDIES = {"cxmug01": "cxsense.ablate", "cxangle01": "cxsense.angles"}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("batch", choices=STUDIES)
    ap.add_argument("--resume", action="store_true")
    args = ap.parse_args()
    paths = thermal.sensors()
    if thermal.read(paths) > thermal.COOLED:
        raise SystemExit("Allow the processor to cool before a simulation")
    folder = thermal.ROOT/".local/cxsense/thermals"
    folder.mkdir(exist_ok=True, parents=True)
    path = folder/(args.batch+"-"+uuid4().hex+".csv")
    command = [sys.executable, "-B", "-s", "-m", STUDIES[args.batch], "resume" if args.resume else "run"]
    env = dict(os.environ, CUDA_VISIBLE_DEVICES="", OPENBLAS_NUM_THREADS="1",
               OMP_NUM_THREADS="1", MKL_NUM_THREADS="1", NUMEXPR_NUM_THREADS="1")
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    print(f"CPU temperature log {path.name}", flush=True)
    with path.open("x", newline="") as out:
        child = subprocess.Popen(command, cwd=thermal.ROOT, env=env, start_new_session=True)
        raise SystemExit(thermal.supervise(child, paths, out))


if __name__ == "__main__":
    main()
