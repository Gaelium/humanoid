"""Worker process of simq: runs jobs of ONE exported commit, one JSON line in, one JSON line out.

Started by the queue with the exported commit as working directory, so ``import robot`` and
``import fable`` resolve to that commit and never to a working tree. Anything a job prints
goes to the worker log; results travel on a private pipe.
"""
import contextlib
import importlib
import json
import os
import sys
import time
import traceback


def main():
    out = os.fdopen(int(sys.argv[1]), "w", buffering=1)
    sys.path[0] = os.getcwd()
    os.dup2(2, 1)
    for line in sys.stdin:
        job = json.loads(line)
        t = time.perf_counter()
        try:
            os.environ["SIMQ_OUT"] = job["out"]
            os.makedirs(job["out"], exist_ok=True)
            with contextlib.suppress(FileNotFoundError):
                os.remove(os.path.join(job["out"], "parts.jsonl"))      # of an earlier attempt, see simq/parts.py
            module, name = job["entry"].split(":")
            record = getattr(importlib.import_module(module), name)(job["params"])
            answer = dict(status="done", record=record)
            text = json.dumps(answer, allow_nan=True)
        except Exception:
            text = json.dumps(dict(status="error", record=None, error=traceback.format_exc()[-4000:]))
        out.write(json.dumps(dict(id=job["id"], wall_s=round(time.perf_counter() - t, 3))) + "\n")
        out.write(text + "\n")


if __name__ == "__main__":
    main()
