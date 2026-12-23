"""Finished pieces of a job with several runs, so that a crash or a timeout later in the job doesn't lose them.

    from simq.parts import keep
    runs.append(keep(record))

If the job then ends without a result, its line has them under "parts", in the order in which they were kept.
Outside the queue ``keep`` only returns the record.
"""
import json
import os
from pathlib import Path

NAME = "parts.jsonl"


def keep(record):
    folder = os.environ.get("SIMQ_OUT")
    if folder:
        with open(Path(folder) / NAME, "a") as f:
            f.write(json.dumps(record) + "\n")
    return record


def kept(folder):
    """The records of the last attempt. A line that was cut short is left out."""
    path = Path(folder) / NAME
    lines = path.read_text().split("\n")[:-1] if path.exists() else []
    return [json.loads(x) for x in lines]
