"""Validate a delayed shadow transfer and its continuous tape."""
import json
import re
import sys
import numpy as np

from .co_report import read
from .pair_audit import PILOT,TASKS,original,numerical,twin,FABLE,require,sha
from .twin_read import measured


def report(key):
    require(re.fullmatch("audit[bd]-[a-f0-9]{32}",key))
    folder = twin.BASE/key
    raw,r = measured(folder)
    name = raw["name"]
    job,expected = original(name)
    require(name==r["name"] and r["job"]==job and r["trial"]==PILOT and r["fable"]==FABLE and
            r["control"]==TASKS[name] and r["outcome"]==numerical(expected) and r["credit"] and
            r["build"]["binary"]==sha(read(folder/"planes.so")) and r["path"]==expected["path_sha256"])
    film = r["tape"]
    p = folder/"tapes"/film["file"]
    require(p.parent==folder/"tapes" and sha(read(p))==film["sha256"] and film["fps"]==20)
    with np.load(p,allow_pickle=False) as d:
        t = d["t"]
        require(len(t)==film["frames"] and np.max(np.abs(t-np.arange(len(t))*.05))<=.001
                and 0<=expected["duration"]-t[-1]<=.051 and
                all(len(d[k])==len(t) and np.isfinite(d[k]).all() for k in ("qpos","qvel","ctrl","item")))
    valid = raw["p95_C"]<=65 and raw["peak_worker_C"]<=68 and raw["native"]["change_pp"]>=-2.
    return dict(**raw,results=r,eligible=valid)


if __name__=="__main__":
    key, = sys.argv[1:]
    print(json.dumps(report(key),sort_keys=True,indent=2,allow_nan=False))
