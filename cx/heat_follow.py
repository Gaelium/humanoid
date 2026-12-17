"""Freeze each six-hour follow-up at the first complete crossing of its end."""
from datetime import datetime,timezone
from pathlib import Path
import sys
from unittest.mock import patch

from . import heat_change as change,twin
from .co_run import JOBS,ROOT,require,sha
from .feed import save

TASKS = {f"follow{i}":("cx.heat_follow",180.) for i in (1,2,3)}


def prefix(path,kind,lo,hi):
    """Retain immutable bytes through one bracketing sample. Never add overlapping exposure."""
    require(path.resolve()==path and kind in ("native","device") and lo<hi)
    if path.stat().st_mtime<lo-1.:
        return
    with path.open("rb") as f:
        h = f.readline()
        if not h.startswith(b"utc,"):
            return
        names = h.strip().decode().split(",")
        index = names.index("sample_C" if kind=="native" else "cpu")
        state = names.index("state")
        raw = bytearray(h)
        rows = []
        for line in f:
            if not line.endswith(b"\n"):
                raise RuntimeError("Incomplete record before observation boundary")
            data = line.strip().decode().split(",")
            stamp = datetime.fromisoformat(data[0]).timestamp()
            if not rows and stamp>=hi:
                return
            raw.extend(line)
            rows.append((stamp,float(data[index]),data[state]))
            if stamp>=hi:
                break
    if len(rows)>1 and rows[-1][0]>=lo:
        return change.Recording(kind,sha(bytes(raw)),rows)


def series(hi,since,*,secondary=False):
    pattern = (("cxdual01/*/device.csv","device"),) if secondary else (
        ("thermals/*.csv","native"),("device/*.csv","device"))
    for glob,kind in pattern:
        for p in sorted(JOBS.glob(glob)):
            if not p.name.startswith("cx.heat_change-"):
                trace = prefix(p,kind,since,hi)
                if trace is not None:
                    yield trace


def frozen(number):
    require(1<=number<=3)
    lo = change.CHANGE+10800.+21600.*(number-1)
    hi = lo+21600.
    require(datetime.now(timezone.utc).timestamp()>=hi+6.)
    with patch.object(change,"guards",series):
        primary = change.followup(number)
    def secondary(until,since):
        return series(until,since,secondary=True)
    with patch.object(change,"guards",secondary):
        overlay = change.followup(number)
    return dict(primary=primary,device_overlap=overlay)


def run(folder,name):
    twin.prepare(folder,name)
    data = frozen(int(name[-1]))
    files = {p:sha((ROOT/"cx"/p).read_bytes()) for p in
             ("heat_change.py","THERMAL_CHANGE.md","heat_follow.sh","quiet.py","heat_focus_report.py")}
    save(folder/"result.json",dict(name=name,files=files,additional_task_rows=0,**data))


if __name__=="__main__":
    name, = sys.argv[1:]
    if name in TASKS:
        with patch.dict(twin.TASKS,TASKS):
            twin.launch(name)
    else:
        require(Path(name).name==name and name.split("-")[0] in TASKS)
        run(twin.BASE/name,name.split("-")[0])
