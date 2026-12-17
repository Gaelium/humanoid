"""Continuous 20 Hz playback of the first verified cross-controller mug comparison."""
import json
import os
from pathlib import Path
import re
import sys
from unittest.mock import patch

from . import co_run,twin
from .co_report import read
from .co_run import JOBS,ROOT,require,sha
from .feed import save

SIZE,FPS,N = (1600,896),20,348
MANIFEST = "a1c9a4c28f2ae9531fe22ab84848581f4aadee8d23160154a1d6296464984353"
KEYS = ("previewmug","rendermug","decodemug")
DIRECTORY = JOBS/"cxdual01"
FILES = ("cx/mug_film.py","cx/mug_film.sh","cx/mug_frames.py","cx/MUG_FILM.md","cx/replay.py",
         "cx/co_run.py","cx/coupled_read.py","cx/device.py","robot/film.py")


def sources():
    return {p:sha(read(ROOT/p)) for p in FILES}


def identity():
    raw = read(ROOT/"cx/results/cxjoin01_table.json")
    require(sha(raw)==MANIFEST)
    records = json.loads(raw)["rows"]
    require(len(records)==3 and all(r["index"]==0 and r["case"]==["table",-90] for r in records))
    by = {r["code"]:r for r in records}
    row = by["i"]
    require(row["tape"]["fps"]==FPS and row["tape"]["frames"]==N and row["values"]["strict"])
    for c in "ks":
        r = by[c]
        require(r["binding"]==row["binding"] and r["values"]["image"]==row["values"]["image"]
                and r["values"]["events"]==["range_no_object"] and not r["values"]["ran"])
    job = row["guard"]["folder"]
    require(re.fullmatch("join0i-[a-f0-9]{32}",job))
    folder = twin.BASE/job
    require(sha(read(folder/"result.json"))==row["guard"]["hashes"]["result.json"])
    return folder,row


def recorded(key):
    p = ROOT/("cx/results/cxfilm05_"+key+".json")
    raw = read(p)
    d = json.loads(raw)
    require(d["task"]==key and d["source"]==sources() and d["eligible"])
    require(report(d["folder"])==d)
    return d,sha(raw)


def decode(folder):
    import imageio_ffmpeg as ff
    twin.prepare(folder,"decodemug")
    proof,signature = recorded("rendermug")
    path = DIRECTORY/proof["folder"]/"mug.mp4"
    decoder = ff.read_frames(str(path),input_params=["-threads","1"],
                             output_params=["-threads","1","-filter_threads","1"])
    meta = next(decoder)
    require(meta["fps"]==FPS and meta["size"]==SIZE and abs(meta["duration"]-N/FPS)<.02)
    count = 0
    for frame in decoder:
        require(len(frame)==SIZE[0]*SIZE[1]*3)
        count += 1
    require(count==N)
    save(folder/"result.json",dict(batch="cxfilm05",name="decodemug",receipt=signature,
         clip=sha(read(path)),frames=count,size=list(SIZE),fps=FPS,seconds=meta["duration"],additional_task_rows=0))


def native(name):
    from .mug_frames import draw
    folder = DIRECTORY/name
    key = name.split("-")[0]
    require(key in KEYS[:2] and Path(sys.prefix)==ROOT/".venv" and
            os.getpgrp()==os.getpid() and os.sched_getaffinity(0)=={26} and os.getpriority(os.PRIO_PROCESS,0)==15)
    header = json.loads(read(folder/"start.json"))
    require(header["task"]==key and header["parent"]==os.getppid() and
            os.environ.get("CX_GPU_GUARDED")=="1" and os.environ.get("CUDA_VISIBLE_DEVICES")=="0")
    opened = set()
    for k in os.listdir("/proc/self/fd"):
        try:
            st = os.fstat(int(k))
            opened.add((st.st_dev,st.st_ino))
        except OSError:
            pass
    require(all((p.stat().st_dev,p.stat().st_ino) in opened for p in (co_run.GPU_LOCK,co_run.SECOND)))
    src,r = identity()
    data = draw(folder,src,r,key=="previewmug")
    save(folder/"result.json",dict(task=key,batch="cxfilm05",source=sources(),tape=r["tape"]["sha256"],
         manifest=MANIFEST,size=list(SIZE),fps=FPS,additional_task_rows=0,**data))


def report(name):
    from .coupled_read import log,clocks
    from .co_report import native as compare,NATIVE,parse
    from .twin_read import measured
    from cxcloth.run_records import reconcile
    require(re.fullmatch("[a-z]+-[0-9a-f]{32}",name))
    key = name.split("-")[0]
    require(key in KEYS)
    if key=="decodemug":
        guard,d = measured(twin.BASE/name)
        rendered,digest = recorded("rendermug")
        require(d["receipt"]==digest and d["clip"]==rendered["images"]["mug.mp4"] and d["frames"]==N)
        return dict(**guard,task=key,results=d,eligible=True)
    folder = DIRECTORY/name
    start,end = (json.loads(read(folder/k)) for k in ("start.json","end.json"))
    raw,out = (read(folder/k) for k in ("device.csv","result.json"))
    result = json.loads(out)
    _,source = identity()
    require(start["task"]==result["task"]==key and start["ratio"]==7. and end["result"]==sha(out)
            and end["guard"]==sha(raw) and result["manifest"]==MANIFEST and result["source"]==sources()
            and result["tape"]==source["tape"]["sha256"] and result["max_error_mm"]<=.5
            and result["size"]==list(SIZE) and result["fps"]==FPS and "NVIDIA" in result["renderer"])
    text,d = log(folder)
    require(d["exit"]==0 and d["light"] and d["peak_worker_MiB"]>0.)
    reconcile(raw,d)
    expected = [0,147,202,347] if key=="previewmug" else list(range(N))
    require(result["indices"]==expected)
    files = {f"frame-{i}.png" for i in expected} if key=="previewmug" else {"mug.mp4"}
    require(set(result["images"])==files)
    for path,digest in result["images"].items():
        require(sha(read(folder/path))==digest)
    rows = parse(raw)
    a,b = rows[0]["utc"],rows[-1]["utc"]
    return dict(**clocks(rows,a,b),task=key,folder=name,eligible=True,guard_sha256=sha(raw),
         log_sha256=sha(text),result_sha256=sha(out),native=compare(NATIVE,a,b,monotonic=True),
         peak_worker_MiB=d["peak_worker_MiB"],frames=len(expected),additional_task_rows=0,
         **{k:result[k] for k in ("source","renderer","size","fps","max_error_mm","tape","images","manifest")})


def launch(name):
    require(name in KEYS)
    identity()
    if name=="decodemug":
        with patch.dict(twin.TASKS,{name:("cx.mug_film",900.)}):
            twin.launch(name)
        return
    if name=="rendermug":
        recorded("previewmug")
    supervise = co_run.device.supervise
    def graphics(*args,**kwargs):
        require(kwargs.get("light") and kwargs["meter"].ratio==7.)
        return supervise(*args,**kwargs,rendering=True)
    bound = 600. if name=="previewmug" else 2100.
    with patch.dict(co_run.TASKS,{name:("cx.mug_film",bound,7.)}),patch.object(
            co_run.device,"supervise",graphics):
        co_run.launch(name)


if __name__=="__main__":
    arg = sys.argv[1]
    require(len(sys.argv)==(3 if arg in ("report","native") else 2))
    if arg=="report":
        print(json.dumps(report(sys.argv[2]),indent=2,sort_keys=True,allow_nan=False))
    elif arg=="native":
        require(re.fullmatch("(preview|render)mug-[a-f0-9]{32}",sys.argv[2]))
        native(sys.argv[2])
    elif "-" in arg:
        require(re.fullmatch("(preview|render|decode)mug-[a-f0-9]{32}",arg))
        if arg.startswith("decode"):
            decode(twin.BASE/arg)
        else:
            co_run.inherited(DIRECTORY/arg)
            os.environ.update(MUJOCO_GL="egl",PYOPENGL_PLATFORM="egl")
            for k in ("LIBGL_ALWAYS_SOFTWARE","GALLIUM_DRIVER"):
                os.environ.pop(k,None)
            binary = str(ROOT/".venv/bin/python")
            os.execv(binary,[binary,"-u","-B","-s","-m","cx.mug_film","native",arg])
    else:
        launch(arg)
