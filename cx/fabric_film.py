"""Single-device guarded paired recordings and independent decoder."""
import json
import os
from pathlib import Path
import re
import sys
from unittest.mock import patch

from . import co_run,twin
from .co_run import JOBS,ROOT,require,sha
from .co_report import read
from .feed import save
from .garment_load import verified

TASK = re.compile(r"(preview|render|decode)(grip|full)(short|long)")


def inputs(pattern,stage):
    for name in (pattern+"0",pattern+"1"):
        verified(stage,name)


def check(key):
    m = TASK.fullmatch(key)
    require(m)
    return m.groups()


def sources():
    return {p:sha(read(ROOT/p)) for p in ("cx/fabric_film.py","cx/fabric_film.sh","cx/fabric_view.py",
        "cx/FABRIC_FILM.md","cxcloth/coupled_view.py","cxcloth/coupled_angles.py","robot/coupled_film.py",
        "robot/egl_guard.py","robot/sheetfilm.py","cx/replay.py")}


def verify_video(folder,key):
    import imageio_ffmpeg as ff
    from .fabric_view import SIZE,FPS
    twin.prepare(folder,key)
    _,stage,pattern = check(key)
    info = read(ROOT/f"cx/results/cxfilm04_{pattern}_{stage}_render.json")
    evidence = json.loads(info)
    require(evidence["task"]=="render"+stage+pattern and evidence["eligible"])
    view = JOBS/"cxdual01"/evidence["folder"]
    report = json.loads(read(view/"result.json"))
    clip = view/"comparison.mp4"
    require(sha(read(clip))==report["images"]["comparison.mp4"] and
            evidence["result_sha256"]==sha(read(view/"result.json")) and "NVIDIA" in report["renderer"])
    decoder = ff.read_frames(str(clip),input_params=["-threads","1"],
                             output_params=["-threads","1","-filter_threads","1"])
    meta = next(decoder)
    n = 296 if stage=="grip" else 449
    require(meta["fps"]==FPS and meta["size"]==SIZE and abs(meta["duration"]-n/FPS)<.02)
    count = 0
    for row in decoder:
        require(len(row)==SIZE[0]*SIZE[1]*3)
        count += 1
    require(n==count==report["frames"])
    save(folder/"result.json",dict(batch="cxfilm04",name=key,decoded=count,size=list(SIZE),
         fps=FPS,duration=meta["duration"],clip=report["images"]["comparison.mp4"],
         receipt=sha(info),additional_task_rows=0))


def worker(name):
    require(re.fullmatch("[a-z]+-[0-9a-f]{32}",name))
    key = name.split("-")[0]
    mode,stage,pattern = check(key)
    if mode=="decode":
        verify_video(twin.BASE/name,key)
        return
    folder = JOBS/"cxdual01"/name
    co_run.inherited(folder)
    os.environ.update(MUJOCO_GL="egl",PYOPENGL_PLATFORM="egl")
    for k in ("LIBGL_ALWAYS_SOFTWARE","GALLIUM_DRIVER"):
        os.environ.pop(k,None)
    from . import fabric_view
    from cxcloth.coupled_study import require_guard
    require_guard()
    result = fabric_view.render(folder,pattern,stage,mode=="preview")
    save(folder/"result.json",dict(batch="cxfilm04",task=key,sources=sources(),**result,
                                   additional_task_rows=0))


def launch(key):
    mode,stage,pattern = check(key)
    inputs(pattern,stage)
    if mode=="decode":
        with patch.dict(twin.TASKS,{key:("cx.fabric_film",1200.)}):
            twin.launch(key)
        return
    if mode=="render":
        from .fabric_read import report
        data = json.loads(read(ROOT/f"cx/results/cxfilm04_{pattern}_{stage}_preview.json"))
        require(data["eligible"] and data["task"]=="preview"+stage+pattern and
                data==report(data["folder"]) and data["source"]==sources())
    supervise = co_run.device.supervise
    def graphics(*args,**kwargs):
        require(kwargs.get("light") and kwargs["meter"].ratio==7.)
        return supervise(*args,**kwargs,rendering=True)
    seconds = 600. if mode=="preview" else 2400.
    with patch.dict(co_run.TASKS,{key:("cx.fabric_film",seconds,7.)}),patch.object(
            co_run.device,"supervise",graphics):
        co_run.launch(key)


if __name__=="__main__":
    name, = sys.argv[1:]
    if "-" in name:
        worker(name)
    else:
        launch(name)
