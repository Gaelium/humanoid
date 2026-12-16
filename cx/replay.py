"""Make paired, continuous software-rendered replays from authenticated cxview02 states.

No simulation rollout or scene editing. Each frame uses a forward evaluation
of the recorded generalized coordinates, velocities and actuator controls.
"""
from contextlib import ExitStack
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import io
import json
import os
from pathlib import Path
import tempfile
import time

import numpy as np
from PIL import Image, ImageDraw

from .reference import ROOT
from . import thermal


CASES = (("mug","both"),("plate","room"))
FPS = 20
SHAPE = (1440,896)
ID = "cxfilm01"
INK, BACK, PANEL = "#f5f9f8", "#0b1821", "#122633"
MUTED, LINE = "#afc4cf", "#344e5e"
GOOD, MISS = "#68e3ba", "#ffb179"
ACCENTS = ("#89ceff","#d6ec86")


def load_log():
    src = ROOT/".local/cxsense/cxview02"
    ref = json.loads((ROOT/"cxsense/cxview02.json").read_text())
    raw = (src/"rows.jsonl").read_bytes()
    if hashlib.sha256(raw).hexdigest() != ref["rows_sha256"]:
        raise ValueError("Use the original cxview02 recording set")
    rows = [json.loads(line) for line in raw.splitlines()]
    cases = {(r["task"],r["cell"]):r["methods"] for r in rows}
    return src, ref, select(cases)


def select(cases):
    if len(cases) != 9:
        raise ValueError("Expected all nine requests")
    different = {k for k,v in cases.items() if v["S"]["credited"] != v["H"]["credited"]}
    if different != set(CASES) or any(sum(v[p]["credited"] for v in cases.values()) != 7 for p in "SH"):
        raise ValueError("Include every discordant case and preserve the totals")
    return {task:tuple(cases[task,cell][p] for p in "SH") for task,cell in CASES}


def validate(z, info, duration):
    if (set(z) != {"model","t","phase","qpos","qvel","ctrl","item"} or info["fps"] != FPS
            or info["frames"] != len(z["t"]) or not 1 <= info["frames"] <= 4000
            or z["model"].dtype != np.uint8 or z["model"].ndim != 1):
        raise ValueError("Tape schema changed")
    t = z["t"]
    if (not np.allclose(t, np.arange(len(t))/FPS, atol=1.e-6, rtol=0.) or
            not t[-1] < duration <= t[-1]+1/FPS+1e-6):
        raise ValueError("Frame gap or truncated trial")
    if z["item"].shape != (len(t),3) or z["phase"].shape != (len(t),):
        raise ValueError("Missing positions or phases")
    for name in ("qpos","qvel","ctrl","item"):
        if (z[name].ndim != 2 or len(z[name]) != len(t) or not np.isfinite(z[name]).all()):
            raise ValueError("Incomplete or nonfinite tape")


def unpack(src, record):
    info = record["tape"]
    name = info["file"]
    if Path(name).name != name or not name.endswith(".npz"):
        raise ValueError("Expected one local run tape")
    path = src/"tapes"/name
    if path.is_symlink() or path.resolve().parent != src/"tapes":
        raise ValueError("Redirected capture")
    data = path.read_bytes()
    if len(data) != info["size_bytes"] or hashlib.sha256(data).hexdigest() != info["sha256"]:
        raise ValueError("Recording differs from the recorded observation")
    with np.load(io.BytesIO(data), allow_pickle=False) as tape:
        arrays = dict(tape)
    validate(arrays, info, record["duration"])
    return arrays


@dataclass(frozen=True)
class Mark:
    label: str
    value: float
    limit: float
    unit: str
    cue: float
    note: str

    @property
    def passed(self):
        return self.value <= self.limit


def annotation(r):
    if r["task"] == "mug":
        # The slip gate is recorded at release. The event time need not be
        # the instant of peak drift or the first threshold crossing.
        cue = r["event_s"].get("slip")
        note = "Slip scored at release" if cue is not None else "Carry stayed within 8 mm"
        mark = Mark("Peak grip drift", r["metrics"]["drift_mm"], 8., "mm",
                    cue if cue is not None else r["duration"], note)
    elif r["task"] == "plate":
        audit = r["metrics"]["support_audit"]
        note = f'{audit["phase"]} peak at {audit["t_peak"]:.3f} s'
        mark = Mark("Peak excess support load",audit["peak_N"],10.,"N",audit["t_peak"],note)
    else:
        raise ValueError("No registered display metric for this task")
    if bool(r["credited"]) != mark.passed:
        raise ValueError("This cue no longer accounts for the recorded outcome")
    return mark


@lru_cache(maxsize=20)
def face(px, heavy):
    from robot.film import font
    return font(px,"Bold" if heavy else "Regular")


def label(draw, at, message, size=20, color=INK, bold=False, anchor="la"):
    draw.text(at,message,font=face(size,bold),fill=color,anchor=anchor)


class Channel:
    def __init__(self, stack, folder, src, row):
        import mujoco as mj
        from robot.film import camera
        from OpenGL import GL
        self.mj = mj
        self.r = row
        self.mark = annotation(row)
        z = self.z = unpack(src,row)
        with tempfile.NamedTemporaryFile(dir=folder,suffix=".mjb") as f:
            f.write(z["model"].tobytes())
            f.flush()
            self.m = model = mj.MjModel.from_binary_path(f.name)
        self.v = mj.MjData(model)
        for k,n in (("qpos",model.nq),("qvel",model.nv),("ctrl",model.nu)):
            if z[k].shape[1] != n:
                raise ValueError("Recorded degrees of freedom changed")
        self.length = len(z["t"])
        self.error = 0.
        mug = row["task"] == "mug"
        focus = z["item"][0]+([-.012,-.075,.080] if mug else [0.,-.103,.074])
        self.close = camera(focus,.59 if mug else .77,23 if mug else 2,-22 if mug else -21)
        self.full = camera((.46,.0,.723),2.48,60,-17)
        self.detail = stack.enter_context(mj.Renderer(model,height=384,width=680))
        self.wide = stack.enter_context(mj.Renderer(model,height=178,width=276))
        self.renderer = GL.glGetString(GL.GL_RENDERER).decode()
        if "llvmpipe" not in self.renderer.lower():
            raise RuntimeError("Only software rendering is allowed here")
        self.height = 1000.*(z["item"][:,2]-z["item"][0,2])

    def view(self, index):
        i = min(index,self.length-1)
        for k in ("qpos","qvel","ctrl"):
            getattr(self.v,k)[:] = self.z[k][i]
        self.v.time = self.z["t"][i]+self.m.opt.timestep
        self.mj.mj_forward(self.m,self.v)
        # The capture callback occurs immediately after mj_step. Derived
        # xpos is the pre-integration value; qpos already advanced by dt.
        err = np.linalg.norm(self.v.body("article").xpos-self.z["item"][i])
        if err > .0005:
            raise ValueError("Forward reconstruction differs by over 0.5 mm")
        self.error = max(self.error,float(err))
        self.detail.update_scene(self.v,camera=self.close)
        self.wide.update_scene(self.v,camera=self.full)
        return Image.fromarray(self.detail.render()), Image.fromarray(self.wide.render())

    def paint(self, canvas, draw, idx, col, total):
        x = (28,732)[col]
        color = ACCENTS[col]
        mark = self.mark
        result = GOOD if mark.passed else MISS
        r = self.r
        i = min(idx,self.length-1)
        name = ("Frozen Fable   /   S", "Codex   /   H")[col]
        draw.rectangle((x,123,x+679,788),fill=PANEL)
        draw.rectangle((x,123,x+679,126),fill=color)
        label(draw,(x+16,139),name,23,color,True)
        label(draw,(x+662,143),r["run"],17,MUTED,anchor="ra")
        big, small = self.view(idx)
        canvas.paste(big,(x,181))
        canvas.paste(small,(x+14,580))
        phase = self.z["phase"][i] if i == idx else "End hold"
        draw.rectangle((x+14,195,x+188,231),fill=BACK)
        label(draw,(x+25,202),str(phase).upper(),17,INK,True)
        left = x+308
        label(draw,(left,580),mark.label.upper(),16,MUTED,True)
        label(draw,(left,605),f"{mark.value:.2f} {mark.unit}",33,result,True)
        label(draw,(x+660,619),f"limit {mark.limit:g} {mark.unit}",18,MUTED,anchor="ra")
        t = idx/FPS
        highlight = t >= mark.cue and not mark.passed
        label(draw,(left,654),mark.note,19,MISS if highlight else INK,highlight)
        status = "CREDIT" if mark.passed else ("SLIP" if r["task"]=="mug" else "LOAD LIMIT")
        label(draw,(x+14,764),status,16,result,True)
        label(draw,(left,764),f'Full run    /    {r["duration"]:.2f} s',16,MUTED)
        label(draw,(x+660,764),f'Plan {r["plan_s"]:.2f} s',16,MUTED,anchor="ra")
        # The chart is sampled body height only. The numerical load is
        # taken from the independent 200 Hz audit, never from these frames.
        label(draw,(left,690),"Lift above start",16,MUTED)
        label(draw,(x+660,690),f"{round(float(self.height[i]), 1) or 0.:.1f} mm",16,INK,True,anchor="ra")
        y = 749
        draw.line((left,y,x+660,y),fill=LINE,width=1)
        ts = np.arange(len(self.height))*352/(total-1)
        line = list(zip(left+ts,y-.37*self.height))
        draw.line(line,fill=LINE,width=2)
        if i:
            draw.line(line[:i+1],fill=color,width=3)
        cx,cy = line[i]
        draw.ellipse((cx-4,cy-4,cx+4,cy+4),fill=color)


def picture(channels, idx, total):
    mug = channels[0].r["task"]=="mug"
    canvas = Image.new("RGB", SHAPE, BACK)
    draw = ImageDraw.Draw(canvas)
    label(draw,(28,20),"HOUSEHOLD ROBOTICS     /     G8     /     SINGLE-FRAME AUTONOMY",17,MUTED,True)
    title = "Mug transfer   /   changed room and object" if mug else "Plate transfer   /   changed room"
    label(draw,(27,52),title,34,INK,True)
    label(draw,(1412,19),"SIMULATION    ·    1×    ·    20 FPS    ·    NO CUTS",17,MUTED,True,anchor="ra")
    label(draw,(1412,53),f"{idx/FPS:05.2f}  /  {(total-1)/FPS:05.2f} s",30,INK,True,anchor="ra")
    for col,channel in enumerate(channels):
        channel.paint(canvas,draw,idx,col,total)
    draw.rectangle((28,803,1411,807),fill=LINE)
    draw.rectangle((28,803,28+1383*idx/(total-1),807),fill=INK)
    text = ("Slip assessed at release, 15.36 s. Pose and grip effort changed together." if mug
            else "A 5 ms load excess during grip cost H its credit. Both placements finished.")
    label(draw,(28,820),text,21,INK,True)
    label(draw,(1412,820),"9 selected cases     S  7/9     H  7/9",21,INK,True,anchor="ra")
    label(draw,(28,854),"Prepared start   /   One virtual depth image   /   Recorded states   /   Scoring at 200 Hz",17,MUTED)
    label(draw,(1412,854),"H reuses R motion   ·   No intervention",17,MUTED,anchor="ra")
    return canvas


def render(task, folder, preview=None):
    import imageio_ffmpeg as ff
    src, reference, cases = load_log()
    if os.getenv("LIBGL_ALWAYS_SOFTWARE") != "1" or os.getenv("GALLIUM_DRIVER") != "llvmpipe":
        raise RuntimeError("Use the software-only rendering environment")
    paths = thermal.sensors()
    start = time.monotonic()
    folder.mkdir(parents=True, exist_ok=True)
    with ExitStack() as stack:
        channels = [Channel(stack, folder, src, r) for r in cases[task]]
        length = max(c.length for c in channels)
        if preview is not None:
            if not 0 <= preview < length:
                raise ValueError("Preview index outside trial")
            picture(channels,preview,length).save(folder/f"{task}-{preview}.png")
            return
        target = folder/(ID+"-"+task)
        target.mkdir()
        path = target/"paired.mp4"
        params = ["-crf","17","-threads","1","-preset","veryfast","-movflags","+faststart"]
        writer = ff.write_frames(str(path), SHAPE, fps=FPS, codec="libx264", quality=None,
                                 output_params=params)
        writer.send(None)
        try:
            for i in range(length):
                if thermal.read(paths) >= thermal.HIGH:
                    since = time.monotonic()
                    while thermal.read(paths) > thermal.COOLED:
                        if time.monotonic()-since > 120.:
                            raise RuntimeError("Host remained hot. Stop rendering.")
                        time.sleep(.2)
                writer.send(np.asarray(picture(channels,i,length)))
                if (i+1)%100 == 0:
                    print(task,i+1,length,flush=True)
        finally:
            writer.close()
        frames, seconds = ff.count_frames_and_secs(str(path))
        if frames != length or abs(seconds-length/FPS) > .02:
            raise ValueError("Container duration or frame count changed")
        note = dict(batch=ID, task=task, resolution=SHAPE, fps=FPS, frames=length,
                    seconds=seconds, renderer=channels[0].renderer, simulation=True,
                    speed=1, cuts=0, programmed_starts=True, interventions=0,
                    source_sha256=reference["rows_sha256"], script_sha256=hashlib.sha256(
                        Path(__file__).read_bytes()).hexdigest(),
                    sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                    wall_s=time.monotonic()-start, channels=[])
        for c in channels:
            note["channels"].append(dict(run=c.r["run"], recording=c.r["tape"]["sha256"],
                                         hold_frames=length-c.length, frames=c.length,
                                         max_body_difference_mm=1000*c.error,
                                         final_state=c.r["metrics"]["final_sha256"],
                                         reused_from=c.r.get("reused_from"),
                                         credit=c.r["credited"], stage=c.r["stage"]))
        with (target/"manifest.json").open("x") as out:
            json.dump(note,out,indent=2,allow_nan=False)
            out.write("\n")
        print(task,frames,seconds,note["sha256"],flush=True)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=["mug","plate"])
    parser.add_argument("--preview", type=int)
    parser.add_argument("--folder", type=Path, default=ROOT/".local/cxfilms")
    args = parser.parse_args()
    render(args.case,args.folder,args.preview)
