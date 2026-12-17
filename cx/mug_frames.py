"""Two fixed external witness cameras on the measured trajectory."""
from contextlib import ExitStack
import tempfile

import numpy as np
from PIL import Image,ImageDraw

from . import replay
from .co_report import read
from .co_run import require,sha
from .mug_film import N,SIZE,FPS
from .replay import label

PAPER,INK,SUB = "#0c1720","#f4f7f8","#a7b8c6"
GREEN,BLUE,GOLD = "#69e6bd","#85c9fa","#efc080"


def frame(dataset,left,right,j):
    canvas = Image.new("RGB",SIZE,PAPER)
    canvas.paste(left,(28,114))
    canvas.paste(right,(816,114))
    pen = ImageDraw.Draw(canvas)
    label(pen,(29,18),"HOUSEHOLD ROBOTICS    /    SINGLE DEPTH FRAME    /    SIMULATION",17,GREEN,True)
    label(pen,(26,48),"Moving a mug by sight",39,INK,True)
    label(pen,(1572,19),"TABLE    /    −90°    /    CXJOIN01",17,SUB,True,"ra")
    label(pen,(1572,50),f"{dataset['phase'][j]}     {dataset['t'][j]:05.2f} s",33,INK,True,"ra")
    for x,text in ((28,"Complete motion"),(816,"Grasp and release")):
        label(pen,(x,692),text,22,INK,True)
    heights = 1000.*(dataset["item"][:,2]-dataset["item"][0,2])
    lo,hi = -5.,max(65.,float(heights.max())+3.)
    def point(k):
        return (30+round(k*751/(N-1)),829-round(70*(heights[k]-lo)/(hi-lo)))
    pen.line((30,824,781,824),fill="#465764",width=2)
    if j:
        pen.line([point(i) for i in range(j+1)],fill=BLUE,width=4)
    x,y = point(j)
    pen.ellipse((x-5,y-5,x+5,y+5),fill=BLUE)
    label(pen,(29,729),"Mug height above start",18,SUB)
    label(pen,(783,727),f"{heights[j]:+.1f} mm",20,BLUE,True,"ra")
    label(pen,(816,733),"Original checkpoint and frozen Fable",20,SUB)
    label(pen,(1572,733),"No object detected",20,GOLD,True,"ra")
    label(pen,(816,769),"Codex perception with Fable planning",20,INK)
    status = "Final error  0.93 mm"
    label(pen,(1572,769),status,20,GREEN,True,"ra")
    label(pen,(816,806),"Same right camera, robot, layout, initial pose and sensor noise",18,SUB)
    pen.line((28,848,1572,848),fill="#354958")
    label(pen,(29,862),"DEVELOPMENT CASE    /    20 FPS    /    UNINTERRUPTED STATE REPLAY",16,SUB,True)
    label(pen,(1572,862),"25 ms delay    ·    58 lost packets    ·    No human intervention",16,SUB,False,"ra")
    return canvas


def draw(folder,src,r,preview):
    import imageio_ffmpeg as ff
    import mujoco as mj
    from OpenGL import GL
    from robot.film import camera
    require(mj.__version__=="3.3.7")
    d = replay.unpack(src,dict(tape=r["tape"],duration=r["values"]["seconds"]))
    require(len(d["t"])==N and abs(r["values"]["metrics"]["end_mm"]-.93)<.005)
    with tempfile.NamedTemporaryFile(dir=folder,suffix=".mjb") as f:
        f.write(d["model"].tobytes())
        f.flush()
        m = mj.MjModel.from_binary_path(f.name)
    v = mj.MjData(m)
    m.vis.quality.shadowsize = 4096
    m.vis.quality.offsamples = 4
    views = (camera((.42,0.,.76),2.42,65,-17),camera((.723,.045,.795),.605,44,-26))
    indices = [0,147,202,N-1] if preview else list(range(N))
    error = 0.
    with ExitStack() as stack:
        engine = stack.enter_context(mj.Renderer(m,height=560,width=756))
        renderer = GL.glGetString(GL.GL_RENDERER).decode()
        require("NVIDIA" in renderer)
        if not preview:
            options = ["-crf","17","-threads","1","-filter_threads","1","-preset","veryfast","-movflags","+faststart"]
            movie = ff.write_frames(str(folder/"mug.mp4"),SIZE,fps=FPS,codec="libx264",
                                    quality=None,output_params=options)
            stack.callback(movie.close)
            movie.send(None)
        for j in indices:
            for field in ("qpos","qvel","ctrl"):
                getattr(v,field)[:] = d[field][j]
            v.time = d["t"][j]+m.opt.timestep
            mj.mj_forward(m,v)
            distance = float(1000.*np.linalg.norm(v.body("article").xpos-d["item"][j]))
            require(0.<=distance<=.5)
            error = max(error,distance)
            images = []
            for cam in views:
                engine.update_scene(v,camera=cam)
                pixels = engine.render()
                require(pixels.dtype==np.uint8 and np.ptp(pixels)>20)
                images.append(Image.fromarray(pixels))
            slide = frame(d,*images,j)
            if preview:
                slide.save(folder/f"frame-{j}.png")
            else:
                movie.send(np.asarray(slide))
    files = [f"frame-{i}.png" for i in indices] if preview else ["mug.mp4"]
    return dict(indices=indices,renderer=renderer,images={p:sha(read(folder/p)) for p in files},
                max_error_mm=error)
