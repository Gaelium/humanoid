"""One camera trajectory and a common clock on the two verified motions."""
from functools import lru_cache
from types import SimpleNamespace
import json

import numpy as np
from PIL import Image,ImageDraw

from .co_run import require,sha,ROOT
from .replay import BACK,PANEL,INK,MUTED,LINE,ACCENTS,GOOD,MISS

SIZE = (1792,1008)
FPS = 25
COLS = (24,904)


@lru_cache(maxsize=16)
def font(px,bold):
    from robot.film import font as face
    return face(px,"Bold" if bold else "Regular")


def text(draw,pos,s,px=20,color=INK,heavy=False,anchor="lm"):
    draw.text(pos,s,fill=color,font=font(px,heavy),anchor=anchor)


def load(pattern,stage):
    from cxcloth import transfer
    from .garment_load import verified
    require(pattern in ("short","long") and stage in ("grip","full"))
    tapes = []
    with transfer.configured():
        for i in "01":
            name = pattern+i
            verified(stage,name)
            tape = transfer.frames.scene(name,stage)
            samples = []
            proof = transfer.frames.verify(tape,lambda *args:samples.append(args))
            audit = json.loads((ROOT/f"cxcloth/results/cxcloth15_{name}_{stage}_audit.json").read_bytes())
            require(all(audit[k]==v for k,v in proof.items()) and len(samples)==proof["frames"])
            tapes.append(SimpleNamespace(a=tape.a,data=tape.record,samples=samples,proof=proof))
    a,b = (t.data["cell"] for t in tapes)
    require(all(a[k]==b[k] for k in ("pattern","mesh_sha256","assets_sha256","initial_mesh_sha256",
        "room_sha256","initial_sha256","top_sha256","sites_sha256")) and a["xyzt_sha256"]!=b["xyzt_sha256"])
    n = 296 if stage=="grip" else 449
    require(all(t.proof["frames"]==n and t.proof["fps"]==FPS and
                all(row[0]==160*i for i,row in enumerate(t.samples)) for t in tapes))
    return tapes


def bar(draw,left,y,name,current,scale,color):
    require(np.isfinite(current) and current>=0 and scale>0)
    text(draw,(left,y),name,19,MUTED)
    x,w = left+140,202
    draw.rounded_rectangle((x,y-5,x+w,y+5),5,fill=LINE)
    if current>0:
        draw.rounded_rectangle((x,y-5,x+max(3,round(w*min(1.,current/scale))),y+5),4,fill=color)
    text(draw,(left+441,y),f"{current:.3f} N",19,INK,True,"rm")


def compose(pattern,stage,i,n,panels):
    require(len(panels)==2 and 0<=i<n and n==(296 if stage=="grip" else 449))
    age = i/FPS
    canvas = Image.new("RGB",SIZE,BACK)
    d = ImageDraw.Draw(canvas)
    title = "Cuff acquisition" if stage=="grip" else "Pickup, carry and return"
    text(d,(26,43),title,34,INK,True)
    textile = "Short sock    168 × 70 mm    18 g" if pattern=="short" else "Long sock    228 × 80 mm    32 g"
    text(d,(896,45),textile,24,MUTED,False,"mm")
    text(d,(1766,42),f"{age:05.2f}  /  {(n-1)/FPS:.2f} s",25,INK,True,"rm")
    for j,(images,phase,loads,lift,collision) in enumerate(panels):
        x = COLS[j]
        d.rounded_rectangle((x,84,x+863,941),13,fill=PANEL)
        name = "Control" if j==0 else "Revised approach"
        text(d,(x+16,113),name,23,ACCENTS[j],True)
        commands = "1.0 mm aim     0.85 mm compression" if j==0 else "5.5 mm aim     1.10 mm compression"
        text(d,(x+847,113),commands,20,INK,False,"rm")
        canvas.paste(Image.fromarray(images[0]),(x,142))
        canvas.paste(Image.fromarray(images[1]),(x+10,703))
        tx = x+396
        text(d,(tx,726),phase,22,INK,True)
        if collision:
            text(d,(x+838,726),"Pads met",20,MISS,True,"rm")
        bar(d,tx,770,"Inboard",loads[0,0],2.5,ACCENTS[j])
        bar(d,tx,808,"Outboard",loads[1,0],2.5,ACCENTS[j])
        bar(d,tx,846,"Lower layers",loads[:,1].max(),2.5,MISS)
        d.line((tx,876,x+839,876),fill=LINE,width=1)
        text(d,(tx,903),"Highest point raised",19,MUTED)
        text(d,(x+837,903),f"{lift:.1f} mm",20,INK,True,"rm")
    text(d,(25,972),"SIMULATION    /    R2 fingers    /    Forces sampled at 25 Hz",18,MUTED,True)
    caption = "Grip only   ·   Ends before carry" if stage=="grip" else "Full motion   ·   Playback at real time"
    text(d,(1765,972),caption,19,INK,False,"rm")
    d.rectangle((24,997,1767,1001),fill=LINE)
    d.rectangle((24,997,24+round(i*1743/(n-1)),1001),fill=GOOD)
    return canvas


def render(folder,pattern,stage,preview):
    import imageio_ffmpeg as ff
    from robot.egl_guard import Render
    from robot.sheetfilm import Studio,camera
    from robot.coupled_film import model_parts,moving
    from cxcloth.coupled_angles import view_pair
    from cxcloth.coupled_view import check_images
    tapes = load(pattern,stage)
    n = len(tapes[0].samples)
    capture = SimpleNamespace(fps=FPS,views=[])
    guard = Render(capture)
    writer = None
    hashes = []
    try:
        a = tapes[0].a
        studio = Studio(capture,SimpleNamespace(boxes=[],c=a.config,sheet=a.g))
        guard.engine = capture.renderer
        require("NVIDIA" in guard.engine)
        parts = model_parts(a.m)
        if not preview:
            opts = ["-crf","17","-threads","1","-filter_threads","1","-preset","veryfast","-movflags","+faststart"]
            writer = ff.write_frames(str(folder/"comparison.mp4"),SIZE,fps=FPS,codec="libx264",
                                     quality=None,output_params=opts)
            writer.send(None)
        for i in ((0,289) if preview else range(n)):
            cams = view_pair(camera,a,i/FPS,"tight")
            panels = []
            for t in tapes:
                guard.check()
                tick,poses,x,stats,loads = t.samples[i]
                rigid = SimpleNamespace(geom_xpos=poses[:,:3],geom_xmat=poses[:,3:])
                images = studio.render(x,cams,list(moving(parts,rigid)),.20)
                check_images(images)
                contact = t.data["interference_tick"]
                panels.append((images,t.a.p.phase(i/FPS),loads,stats[0],contact is not None and tick>=contact))
                guard.samples.append(guard.read())
            picture = compose(pattern,stage,i,n,panels)
            pixels = np.asarray(picture)
            hashes.append([i,sha(pixels.tobytes())])
            if preview:
                with (folder/f"frame-{i}.png").open("xb") as f:
                    picture.save(f,"PNG",compress_level=2)
            else:
                writer.send(pixels)
                if i%50==0:
                    print("Frame",i,"of",n,flush=True)
        performance = guard.finish()
    finally:
        if writer:
            writer.close()
        for view in reversed(capture.views):
            view.close()
        guard.close()
    files = [f"frame-{i}.png" for i in (0,289)] if preview else ["comparison.mp4"]
    return dict(frames=len(hashes),fps=FPS,size=list(SIZE),ledgers=[t.proof for t in tapes],
                images={f:sha((folder/f).read_bytes()) for f in files},renderer=capture.renderer,
                performance=performance,pixels=sha(json.dumps(hashes).encode()))
