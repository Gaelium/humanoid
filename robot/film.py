"""Stream selected simulation views and telemetry directly to local H.264."""
import csv
from pathlib import Path

import imageio_ffmpeg as ff
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont
import numpy as np

from .ledger import ROOT, atomic, canonical, hash_file

NAVY = "#122431"
INK = "#0d202e"
GREY = "#afc5ce"
WHITE = "#f1f6f5"
TEAL = "#4ee1bc"
AMBER = "#ffbb66"


def font(size, weight="Regular"):
    # Matplotlib wheels include these fonts on all target installations.
    import matplotlib
    suffix = "-Bold" if weight == "Bold" else ""
    return ImageFont.truetype(str(Path(matplotlib.get_data_path()) /
                    "fonts" / "ttf" / f"DejaVuSans{suffix}.ttf"), size)


def camera(focus, distance, azimuth=120, elevation=-20):
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:] = focus
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    return cam


class Capture:
    fps = 20
    size = (1280, 720)

    def __init__(self, path, ident, case, replay):
        self.path = Path(path)
        self.ident = ident
        self.case = case
        self.replay = replay
        self.count = 0
        self.views = []
        self.frames = []
        self.fonts = [font(16), font(20), font(23, "Bold"), font(29, "Bold")]

    def __enter__(self):
        self.path.parent.mkdir(exist_ok=True, parents=True)
        self.output = self.path.with_suffix(".mp4")
        self.tmp = self.path.with_suffix(".partial.mp4")
        self.encoder = ff.write_frames(str(self.tmp), self.size, fps=self.fps, codec="libx264",
                quality=None, output_params=["-crf", "18", "-threads", "2", "-movflags", "+faststart"])
        self.encoder.send(None)
        return self

    def frame(self, m, v, t, values, cameras=None, fields=None, phase=None):
        if not self.views:
            self.views = [mj.Renderer(m, height=h, width=w) for w, h in [(864, 544), (368, 224)]]
        if cameras is None:
            main = camera((.49, .02, .65), 2.15, 118, -18)
            detail = camera(v.site("atcp").xpos, .41, 143, -28)
            cameras = [main, detail]
        canv = Image.new("RGB", self.size, NAVY)
        for view, cam, origin in zip(self.views, cameras, [(16, 90), (896, 90)]):
            view.update_scene(v, camera=cam)
            canv.paste(Image.fromarray(view.render()), origin)
        self.compose(canv,t,values,fields,phase)

    def composite(self,images,t,values,fields,phase):
        """Present external solver views without changing the time base."""
        canv=Image.new("RGB",self.size,NAVY)
        for a,origin,shape in zip(images,[(16,90),(896,90)],[(544,864,3),(224,368,3)],strict=True):
            if a.shape!=shape or a.dtype!=np.uint8:
                raise ValueError("Unexpected video frame layout")
            canv.paste(Image.fromarray(a),origin)
        self.compose(canv,t,values,fields,phase)

    def compose(self,canv,t,values,fields,phase):
        draw = ImageDraw.Draw(canv)
        small, regular, bold, title = self.fonts
        c = self.case
        typ = c.get("tool", c.get("task", c["model"])).upper()
        if "resistance" in c:
            typ += f"    /    {c['resistance']:g} N"
        mode = {"M": "REFERENCE", "E": "CONTROL", "A": "AUTONOMY"}[c["mode"]]
        if c.get("model") in ("home_percept","reacquire","park_watch") and c["mode"]=="A":
            mode="DEPTH-GUIDED"
        origin = "REPLAY" if self.replay else "LIVE RECORDING"
        draw.text((18, 10), typ, font=title, fill=WHITE)
        speed=f"1/{c['slow']}×" if c.get("slow",1)>1 else "1×"
        draw.text((18, 51), f"SIMULATION    /    {mode}    /    {origin}    /    {speed}", fill=TEAL, font=regular)
        draw.text((1262, 15), self.ident, anchor="rt", fill=WHITE, font=bold)
        draw.text((1262, 53), f"t = {t:.2f} s", anchor="rt", fill=GREY, font=regular)
        if phase is None:
            t_ref = t/c.get("tempo", 1.)
            phase = ("Grasp" if t_ref < .60 else "Push" if t_ref < 2.2 else "Reverse" if t_ref < 3.22
                     else "Turn" if t_ref < 4.62 else "Return" if t_ref < 6.25 else "Settle")
        draw.rectangle((16, 90, max(194, 44+draw.textlength(phase,font=bold)), 133), fill=INK)
        draw.text((30, 98), phase, fill=WHITE, font=bold)
        if fields is None:
            fields = [("Grip drift", "slip_mm", "mm", 10), ("Wrist", "wrist_Nm", "N m", None),
                      ("Tip reserve", "tip_mm", "mm", -30), ("Head error", "error_mm", "mm", 60)]
        for i, (label, key, unit, threshold) in enumerate(fields):
            num = values[key]
            warn = threshold is not None and (num > threshold if threshold >= 0 else num < -threshold)
            y = 335 + i*70
            draw.text((901, y), label, font=regular, fill=GREY)
            draw.text((1260, y), f"{num:.2f} {unit}", anchor="rt", font=bold, fill=AMBER if warn else WHITE)
            series = [a[key] for a in self.frames[-135:]] + [num]
            lim = max(.01, max(map(abs, series)), abs(threshold or 0))
            points = [(903+j*2.6, y+47-15*a/lim) for j, a in enumerate(series)]
            if len(points) > 1:
                draw.line(points, fill=AMBER if warn else TEAL, width=2)
        info = c["design"].upper()
        if "mesh" in c and "device" in c:
            info=f"{c.get('backend','Newton VBD')}   /   {c['device']}   /   {c['mesh'][0]} × {c['mesh'][1]}   /   {1/c['dt']:.0f} Hz"
        if c.get("model")=="garment":
            info=f"Warp   /   {c['device']}   /   {c['pitch']} mm   /   {1/c['dt']/1000:.0f} kHz"
        if "strategy" in c:
            info += "    /    " + {"drive":"Two hands + base", "two":"Two hands", "one":"One hand"}[c["strategy"]]
            info += "    /    " + ("Linked jaws" if c.get("linked") else "Independent jaws")
        status = c.get("start_label", "Prepared start")
        if c.get("model")=="laundry_contact":
            name="R2" if c["short_end"] else "R8"
            info+=f"   /   {name}   /   {c['pitch']*1000:g} mm flex"
            status="Free fabric  /  Native MuJoCo  /  Known pose"
        if c.get("model")=="hybrid_pick":
            name="R2" if c["short_end"] else "R8"
            info+=f"   /   {name}   /   {c['focus_mm']} mm shell"
            status="Free fabric  /  Coupled motion  /  Known pose"
        if c.get("model") in ("home_transfer","home_percept"):
            shape={"":"R8","ab":"R2","a":"R2 + R8"}.get(c.get("short_end",""),"pair")
            info+=f"    /    {shape}"
            if c.get("landing"):
                info+="    /    "+("Wrist feedback" if c["landing"]=="wrist" else "Staged")
            state="Depth estimate" if c["mode"]=="A" else "Known scene"
            status="Empty hands  /  "+c["cell"].capitalize()+"  /  "+state
        if c.get("model")=="park_watch":
            info+="   /   R2"
            status="Right camera   /   Parked check   /   "+c["pulse"].title()
        if c.get("model")=="reacquire":
            info+="   /   R2"
            key=dict(known="Known pose",stale="Initial view",look="New view",recover="Retry on miss")
            status="Right camera   /   "+key[c["policy"]]+"   /   "+c["pulse"].title()
        if c.get("switch_view"):
            status=f"Rail and heel   /   {c['park_request']} N parked   /   8 kHz"
        elif "heel_gap" in c and c.get("rail"):
            status="Passive rail and rear stop, open hands"
        draw.text((20, 662), info, font=bold, fill=WHITE)
        draw.text((1260, 664), status, anchor="rt", font=regular, fill=AMBER)
        self.encoder.send(np.ascontiguousarray(canv))
        self.frames.append(dict(t=t, **values))
        self.count += 1

    def __exit__(self, exc, value, tb):
        self.encoder.close()
        for view in reversed(self.views):
            view.close()
        if exc is not None:
            return
        if not self.tmp.exists() or self.count == 0:
            raise IOError("missing capture")
        self.tmp.replace(self.output)
        trace = self.path.with_suffix(".csv")
        with trace.open("w") as f:
            writer = csv.DictWriter(f, fieldnames=self.frames[0].keys())
            writer.writeheader()
            writer.writerows(self.frames)
        meta = dict(id=self.ident, replay=self.replay, fps=self.fps, frames=self.count,
                    seconds=self.count/self.fps, file=str(self.output.relative_to(ROOT)),
                    sha256=hash_file(self.output), trace=str(trace.relative_to(ROOT)),
                    trace_sha256=hash_file(trace))
        if hasattr(self,"renderer"):
            meta.update(renderer=self.renderer,slow=self.case.get("slow",1))
        atomic(self.path.with_suffix(".json"), canonical(meta)+"\n")
