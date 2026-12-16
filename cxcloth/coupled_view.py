"""Read-only NVIDIA EGL display of authenticated two-way simulation frames."""
import argparse
import json
import math
import os
import time
from types import SimpleNamespace
from uuid import uuid4

import numpy as np

from robot.ledger import hash_file
from .coupled_angles import VARIANTS, optics, view_pair
from .coupled_frames import scene, verify
from .coupled_log import now, write_json
from .coupled_setup import BASE, CELLS, DT
from .coupled_study import require_guard

SMOKE = (0, 37600, 37760)
OUT = BASE.parent/"views"


def camera_mix(t):
    """Keep the original simulation clock throughout a smooth camera move."""
    def ease(u):
        u = min(1., max(0., u))
        return u**3*(10.-15.*u+6.*u*u)
    return min(ease((t-6.)/3.4), ease((17.7-t)/2.6))


def views(camera, a, t):
    top = a.stack.layers[-1]
    yaw = top["yaw"]
    dx = -.5*top["size"][0]+.016
    near = a.origin+np.array([dx*math.cos(yaw), dx*math.sin(yaw), .048])
    wide = np.array([.43, 0., .695])
    zoom = camera_mix(t)
    def blend(v, detail):
        slide = (1.72/.165)**(-v)
        # Pan in proportion to the remaining field of view to keep the cuff in shot.
        distance = (slide-.165/1.72)/(1.-.165/1.72)
        focus = distance*wide+(1.-distance)*near
        az = (-124. if detail else -112.)*(1.-v)+(math.degrees(yaw)-90.)*v
        alt = (21.-8.*v) if detail else (31.-11.*v)
        return camera(focus, az, alt, 1.72*slide)
    return [blend(zoom, True), blend(1.-zoom, False)]


def style(a, tick, stats, loads, collision):
    labels = [("Inboard finger", "inboard_mN", "mN", None),
              ("Outboard finger", "outboard_mN", "mN", None),
              ("Lower articles", "lower_mN", "mN", 50.),
              ("Highest point raised", "lift_mm", "mm", None)]
    values = dict(inboard_mN=1000.*loads[0, 0], outboard_mN=1000.*loads[1, 0],
                  lower_mN=1000.*stats[4], lift_mm=stats[0], raised_pct=100.*stats[1],
                  tip_mm=stats[3], wrist_Nm=stats[5])
    phase = a.p.phase(tick*DT)
    if collision is not None and tick >= collision and phase == "Grip":
        phase += "  /  pads met"
    return {k: float(v) for k, v in values.items()}, labels, phase


def check_images(images):
    for image, shape in zip(images, ((544, 864, 3), (224, 368, 3)), strict=True):
        if image.shape != shape or image.dtype != np.uint8 or np.ptp(image) < 24:
            raise ValueError("Missing or empty render")


def replay(decoded, path, capture, smoke, variant="original"):
    from robot.egl_guard import Render
    from robot.coupled_film import model_parts, moving
    from robot.sheetfilm import Studio, camera
    a = decoded.a
    world = SimpleNamespace(boxes=[], c=a.config, sheet=a.g)
    guard = Render(capture)
    output = []
    try:
        studio = Studio(capture, world)
        guard.engine = capture.renderer
        if "NVIDIA" not in guard.engine:
            raise RuntimeError("Expected NVIDIA EGL")
        parts = model_parts(a.m)
        collision = decoded.record["interference_tick"]
        selected = VARIANTS if variant == "angles" else (variant,)
        times = SMOKE[-1:] if variant == "angles" else SMOKE

        def show(tick, poses, cloth, stats, loads):
            if smoke and tick not in times:
                return
            rigid = SimpleNamespace(geom_xpos=poses[:, :3], geom_xmat=poses[:, 3:])
            bodies = list(moving(parts, rigid))
            for choice in selected:
                guard.check()
                cameras = view_pair(camera, a, tick*DT, choice)
                images = studio.render(cloth, cameras, bodies, .20)
                check_images(images)
                if smoke:
                    from PIL import Image
                    prefix = choice+"-" if variant == "angles" else ""
                    for k, image in enumerate(images):
                        target = path/f"{prefix}tick-{tick:05d}-{k}.png"
                        with target.open("xb") as stream:
                            Image.fromarray(image).save(stream, "PNG", compress_level=2)
                        item = dict(tick=tick, camera=k, sha256=hash_file(target))
                        if variant == "angles":
                            item.update(view=choice)
                            if k == 0:
                                item.update(optics=optics(cameras[0], a, poses))
                        output.append(item)
                else:
                    capture.composite(images, tick*DT, *style(a, tick, stats, loads, collision))
                guard.samples.append(guard.read())

        evidence = verify(decoded, show)
        if smoke:
            if [r["tick"] for r in output] != [t for t in times for _ in selected for _ in range(2)]:
                raise ValueError("Missing a smoke frame")
        elif capture.count != evidence["frames"]:
            raise ValueError("Dropped or duplicated video frames")
        return dict(checked=evidence, performance=guard.finish(), previews=output)
    finally:
        guard.close()


def render(decoded, smoke, variant="original"):
    from robot.film import Capture
    a = decoded.a
    if OUT.resolve() != OUT:
        raise ValueError("Redirected recording path")
    root = OUT/f"{a.name}-{decoded.stage}-{uuid4().hex}"
    root.mkdir(exist_ok=False, parents=True)
    start = time.perf_counter()
    write_json(root/"started.json", dict(utc=now(), cell=a.name, stage=decoded.stage,
                                          smoke=smoke, variant=variant, report_sha256=decoded.report_sha256))
    if smoke:
        recorder = SimpleNamespace(fps=25, views=[])
        try:
            report = replay(decoded, root, recorder, True, variant)
        finally:
            for view in reversed(recorder.views):
                view.close()
    else:
        cell = a.cell
        caption = ("Grip prefix" if decoded.stage == "grip" else "Complete program")
        label = f"{caption}  /  {cell.rule}  /  {cell.aim_mm:g} mm aim"
        case = dict(a.c, design=f"{cell.deeper_mm+.85:.2f} mm command")
        capture = Capture(root/"pile", label, case, replay=True)
        capture.fps = 25
        with capture:
            report = replay(decoded, root, capture, False, variant)
        meta = json.loads((root/"pile.json").read_bytes())
        if (meta["frames"] != report["checked"]["frames"] or meta["fps"] != capture.fps
                or meta["sha256"] != hash_file(root/"pile.mp4")
                or meta["trace_sha256"] != hash_file(root/"pile.csv")):
            raise ValueError("Inconsistent encoded movie")
        report.update(video_sha256=meta["sha256"], trace_sha256=meta["trace_sha256"])
    report.update(elapsed_s=time.perf_counter()-start, finished=now(), variant=variant)
    write_json(root/"verified.json", report)
    print(root.name, json.dumps(report), flush=True)


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("mode", choices=("smoke", "angles", "render", "check"))
    cli.add_argument("cell", nargs="?", choices=CELLS)
    cli.add_argument("stage", nargs="?", choices=("profile", "grip", "full"))
    cli.add_argument("--view", choices=VARIANTS, default="original")
    args = cli.parse_args(argv)
    if args.mode == "check":
        if not args.stage or os.environ.get("CUDA_VISIBLE_DEVICES") != "" or len(os.sched_getaffinity(0)) != 1:
            cli.error("Use cx.cool with a complete stage selection")
        print(json.dumps(verify(scene(args.cell, args.stage))), flush=True)
        return
    require_guard()
    if args.mode in ("smoke", "angles"):
        if args.cell or args.stage or args.view != "original":
            cli.error("The smoke check has fixed input")
        render(scene("nodes2", "profile"), True, "angles" if args.mode == "angles" else "original")
    else:
        if args.stage not in ("grip", "full"):
            cli.error("Render an authenticated grip prefix or full attempt")
        render(scene(args.cell, args.stage), False, args.view)


if __name__ == "__main__":
    main()
