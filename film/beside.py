"""A real film next to the simulated replay of the same trial.

The right half is package 4's own replay (arm/replay.py): the ticks that were sent to the arm are sent again to its simulated servos,
in a simulated arm without errors. It shows what the simulator says these commands do. It is not a measurement of the arm.
The film's start has to be given: the second of the film at which the arm's program starts. The left half says REAL ARM only when the
log comes from the real arm and python -m film match has tied this very film to this very trial for certain: by its name and the time of
recording, or because the owner confirmed it. A real log with any other film gives no clip, and a film of the real arm with any other log gives none either.
With the log of a mock arm the left half says NOT TIED TO A REAL TRIAL, on every picture and in the note, and no more than that: this program can't see what a film shows. It refuses what it knows
as a film of the real arm, and any film whose name or time of recording fits a real trial. A copy of a real film that has lost both passes, and then what stands over it is still true. See whose.
"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import types

from rig import record
from simq import store

from . import MUJOCO, SIM, clip, named, no_real, safe
from .clip import AMBER, FPS, GREY, H, INK, RED, W, WHITE, put

HALF = (948, 700)
LABEL = {True: "REAL ARM", False: "NOT TIED TO A REAL TRIAL"}          # over the film: is it tied to a real trial?


def folder(log):
    return SIM / "takes" / "arm" / f"{Path(log).stem}-{hashlib.sha256(Path(log).read_bytes()).hexdigest()[:8]}"


def job(p):
    """simq entry: replay a log and keep the arm's positions."""
    from . import shoot
    out = folder(p["log"])
    if not (out / "take.json").exists():
        tmp = safe(out.with_name(f"{out.name}.part{os.getpid()}"))
        tmp.mkdir(parents=True)
        try:
            said = shoot.replay("arm", dict(root=p["root"], log=p["log"]), tmp)
            head = record.read_stream(p["log"])[0]
            (tmp / "take.json").write_text(json.dumps(dict(format="film-arm/1", simulated=True, log=p["log"], log_sha256=shoot.sha(p["log"]), source=head["source"],
                                                           commit=head["commit"], replay_root=p["root"], mujoco=MUJOCO, **said), indent=1))
            tmp.rename(out)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    return dict(json.loads((out / "take.json").read_text())["replay"], out=str(out))


def paint(m):
    """Colours for the eye: package 4's models have none."""
    body = m.body("object").id
    for g in range(m.ngeom):
        name = m.geom(g).name
        m.geom_rgba[g] = (.95, .55, .15, 1.) if m.geom_bodyid[g] == body else (.80, .72, .58, 1.) if name == "table" else (.45, .5, .55, 1.) if name.startswith("rack") else (.25, .45, .62, 1.)


class Arm:
    """The arm's saved positions, with a colour for the object and a camera that keeps arm and object in view."""

    def __init__(self, where, size):
        import mujoco as mj
        import numpy as np
        from . import view
        self.said = json.loads((where / "take.json").read_text())
        self.m = m = mj.MjModel.from_binary_path(str(where / "model.mjb"))
        self.v, z = mj.MjData(m), np.load(where / "take.npz")
        self.t, self.q = z["t"], z["q"]
        m.vis.global_.offwidth, m.vis.global_.offheight, m.vis.quality.offsamples = W, H, 4
        m.vis.headlight.ambient[:], m.vis.headlight.diffuse[:] = .45, .6
        paint(m)
        from .draw import bare
        self.bare = bare()
        self.goal = None if self.said.get("goal") is None else np.array([*self.said["goal"], 0.])
        points = [np.array([x, y, 0.]) for x in (-.09, .09) for y in (-.09, .09)] + [self.goal] * (self.goal is not None)
        for t in np.linspace(self.t[0], self.t[-1], 10):
            self.at(t)
            points += [self.v.geom_xpos[g].copy() for g in range(m.ngeom) if m.geom(g).name != "table"]
        direction = (-125, -22)
        self.cam = view.camera(*view.fit(np.array(points), direction, size[0] / size[1], .7), direction)
        self.cam.distance *= 1.12
        self.r = mj.Renderer(m, height=size[1], width=size[0])

    def at(self, t):
        import mujoco as mj
        import numpy as np
        self.v.qpos[:] = self.q[max(0, int(np.searchsorted(self.t, t + 1e-6, side="right")) - 1)]
        mj.mj_kinematics(self.m, self.v)
        mj.mj_comPos(self.m, self.v)
        mj.mj_camlight(self.m, self.v)

    def picture(self, t):
        self.at(t)
        from .draw import ring
        self.r.update_scene(self.v, camera=self.cam, scene_option=self.bare)
        if self.goal is not None:
            ring(self.r.scene, self.goal)
        out = self.r.render().copy()
        out[(out == 0).all(axis=-1)] = (44, 70, 86)             # nothing there: not black
        return out


def whose(film, log):
    """Is this the film of a real trial, beside the log of that very trial? -> (match's entry of the film, its entry of the trial), or (None, None) for a film that is not real
    beside the log of a mock arm. Every mixture of the two raises, and so does a film that may show a real trial: it waits until match has tied it to its trial."""
    from . import match
    source = record.read_stream(log)[0].get("source")
    if source == "real":
        return match.certain(film, log)
    if why := match.of_real(film):
        raise SystemExit(f"{film} is a film of the real arm, because {why}, and {log} is not the log of a real trial: its source is {source!r}. Only the log of the very trial that the film shows goes beside it")
    if why := match.perhaps(film):
        raise SystemExit(f"{film} may show a real trial, because {why}, and {log} is not the log of a real trial. If it does, copy it into {match.REAL} and run python -m film match: only the log of its own trial goes beside it")
    if source != "mock":
        raise SystemExit(f"{log} says that its source is {source!r}, neither real nor mock, so nobody can say what this film would show")
    return None, None


def facts(log):
    """What the log says of itself: source, trial, phases, first and last time, how it ended. tied: what match knows about the film, see main"""
    rows = record.read_stream(log)
    cmd = [r["t"] for r in rows if r["kind"] == "cmd"]
    if not cmd:
        raise SystemExit(f"{log} holds no command")
    end = rows[-1] if rows[-1]["kind"] == "end" else {}
    return types.SimpleNamespace(real=rows[0]["source"] == "real", tied=None, trial=rows[0].get("trial") or Path(log).stem, test=rows[0].get("test") or {}, first=min(cmd), last=max(r["t"] for r in rows if "t" in r),
                                 marks=[(r["t"], r["name"]) for r in rows if r["kind"] == "mark"], outcome=end.get("outcome"), stop=end.get("stop"))


def frame(z, left, right, t):
    """One picture. left: the film, or None when it has ended."""
    if z.real and not z.tied:
        raise ValueError("Nothing ties this film to this real trial")
    from PIL import Image
    from .draw import pill
    picture, draw = clip.canvas()
    put(draw, 24, 14, f"{'Trial' if z.real else 'Replay of mock trial'} {z.trial}" + f": {z.test['object']}, {z.test['pick']} to {z.test['goal']}" * bool(z.test), 40, bold=True, width=1500)
    draw.text((W - 24, 16), "real time", font=clip.face(36, True), fill=clip.TEAL, anchor="ra")
    draw.text((W - 24, 70), f"{t:.1f} s", font=clip.face(32), fill=GREY, anchor="ra")
    phase = next((n for at, n in reversed(z.marks) if at <= t + 1e-6), "")
    put(draw, 24, 72, f"Now: {phase}" if phase else "Before the start", 32, GREY, width=1500)
    for x, image in ((0, left), (W - HALF[0], right)):
        if image is None:
            put(draw, x + 40, 420, "The film has ended", 44, GREY)
        else:
            picture.paste(Image.fromarray(image), (x, 128))
    pill(draw, 16, 144, LABEL[z.real], 38, WHITE if z.real else RED)
    pill(draw, W - HALF[0] + 16, 144, "SIMULATED", 38, AMBER)
    y = 128 + HALF[1] + 20
    put(draw, 24, y, "Filmed with a phone during the trial" if z.real else "Nothing says what this film shows: it is no result", 34, bold=True, width=HALF[0] - 40)
    y = put(draw, W - HALF[0] + 20, y, "The same commands sent to a simulated arm with no errors", 34, bold=True, width=HALF[0] - 40, most=2)
    put(draw, W - HALF[0] + 20, y + 6, f"Replayed from the trial's log in MuJoCo {MUJOCO}. The green ring is the goal.", 28, GREY, width=HALF[0] - 40, most=2)
    if t >= z.last - 1e-6 and z.outcome:
        put(draw, 24, y + 60, f"The {'log' if z.real else 'mock log'} ends: {z.outcome}" + f", stop {z.stop}" * bool(z.stop and z.stop != 'done'), 36, bold=True, width=HALF[0] - 40, most=2)
    return picture


def main(a):
    import subprocess
    import sys
    from . import ROOT, pick
    from .board import drawing
    if a.name:
        named(a.name)                           # before anything is read
    tied, trial = whose(a.film, a.log)
    z, length = facts(a.log), clip.probe(a.film)["seconds"]
    z.tied, z.trial = tied, trial["trial"] if trial else z.trial
    name = named(a.name or f"beside-{z.trial}")
    if not z.real:
        no_real(name)
    if length is None or not 0. <= a.start < length:
        raise SystemExit(f"{a.film} is {length} s long: --start does not lie in it")
    out = clip.free(SIM / f"{name}.mp4", getattr(a, "replace", False))
    if not (folder(a.log) / "take.json").exists():
        done = subprocess.run(["nice", "-n", "10", sys.executable, "-s", "-m", "simq", "smoke", "--entry", "film.beside:job", "--params",
                               json.dumps(dict(log=str(a.log.resolve()), root=str(a.root.resolve())))], capture_output=True, text=True, cwd=ROOT)
        if done.returncode:
            raise SystemExit(done.stderr[-2000:])
    from .shoot import sha
    with drawing(pick.shots()["quiet"]) as watch, clip.Writer(out, watch=watch) as film:
        arm = Arm(folder(a.log), HALF)
        real = clip.frames(a.film, a.start, None, HALF)
        try:
            for n in range(int((z.last - z.first) * FPS) + 1):
                t, left = z.first + n / FPS, next(real, None)
                if left is None and not n:
                    raise SystemExit(f"{a.film} gives no picture at second {a.start:g}")
                film.put(frame(z, left, arm.picture(t), t))
            film.put(frame(z, next(real, None), arm.picture(z.last), z.last), 3 * FPS)
        finally:
            real.close()
            arm.r.close()
    note = film.note(clip=name, kind="beside", real=z.real, label=LABEL[z.real], simulated=not z.real, right_half_simulated=True, picked="by hand", trial=z.trial, event_at=[],
                     film=dict(file=str(a.film), sha256=sha(a.film), start_s=a.start, tied_by=z.tied and z.tied["tied_by"]),
                     log=dict(file=str(a.log), sha256=sha(a.log)), replay=arm.said["replay"])
    print(json.dumps({k: note[k] for k in ("file", "seconds", "bytes", "real")}))
