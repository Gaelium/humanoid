"""Private fixture adapter and scoring. Never pass this module's state to the optical veto."""
import csv
from dataclasses import dataclass
import io
import json
from math import degrees

import mujoco as mj
import numpy as np

from robot import home_view, instruments, machine
from . import fresh, optics, raybench, raycross, raygeometry, refresh, selfview, study

PHASES = ("Approach", "Reach")
N = 16
PLATE = study.SCRATCH/"cxplate01"
CASE = "plate/room"
SENTINELS = {0, N-1}
SCENES = ("prior", "moving", "can")
CONDITIONS = ("moving", "can", "frozen", "outage")


def indices(phase):
    out = {}
    for name in PHASES:
        idx, = np.nonzero(phase == name)
        if len(idx) < N+1 or idx[0] < 1 or not np.all(np.diff(idx) == 1):
            raise ValueError("Need consecutive frames and one prior sensor packet")
        for i, j in enumerate(np.linspace(idx[0]+1, idx[-1], N, dtype=int)):
            out[f"{name}/{i:02}"] = (name, int(j), i in SENTINELS)
    if len({v[1] for v in out.values()}) != N*len(PHASES):
        raise ValueError("Unexpected repeated pair")
    return out


def load():
    summary = json.loads((study.ROOT/"cxsense/cxplate01.json").read_bytes())
    data = (PLATE/"rows.jsonl").read_bytes()
    if study.digest(data) != summary["rows_sha256"]:
        raise ValueError("Different recorded plate study")
    row, = (r for r in map(json.loads, data.splitlines()) if r["id"] == "S/native")
    with (study.ROOT/"cxsense/cxplate01.csv").open() as f:
        public, = (r for r in csv.DictReader(f) if (r["method"], r["profile"]) == ("S", "native"))
    tape = row["readings"]["tape"]
    path = PLATE/"tapes"/tape["file"]
    if (path.parent != PLATE/"tapes" or path.resolve() != path or path.suffix != ".npz"
            or public["tape_sha256"] != tape["sha256"] or public["assets_sha256"] != row["assets_sha256"]):
        raise ValueError("Expected the hash-bound S/native recording")
    raw = path.read_bytes()
    if study.digest(raw) != tape["sha256"] or len(raw) != tape["size_bytes"] or tape["fps"] != 20:
        raise ValueError("Changed recording")
    with np.load(io.BytesIO(raw), allow_pickle=False) as store:
        # Do not deserialize an older MuJoCo model or expose article positions to the controller.
        streams = {k: store[k] for k in ("t", "phase", "qpos", "qvel", "ctrl")}
    frames = tape["frames"]
    if (not all(len(v) == frames for v in streams.values())
            or not np.allclose(streams["t"], np.arange(frames)*.05, atol=1.e-7, rtol=0.)
            or not all(np.isfinite(streams[k]).all() for k in ("qpos", "qvel", "ctrl"))):
        raise ValueError("Malformed trajectory")
    crossover = json.loads((study.ROOT/"cxsense/cxray02.json").read_bytes())
    if not crossover["supported"]:
        raise ValueError("Expected the successful diagnostic on the selected plate")
    legacy = (raycross.LEGACY/"rows.jsonl").read_bytes()
    if study.digest(legacy) != crossover["legacy"]["sha256"]:
        raise ValueError("Changed legacy optical record")
    case, = (r for r in map(json.loads, legacy.splitlines()) if r["id"] == CASE)
    if (case["payload"]["sha256"] != crossover["snapshots"][CASE] or case["model"] != row["assets_sha256"]
            or case["seed"] != row["seed"]):
        raise ValueError("Plate motion and optical fixtures are not matched")
    info = dict(tape=tape["sha256"], rows=summary["rows_sha256"], xml=row["assets_sha256"],
                snapshot=case["payload"]["sha256"], source=summary["commit"], frames=frames, seed=row["seed"])
    return info, streams, case


def frame(sensor, distance, seed, index):
    """Common per-pixel draws keep noise fixed when a different return is missing."""
    rng = np.random.default_rng([seed, index, 20071])
    z = distance*sensor.cos
    mask = (z > .28) & (z < 3.) & (rng.random(len(z)) > sensor.drop)
    noise = rng.normal(size=len(z))*sensor.noise*(.5+.5*z*z)
    im = np.zeros((sensor.cam.height, sensor.cam.width), np.uint16)
    im.ravel()[mask] = np.rint(1000.*(z[mask]+noise[mask]))
    return optics.Frame(sensor.cam, im)


def pose(model, state, streams, index):
    for name in ("qpos", "qvel", "ctrl"):
        getattr(state, name)[:] = streams[name][index]
    mj.mj_forward(model, state)
    if np.any(state.warning.number):
        raise ValueError("Kinematic evaluation gave a warning")


def packet(device, index):
    """Apply the designated noisy encoder, quantization and wheel scale channels first."""
    return selfview.Packet(index*selfview.FRAME_MS, tuple(map(float, device.position()[0])),
                           tuple(map(float, device.gap())), tuple(map(float, device.odometry())))


def camera(sensor, state):
    base = state.body("base")
    rot = base.xmat.reshape(3, 3)
    return base.xpos+rot@sensor.origin, np.ascontiguousarray(sensor.vec@rot.T)


def score(visible, unperturbed, disturbed, can_id):
    # This label audit runs only after all optical decisions.
    a = unperturbed.image.astype(int)
    b = disturbed.image.astype(int)
    can = visible.reshape(a.shape) == can_id
    actual = can & (a > 0) & (b > 0) & (a-b >= 5)
    patch = int(np.rint(fresh.window_sum(actual, 5).max()))
    return dict(labelled=int(can.sum()), observed=int(np.count_nonzero(can & (b > 0))),
                nearer=int(actual.sum()), largest_patch=patch, visible=patch >= 15)


@dataclass
class Simulated:
    frames: dict
    first: selfview.Packet
    last: selfview.Packet
    index: int
    survey: dict
    labels: np.ndarray
    can_id: int

    def input(self, scenario):
        return selfview.Input(self.frames["prior"], self.frames[scenario], self.first, self.last,
                              self.index*selfview.FRAME_MS)

    def audit(self):
        observed = score(self.labels, self.frames["moving"], self.frames["can"], self.can_id)
        return dict(self.survey, **observed, frames={k: v.digest for k, v in self.frames.items()})


class Scene:
    """Create ordinary and perturbed observations from the same recorded postures."""
    def __init__(self, renderer, streams, source):
        self.renderer = renderer
        self.streams = streams
        self.seed = source["seed"]
        self.sensor, _ = raygeometry.source(self.seed)
        self.m, self.v, delta = raycross.load_scene(raycross.load(source["payload"]), source)
        case, = refresh.jobs()[CASE]
        scene = home_view.environment(case)
        build, _, _, xml = home_view.initial(case, scene)
        if study.digest(xml.encode()) != source["model"] or max(delta.values()) > 1.e-12:
            raise ValueError("The optical and motion models differ")
        self.feedback = instruments.Sensors(machine.Servo(build, self.m, self.v), self.seed, 0.)
        other = refresh.perturb(scene, "can")
        _, self.changed, self.pose, variant = home_view.initial(case, other)
        self.variant = study.digest(variant.encode())
        self.can = self.changed.geom("neighbor"+str(scene["clutter"])).id
        for field in ("joint", "actuator", "body"):
            def names(m):
                return [getattr(m, field)(i).name for i in range({"joint": m.njnt, "actuator": m.nu,
                                                                 "body": m.nbody}[field])]
            if names(self.m) != names(self.changed):
                raise ValueError("Inserted canister changed the mechanism")
        if (self.m.ngeom+1 != self.changed.ngeom or self.m.nq != self.changed.nq or
                self.m.nv != self.changed.nv or self.m.nu != self.changed.nu):
            raise ValueError("Changed trajectory dimensions")

    def acquire(self, index, sentinel):
        captures, checks, time_ns = {}, {}, {}
        transform = {}
        pose(self.m, self.v, self.streams, index-2)
        first = packet(self.feedback, index-2)
        for key in SCENES:
            changed = key == "can"
            m, v = (self.changed, self.pose) if changed else (self.m, self.v)
            j = index-1 if key == "prior" else index
            pose(m, v, self.streams, j)
            if key == "prior":
                last = packet(self.feedback, j)
            base = v.body("base")
            transform[key] = np.r_[base.xpos, base.xquat]
            origin, rays = camera(self.sensor, v)
            args = (m, v, origin, rays)
            result, time_ns[key] = raybench.timed(self.renderer.cast, *args)
            result.check(len(rays), m.ngeom)
            captures[key] = frame(self.sensor, result.distance, self.seed, j)
            if key == "prior":
                captures["frozen"] = frame(self.sensor, result.distance, self.seed, index)
            if sentinel:
                cpu = raybench.cpu_cast(*args)
                expected = frame(self.sensor, cpu.distance, self.seed, j)
                article = m.body_rootid[m.geom_bodyid] == m.body("article").id
                outcome = raybench.compare(self.sensor, article, cpu, result)
                checks[key] = dict(outcome, equal=expected.digest == captures[key].digest)
            if changed:
                labels = result.geometry
        if not np.array_equal(transform["moving"], transform["can"]):
            raise ValueError("Unmatched chassis poses")
        captures["outage"] = optics.Frame(self.sensor.cam, np.zeros_like(captures["prior"].image))
        distances = [float(c.dist) for c in self.pose.contact if self.can in c.geom]
        shift = float(1000.*np.linalg.norm(transform["moving"][:3]-transform["prior"][:3]))
        cosine = abs(transform["moving"][3:]@transform["prior"][3:])
        angle = degrees(np.arccos(min(1., cosine))*2.)
        survey = dict(translation_mm=shift, rotation_deg=angle,
                      measured_mm=1000.*(last.wheels[0]-first.wheels[0]),
                      measured_deg=degrees(last.wheels[1]-first.wheels[1]),
                      penetration_mm=-1000.*min([0., *distances]), checks=checks, cast_ns=time_ns)
        return Simulated(captures, first, last, index, survey, labels, self.can)
